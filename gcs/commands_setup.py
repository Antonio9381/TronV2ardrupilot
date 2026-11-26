"""The shared plumbing that commands.py is built on. No commands live here.

  - the link to the drone
  - reading telemetry (mode, armed, height, position, home)
  - a little geometry
  - the done / blocked / failed results
  - sending a target and waiting for the drone to get there
  - cancelling: Stop and Manual control can interrupt a command that is still waiting
  - the trace log
"""
import math, os, threading, time
from pathlib import Path
from pymavlink import mavutil


def setting(name):
    """A key or id: from this project's .env file, else the environment, else the TRON Fly app's settings file."""
    for file in (Path(__file__).parent / ".env", None, Path.home() / "tron-fly-clean" / ".env.local"):
        if file is None:
            if os.environ.get(name):
                return os.environ[name]
        elif file.exists():
            for line in file.read_text().splitlines():
                if line.startswith(name + "=") and line.split("=", 1)[1].strip():
                    return line.split("=", 1)[1].strip().strip('"')
    return None

# ---- trace log: one line per event (prompt, thought, command, result), saved here ----
TRACE_FILE = Path(__file__).parent.parent / "logs" / "trace.log"
recent_trace = []       # the last lines, kept in memory so the app can show them


def trace(who, text):
    """Add one line to the trace log. who is 'user', 'llm', 'command', 'operator' ..."""
    line = f"{time.strftime('%Y-%m-%d %H:%M:%S')}  {who:<9} {text}"
    TRACE_FILE.parent.mkdir(exist_ok=True)
    with open(TRACE_FILE, "a") as f:
        f.write(line + "\n")
    recent_trace.append(line)
    del recent_trace[:-2000]
    print("\r" + line)


# ---- cancelling ----
cancel = threading.Event()      # set by Stop or Manual control; every waiting loop checks it


class Cancelled(Exception):
    """Raised inside a command when the operator takes over."""


def check_cancel():
    if cancel.is_set():
        raise Cancelled()

# ---- connection ----
# Simulator and field both use this address: MAVProxy feeds it in both cases.
ADDRESS = "udpin:0.0.0.0:14551"
drone = None
link = threading.RLock()        # only one thread may use the radio link at a time
code_mode = None                # the last flight mode this code asked for
moving = False                  # True while a command is flying the drone to a target
speed_changed = False           # True when the speed was changed mid-move: the next move must refresh it


def connect(address=ADDRESS):
    """Open the link and wait until the flight controller answers."""
    global drone
    drone = mavutil.mavlink_connection(address)
    heartbeat()
    return done("connected")


# ---- reading telemetry ----
latest = {}     # the newest message of each kind, and when it arrived
said = []       # what the drone itself has said lately (its STATUSTEXT messages): (text, when)


def drone_said(seconds=15):
    """The drone's own words from the last few seconds, e.g. why it will not arm. '' if it said nothing."""
    words = []
    for text, when in said:
        if time.time() - when < seconds and text not in words:
            words.append(text)
    return "; ".join(words)


def listen():
    """Take in everything waiting on the link and remember the newest of each kind."""
    with link:
        while True:
            msg = drone.recv_match(blocking=False)
            if msg is None:
                return
            if msg.get_type() == "HEARTBEAT":
                if msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    continue                      # QGroundControl's or MAVProxy's heartbeat, not the drone's
                drone.target_system = msg.get_srcSystem()
                drone.target_component = msg.get_srcComponent()
            if msg.get_type() == "STATUSTEXT":    # the drone speaking: keep it, and log it unless it is a repeat
                if not any(text == msg.text and time.time() - when < 60 for text, when in said):
                    trace("drone", msg.text)
                said.append((msg.text, time.time()))
                del said[:-50]
            latest[msg.get_type()] = (msg, time.time())


def read(kind, max_age=1.5, timeout=5):
    """Return the newest message of one kind, e.g. 'GLOBAL_POSITION_INT'.

    If we already have one less than max_age seconds old, answer straight away.
    Otherwise wait for the next one.
    """
    give_up = time.time() + timeout
    while True:
        listen()
        if kind in latest and time.time() - latest[kind][1] < max_age:
            return latest[kind][0]
        if time.time() > give_up:
            raise TimeoutError(f"no {kind} from the drone for {timeout} s")
        time.sleep(0.02)


def heartbeat():
    """The flight controller's heartbeat: it carries the mode and whether it is armed."""
    return read("HEARTBEAT")


def mode():
    return mavutil.mode_string_v10(heartbeat())


def armed():
    return bool(heartbeat().base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def altitude():
    """Height above the take-off point, in metres."""
    return read("GLOBAL_POSITION_INT").relative_alt / 1000


def position():
    """Where the drone is: latitude, longitude, height in metres, heading in degrees (0 = north)."""
    p = read("GLOBAL_POSITION_INT")
    return p.lat / 1e7, p.lon / 1e7, p.relative_alt / 1000, p.hdg / 100


def speed():
    """How fast the drone is moving over the ground right now, in metres per second."""
    p = read("GLOBAL_POSITION_INT")
    return math.hypot(p.vx, p.vy) / 100


def home():
    """Latitude and longitude of the take-off point. We ask the drone for it each time."""
    latest.pop("HOME_POSITION", None)
    with link:
        drone.mav.command_long_send(drone.target_system, drone.target_component,
                                    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                    mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
    global last_home
    try:
        h = read("HOME_POSITION")
    except TimeoutError:
        if last_home:                 # the radio lost the question or the answer: home has not moved, use the last one
            return last_home
        raise
    last_home = h.latitude / 1e7, h.longitude / 1e7
    return last_home


last_home = None


def has_position():
    """True when the GPS has a real fix. Without one the drone reports 0, 0: a point off the coast of Africa."""
    gps = read("GPS_RAW_INT", max_age=5)
    return gps.fix_type >= 3 and (gps.lat != 0 or gps.lon != 0)


def ready_to_arm():
    """True when the drone's own pre-arm checks all pass (the 'Ready' in QGroundControl)."""
    return bool(read("SYS_STATUS").onboard_control_sensors_health & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)


# ---- battery ----
# The drone works out its percentage by counting the charge used since it was switched on, and it assumes the
# battery was full at that moment. Plug in a half-used battery, or restart the drone, and it says 99% again.
# The voltage does not lie when the motors are off, so on the ground we compare the two and remember how far
# out the drone's figure is. In the air the voltage sags under load, so there we keep using that same correction.
RESTING_CELL = [(4.20, 100), (4.15, 95), (4.11, 90), (4.08, 85), (4.02, 80), (3.98, 75), (3.95, 70), (3.91, 65),
                (3.87, 60), (3.85, 55), (3.84, 50), (3.82, 45), (3.80, 40), (3.79, 35), (3.77, 30), (3.75, 25),
                (3.73, 20), (3.71, 15), (3.69, 10), (3.61, 5), (3.27, 0)]      # volts per cell, motors off -> percent
cells = None                    # how many cells the battery has, worked out from the drone's MOT_BAT_VOLT_MAX setting
cells_asked = 0
battery_too_high = 0            # how many percent the drone's own figure is above the truth


def resting_percent(volts_per_cell):
    """How full a LiPo cell is, from its voltage with the motors off."""
    if volts_per_cell >= RESTING_CELL[0][0]:
        return 100
    for (high_v, high_pct), (low_v, low_pct) in zip(RESTING_CELL, RESTING_CELL[1:]):
        if volts_per_cell >= low_v:
            return low_pct + (high_pct - low_pct) * (volts_per_cell - low_v) / (high_v - low_v)
    return 0


def battery():
    """Battery percent (corrected by the voltage) and volts. Percent is -1 if the drone reports none."""
    global cells, cells_asked, battery_too_high
    status = read("SYS_STATUS")
    volts, percent = status.voltage_battery / 1000, status.battery_remaining
    if percent < 0:
        return -1, round(volts, 1)
    if cells is None and time.time() - cells_asked > 30:        # ask once; again later if the radio lost it
        cells_asked = time.time()
        full_volts = get_setting("MOT_BAT_VOLT_MAX")
        if full_volts is not None:
            cells = round(full_volts / 4.2)                     # 16.8 V -> 4 cells. 0 = not set: no correction
    if cells and not armed():
        battery_too_high = max(0, percent - resting_percent(volts / cells))
    return max(0, round(percent - battery_too_high)), round(volts, 1)


# ---- small bits of geometry ----
METRES_PER_DEGREE = 111320      # one degree of latitude is about 111 km


def metres_between(lat1, lon1, lat2, lon2):
    north = (lat2 - lat1) * METRES_PER_DEGREE
    east = (lon2 - lon1) * METRES_PER_DEGREE * math.cos(math.radians(lat1))
    return math.hypot(north, east)


def shifted(lat, lon, north_m, east_m):
    """The point north_m metres north and east_m metres east of (lat, lon)."""
    return (lat + north_m / METRES_PER_DEGREE,
            lon + east_m / (METRES_PER_DEGREE * math.cos(math.radians(lat))))


def turn_between(heading1, heading2):
    """Degrees from heading1 to heading2, the short way round (-180 to 180)."""
    return (heading2 - heading1 + 180) % 360 - 180


# ---- results: every command returns one of these ----
def done(reason):    return {"status": "done", "reason": reason}
def blocked(reason): return {"status": "blocked", "reason": reason}   # a safety rule said no
def failed(reason):  return {"status": "failed", "reason": reason}    # it was tried and didn't work


def wait_until(condition, timeout, progress=None, can_cancel=True):
    """Keep checking until condition() is true. False if time runs out.

    progress is an optional function that returns a short text, e.g. "climbing 3.2 / 5 m".
    It is printed on one line that keeps updating while we wait.
    """
    start = time.time()
    while time.time() - start < timeout:
        if can_cancel:
            check_cancel()
        if condition():
            return True
        if progress:
            print(f"\r  {progress()}  ({time.time() - start:.0f} s)   ", end="", flush=True)
        time.sleep(0.1)
    return False


def pilot_has_control():
    """A 'blocked' result if the code is not allowed to move the drone right now, else None."""
    if not armed():
        return blocked("not flying: take off first")
    if mode() != "GUIDED":
        return blocked(f"drone is in {mode()}, the pilot has control")
    return None


def send_target(lat, lon, alt_m, heading=None):
    """Tell the drone: go to this point and height (and face this heading, if given)."""
    use_position_only = 3576             # ignore the speed, acceleration and heading fields
    use_position_and_heading = 2552      # same, but obey the heading field
    with link:
        drone.mav.set_position_target_global_int_send(
            0, drone.target_system, drone.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            use_position_only if heading is None else use_position_and_heading,
            int(lat * 1e7), int(lon * 1e7), alt_m,
            0, 0, 0, 0, 0, 0,
            0 if heading is None else math.radians(heading), 0)


def send_turn(degrees, rate_deg_s, way):
    """Tell the drone: turn this many degrees from where you face now, at this rate. way is 1 (right) or -1 (left).

    This is ArduPilot's own turn command (CONDITION_YAW, relative). It goes the way it is told, all the way round.
    """
    with link:
        drone.mav.command_long_send(drone.target_system, drone.target_component,
                                    mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
                                    degrees, rate_deg_s, way, 1, 0, 0, 0)


def send_speed(forward_ms, right_ms, up_ms, turn_deg_s):
    """Fly at this speed, relative to where the drone is facing, until told otherwise.

    Must be re-sent several times a second: the drone stops by itself 3 s after the last one.
    1479 means 'use only the speed and turn-rate fields'. Used by keyboard flying and orbit.
    """
    with link:
        drone.mav.set_position_target_local_ned_send(
            0, drone.target_system, drone.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, 1479,
            0, 0, 0, forward_ms, right_ms, -up_ms, 0, 0, 0, 0, math.radians(turn_deg_s))


def stop():
    """Stop where it is: a speed of zero."""
    send_speed(0, 0, 0, 0)


def halt():
    """Stop whatever the drone is doing and hover. Used by Stop and Manual control.

    It only takes the drone out of LAND or RTL if this code put it there. If the pilot
    chose that mode on the RC, the pilot keeps it.
    """
    if not armed():
        return
    if mode() in ("LAND", "RTL") and mode() == code_mode and altitude() > 1:
        set_mode("GUIDED")
    if mode() == "GUIDED":
        for _ in range(3):              # the radio can lose a message: say it three times
            stop()
            time.sleep(0.15)


def wait_to_arrive(remaining, close_enough, unit, timeout=90):
    """Watch a movement until it is finished. Returns None when it arrived, or a 'failed' result.

    remaining() says how far is left (metres or degrees). It gives up, and stops the drone, if:
      - the pilot flips the RC switch out of GUIDED
      - nothing has got closer for 8 seconds (something is in the way)
      - it takes longer than timeout
    """
    global moving
    start = last_progress = time.time()
    best = remaining()
    moving = True
    try:
        while True:
            now = time.time()
            check_cancel()
            if mode() != "GUIDED" or not armed():
                return failed(f"pilot took over (mode {mode()})")
            left = remaining()
            if left <= close_enough:
                return None
            if left < best - 0.3:
                best, last_progress = left, now
            if now - last_progress > 8:
                stop()
                return failed(f"stopped {left:.1f} {unit} short: no progress for 8 s, something may be in the way")
            if now - start > timeout:
                stop()
                return failed(f"timed out {left:.1f} {unit} short")
            print(f"\r  {left:.1f} {unit} to go  ({now - start:.0f} s)   ", end="", flush=True)
            time.sleep(0.1)
    finally:
        moving = False


def fly_and_wait(lat, lon, alt_m, heading=None):
    """Send the drone to a point and watch until it arrives. Used by move and goto."""
    refusal = pilot_has_control()
    if refusal:
        return refusal

    # "Arrived" means on the point and stopped, not just near it. A drone drifting through the half-metre
    # circle around the point has not arrived: on a 1 m move that would call it done at half way.
    start = left_at_start = near_since = resent = None

    def remaining():
        nonlocal start, left_at_start, near_since, resent
        now_lat, now_lon, now_alt, _ = position()
        left = math.hypot(metres_between(now_lat, now_lon, lat, lon), now_alt - alt_m)
        if start is None:
            start, left_at_start = time.time(), left
        if not resent and time.time() - start > 2 and left > left_at_start - 0.2 and left > 0.5:
            resent = True                         # 2 s and it has not set off: the radio lost the target, send it again
            send_target(lat, lon, alt_m, heading)
        if left > 0.5:
            near_since = None
            return left
        near_since = near_since or time.time()    # inside the last half metre: wait for it to settle on the point
        settled = (left <= 0.25 and speed() < 0.3) or time.time() - near_since > 5    # GPS wanders: 5 s is long enough
        return 0 if settled else left

    global speed_changed
    if speed_changed:                    # the speed was changed during the last move: refresh it first
        speed_changed = False
        stop()
        time.sleep(0.5)
    send_target(lat, lon, alt_m, heading)
    allowed = 90 + 2 * remaining()       # seconds: long flights get longer, enough even at the slowest speed
    problem = wait_to_arrive(remaining, close_enough=0, unit="m", timeout=allowed)
    return problem or done(f"arrived, {metres_between(*home(), lat, lon):.0f} m from home at {altitude():.1f} m")


# ---- the few things commands need to tell the drone directly ----
def set_mode(name, timeout=5):
    """Ask for a flight mode (GUIDED, LAND, RTL). True if the drone really switched."""
    global code_mode
    code_mode = name
    with link:
        drone.set_mode(name)
    return wait_until(lambda: mode() == name, timeout, can_cancel=False)


def arm(timeout=10):
    """Start the motors. True if the drone agreed.

    The radio can lose a message, so ask again every 2 seconds until the drone is armed or time runs out.
    """
    asked = 0
    def armed_yet():
        nonlocal asked
        if armed():
            return True
        if time.time() - asked > 2:
            asked = time.time()
            with link:
                drone.arducopter_arm()
        return False
    return wait_until(armed_yet, timeout)


def send_takeoff(alt_m):
    with link:
        drone.mav.command_long_send(drone.target_system, drone.target_component,
                                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt_m)


def set_setting(name, value):
    """Change one of the drone's own settings (ArduPilot calls them parameters). True if it took."""
    latest.pop("PARAM_VALUE", None)
    with link:
        drone.mav.param_set_send(drone.target_system, drone.target_component, name.encode(), value,
                                 mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    try:
        reply = read("PARAM_VALUE", timeout=3)
    except TimeoutError:
        return False
    return reply.param_id == name and abs(reply.param_value - value) < 0.01


def get_setting(name):
    """Read one of the drone's own settings. None if it did not answer."""
    latest.pop("PARAM_VALUE", None)
    with link:
        drone.mav.param_request_read_send(drone.target_system, drone.target_component, name.encode(), -1)
    try:
        reply = read("PARAM_VALUE", timeout=3)
    except TimeoutError:
        return None
    return reply.param_value if reply.param_id == name else None


def refresh_speed():
    """Make the drone pick up a new speed setting. It only re-reads the setting after a stop.

    Hovering: send the stop now. Mid-move: leave the move alone, and stop briefly before the next one.
    """
    global speed_changed
    if moving:
        speed_changed = True
    elif armed() and mode() == "GUIDED":
        stop()
