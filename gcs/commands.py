"""Everything Tron can do, on one page: the flying commands, and the things he can look up.

    flying      takeoff, move, turn, goto, orbit, hold, land, return_home
    the drone   get_status, set_speed
    looking up  find_place (Google Maps), get_weather, web_search     (these never move the drone)

Each flying command does the same four things:
  1. check the safety rules
  2. tell the drone what to do
  3. watch telemetry until it has happened
  4. return done / blocked / failed, with a reason

The plumbing these are built from (the radio link, reading telemetry, waiting) is in commands_setup.py.

Flight modes used:  GUIDED for takeoff, move, turn, goto, orbit, hold.  LAND for land.  RTL for return_home.

Try one by hand:  python3 commands.py takeoff 5
"""
import http.client, json, math, sys, time
import anthropic
import places
from commands_setup import *

# ---- limits (the safety rules, all in one place) ----
MAX_ALT_M = 30          # never climb above this
MIN_ALT_M = 1.5           # never fly lower than this (landing is the only way down)
# The real drone's limits are the normal ones. The wide simulator limits only apply when the bridge is started
# with --sim, and the bridge refuses --sim if what it is connected to is not a simulator.
SIMULATOR = "--sim" in sys.argv
MAX_MOVE_M = 2000 if SIMULATOR else 100         # the biggest single "move"
MAX_FROM_HOME_M = 2000 if SIMULATOR else 200    # never further than this from the take-off point. The drone's own fence
                                                # (FENCE_RADIUS) must be wider than this, or it trips first: preflight.py checks
MAX_SPEED_MS = 5        # the fastest move and goto may fly
MAX_ORBIT_M = 40        # the biggest orbit radius
MIN_BATTERY_PCT = 15    # no take-off below this
WINDY_MS = 8            # gusts above this are too strong for a drone this size (advice only: nothing is blocked)

flight_start = None     # (time, battery %) at take-off, for "how long have we been up" and "how long is left"


def outside_limits(lat, lon, alt_m):
    """A 'blocked' result if this point breaks a limit above, else None.

    The reason also says what IS allowed, so the LLM never has to do the sums itself.
    """
    if not MIN_ALT_M - 0.5 <= alt_m <= MAX_ALT_M + 0.5:        # half a metre of slack: a hover at "30 m" reads 30.02
        return blocked(f"{alt_m:.0f} m is outside the {MIN_ALT_M}-{MAX_ALT_M} m height limits. "
                       f"The drone is at {altitude():.0f} m, so it may go up to {MAX_ALT_M} m or down to {MIN_ALT_M} m")
    home_lat, home_lon = home()
    from_home = metres_between(home_lat, home_lon, lat, lon)
    if from_home > MAX_FROM_HOME_M:
        return blocked(f"that point is {from_home:.0f} m from home, the limit is {MAX_FROM_HOME_M} m. "
                       f"The furthest allowed in that direction is {furthest_towards(lat, lon, home_lat, home_lon)} m from here")
    return None


def furthest_towards(lat, lon, home_lat, home_lon):
    """How many metres the drone may fly from where it is towards a point before it reaches the distance limit."""
    def metres(a_lat, a_lon):                       # a point as (north, east) in metres from home
        return ((a_lat - home_lat) * METRES_PER_DEGREE,
                (a_lon - home_lon) * METRES_PER_DEGREE * math.cos(math.radians(home_lat)))
    now_lat, now_lon, _, _ = position()
    (n0, e0), (n1, e1) = metres(now_lat, now_lon), metres(lat, lon)
    dn, de = n1 - n0, e1 - e0                       # the line from the drone to the point
    # where does that line cross the circle of radius MAX_FROM_HOME_M around home?  (a quadratic in the fraction t)
    a, b, c = dn * dn + de * de, 2 * (n0 * dn + e0 * de), n0 * n0 + e0 * e0 - MAX_FROM_HOME_M ** 2
    if a == 0 or c >= 0:
        return 0
    t = (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)
    return max(0, int(t * math.sqrt(a)) - 1)        # a metre inside the limit


# ---- the commands ----
def get_status():
    """Everything the LLM needs to know before it plans."""
    gps = read("GPS_RAW_INT")
    battery_pct, battery_volts = battery()
    lat, lon, alt, heading = position()
    from_home = metres_between(*home(), lat, lon)
    now = {
        "status": "done",
        "mode": mode(),
        "armed": armed(),
        "altitude_m": round(alt, 1),
        "heading_deg": round(heading),                          # 0 is north, 90 is east
        "speed_now_ms": round(speed(), 1),                      # how fast it is moving this second
        "cruise_speed_ms": get_setting("WP_SPD"),               # how fast move and goto fly
        "metres_from_home": round(from_home),
        "room_left_m": round(MAX_FROM_HOME_M - from_home),      # how much further from home it may go
        "battery_pct": battery_pct,
        "battery_volts": battery_volts,
        "gps_fix": gps.fix_type >= 3,
        "satellites": gps.satellites_visible,
        "limits": f"height {MIN_ALT_M} to {MAX_ALT_M} m, one move up to {MAX_MOVE_M} m, up to {MAX_FROM_HOME_M} m from home, "
                  f"speed 0.5 to {MAX_SPEED_MS} m/s, orbit radius 2 to {MAX_ORBIT_M} m",
    }
    if armed() and flight_start:
        minutes = (time.time() - flight_start[0]) / 60
        used = flight_start[1] - battery_pct
        now["minutes_flying"] = round(minutes, 1)
        if used >= 2:                                           # too early to tell before 2% is used
            now["minutes_left_estimate"] = round(battery_pct / (used / minutes))
    return now


def takeoff(alt_m):
    """Arm and climb straight up to alt_m metres."""
    global flight_start
    now = get_status()
    if alt_m > MAX_ALT_M:                     return blocked(f"{alt_m} m is above the {MAX_ALT_M} m limit")
    if alt_m < 1:                             return blocked("take-off height must be at least 1 m")
    if now["armed"]:                          return blocked("already armed or flying")
    if not now["gps_fix"] or not has_position():  return blocked("no GPS position yet: wait for the GPS to get a fix")
    # -1 means the drone does not report a percentage (no battery capacity set): the voltage is all there is to go on
    if 0 <= now["battery_pct"] < MIN_BATTERY_PCT:  return blocked(f"battery {now['battery_pct']}% is below {MIN_BATTERY_PCT}%")

    if not set_mode("GUIDED"):                # GUIDED = "accept commands from code"
        return failed("could not switch to GUIDED" + (f". The drone says: {drone_said()}" if drone_said() else
                                                     ". GUIDED needs a GPS position: check the GPS has a fix"))
    if not arm():
        return failed("the drone refused to arm" + (f". The drone says: {drone_said()}" if drone_said() else
                                                    " (check the pre-arm messages in QGroundControl)"))

    flight_start = (time.time(), now["battery_pct"])
    asked, taken = 0, None
    def climbing():                           # the radio can lose a message: repeat the take-off until it leaves the ground
        nonlocal asked, taken
        if not armed():
            taken = "the motors were switched off (from the RC, or by the drone itself)"
        elif mode() != "GUIDED":
            taken = f"the pilot took over (mode {mode()})"
        elif altitude() < 0.5 and time.time() - asked > 2:
            asked = time.time()
            send_takeoff(alt_m)
        return taken or altitude() > alt_m - 0.5
    if not wait_until(climbing, 60,
                      progress=lambda: f"climbing {altitude():.1f} / {alt_m:g} m"):
        return failed(f"only reached {altitude():.1f} m")
    if taken:
        return failed(f"{taken} at {altitude():.1f} m" + (f". The drone says: {drone_said()}" if drone_said() else ""))
    # Let the drone finish its own take-off (the last half metre) before reporting done.
    # Until it has, it ignores steering, so the keyboard would feel dead for two or three seconds.
    for _ in range(10):                       # at most 5 s: done when the height has stopped changing
        before = altitude()
        if not wait_until(lambda: False, 0.5) and abs(altitude() - before) < 0.05:
            break
    return done(f"at {altitude():.1f} m")


def hold():
    """Stop and hover in place."""
    refusal = pilot_has_control()
    if refusal:
        return refusal
    stop()
    return done(f"holding at {altitude():.1f} m")


def move_target(forward_m, right_m=0, up_m=0):
    """Where a move from here would end: latitude, longitude, height, and the heading the drone has now."""
    lat, lon, alt, heading = position()
    facing = math.radians(heading)
    north = forward_m * math.cos(facing) - right_m * math.sin(facing)
    east = forward_m * math.sin(facing) + right_m * math.cos(facing)
    return (*shifted(lat, lon, north, east), alt + up_m, heading)


def move(forward_m, right_m=0, up_m=0):
    """Move relative to where the drone is facing. Negative numbers mean back, left, down."""
    if max(abs(forward_m), abs(right_m), abs(up_m)) > MAX_MOVE_M:
        return blocked(f"one move can be at most {MAX_MOVE_M} m")
    lat, lon, alt, heading = move_target(forward_m, right_m, up_m)
    return (pilot_has_control() or outside_limits(lat, lon, alt)
            or fly_and_wait(lat, lon, alt, heading))                         # keep facing the same way


TURN_RATE_DEG_S = 100        # how fast the drone turns on the spot: a full spin takes about 4 seconds


def turn(degrees, direction=None):
    """Turn on the spot, at a steady TURN_RATE_DEG_S, one way round, by exactly this many degrees.

    direction is "left" (anticlockwise) or "right" (clockwise). Without it the sign of degrees decides:
    positive is right, negative is left (that is how saved workflows say it).
    There is nothing else in here: no headings to aim for, and no "short way round".
    """
    refusal = pilot_has_control()
    if refusal:
        return refusal
    way = {"left": -1, "right": 1}.get(direction, 1 if degrees > 0 else -1)
    degrees = abs(degrees)
    if degrees > 360:
        return blocked("one turn can be at most 360 degrees")
    if degrees < 1:
        return done(f"facing {position()[3]:.0f} degrees")
    lat, lon, alt, last = position()
    send_target(lat, lon, alt)                               # stay over this spot while turning
    send_turn(degrees, TURN_RATE_DEG_S, way)                 # the drone's own command: this many degrees, this way, this fast
    turned, sent_at = 0.0, time.time()

    def remaining():                                         # only watches: how far round has it gone?
        nonlocal turned, last, sent_at
        now = position()[3]
        turned += turn_between(last, now) * way
        last = now
        if turned < 5 and time.time() - sent_at > 2:         # it has not started: the radio lost the command, send it again
            send_turn(degrees, TURN_RATE_DEG_S, way)
            sent_at = time.time()
        return degrees - turned

    problem = wait_to_arrive(remaining, close_enough=3, unit="degrees", timeout=degrees / TURN_RATE_DEG_S + 20)
    return problem or done(f"turned {degrees:g} degrees {'right' if way > 0 else 'left'}, facing {position()[3]:.0f} degrees")

def goto(lat, lon, alt_m=None):
    """Fly to a GPS point at a height above the take-off point. Without a height it stays at the height it is at."""
    alt_m = altitude() if alt_m is None else alt_m
    return pilot_has_control() or outside_limits(lat, lon, alt_m) or fly_and_wait(lat, lon, alt_m)


def set_speed(metres_per_second):
    """Change how fast move and goto fly. Safe to call mid-flight: it applies from the next move.

    The drone remembers the speed, even after a restart.
    """
    if not 0.5 <= metres_per_second <= MAX_SPEED_MS:
        return blocked(f"speed must be between 0.5 and {MAX_SPEED_MS} m/s")
    if not set_setting("WP_SPD", metres_per_second):      # WP_SPD is the drone's own cruise-speed setting
        return failed("the drone did not accept the new speed")
    refresh_speed()
    return done(f"speed set to {metres_per_second:g} m/s")


def orbit(radius_m, laps=1, lat=None, lon=None):
    """Circle a point while facing it, then stop.

    orbit 5                      circles the spot the drone is over now: it backs out 5 m first
    orbit 5 2 -35.3631 149.1652  circles that GPS point, 2 laps: it flies to the nearest edge of the circle
    The drone never flies through the centre, so the centre can be a tree or a tower.

    We steer the circle ourselves 10 times a second: fly sideways, keep the nose on the centre,
    and nudge forwards or backwards to stay radius_m away.
    """
    refusal = pilot_has_control()
    if refusal:
        return refusal
    if not 2 <= radius_m <= MAX_ORBIT_M:
        return blocked(f"orbit radius must be between 2 and {MAX_ORBIT_M} m")
    if not 1 <= laps <= 5:
        return blocked("laps must be between 1 and 5")
    now_lat, now_lon, alt, heading = position()
    centre = (now_lat, now_lon) if lat is None or lon is None else (lat, lon)
    furthest = metres_between(*home(), *centre) + radius_m
    if furthest > MAX_FROM_HOME_M:
        return blocked(f"that circle would reach {furthest:.0f} m from home, the limit is {MAX_FROM_HOME_M} m")

    # 1. get onto the circle: straight out from the centre (or straight back, if we are sitting on the centre)
    north = (now_lat - centre[0]) * METRES_PER_DEGREE
    east = (now_lon - centre[1]) * METRES_PER_DEGREE * math.cos(math.radians(now_lat))
    out = math.atan2(east, north) if math.hypot(north, east) > 0.5 else math.radians(heading + 180)
    edge = shifted(*centre, radius_m * math.cos(out), radius_m * math.sin(out))
    result = fly_and_wait(*edge, alt, heading=(math.degrees(out) + 180) % 360)       # arrive facing the centre
    if result["status"] != "done":
        return result

    # 2. fly the circle
    # metres per second around the circle: slow on a small one, up to 4 on a big one (a 40 m lap takes about a minute)
    speed = min(radius_m / 2, max(1.5, radius_m / 8), 4)
    to_go = 360 * laps                              # degrees still to travel
    start = time.time()
    last_angle = None
    while to_go > 0:
        check_cancel()
        if mode() != "GUIDED" or not armed():
            return failed(f"pilot took over (mode {mode()})")
        if time.time() - start > 60 + laps * 2 * math.pi * radius_m / speed * 2:
            stop()
            return failed(f"timed out with {to_go:.0f} degrees of the circle left")
        lat, lon, _, heading = position()
        north = (centre[0] - lat) * METRES_PER_DEGREE
        east = (centre[1] - lon) * METRES_PER_DEGREE * math.cos(math.radians(lat))
        distance = math.hypot(north, east)
        towards_centre = math.degrees(math.atan2(east, north)) % 360
        if last_angle is not None:
            to_go -= abs(turn_between(last_angle, towards_centre))
        last_angle = towards_centre
        send_speed(forward_ms=max(-1, min(1, 0.5 * (distance - radius_m))),
                   right_ms=speed,
                   up_ms=0,
                   turn_deg_s=max(-60, min(60, 2 * turn_between(heading, towards_centre))))
        print(f"\r  orbiting, {max(to_go, 0):.0f} degrees to go  ({time.time() - start:.0f} s)   ", end="", flush=True)
        time.sleep(0.1)
    stop()
    return done(f"finished {laps:g} lap{'s' if laps != 1 else ''} of a {radius_m:g} m circle")


def return_home():
    """Fly back to the take-off point and land there. The drone does this by itself (RTL mode)."""
    if not armed():
        return blocked("already on the ground")
    if not set_mode("RTL"):
        return failed("could not switch to RTL")
    home_lat, home_lon = home()
    def progress():
        lat, lon, alt, _ = position()
        return f"{metres_between(lat, lon, home_lat, home_lon):.0f} m from home, {max(alt, 0):.1f} m up"
    allowed = 240 + 2 * metres_between(*position()[:2], home_lat, home_lon)     # seconds: further away, longer
    if not wait_until(lambda: not armed(), allowed, progress=progress):
        return failed(f"still flying after {allowed / 60:.0f} minutes")
    return done("landed at home and disarmed")


def land():
    """Land where it is, then the motors switch off by themselves."""
    if not armed():
        return blocked("already on the ground")
    if not set_mode("LAND"):
        return failed("could not switch to LAND")
    if not wait_until(lambda: not armed(), 120,
                      progress=lambda: f"descending, {max(altitude(), 0):.1f} m to go"):
        return failed(f"still armed at {altitude():.1f} m")
    return done("landed and disarmed")


# ---- looking things up: these never move the drone ----
def find_place(query, count=1):
    """Search Google Maps near the drone: "park", "airport", "Smith Street". The Google call itself is in places.py."""
    lat, lon, _, _ = position()
    return places.find_place(query, lat, lon, setting("GOOGLE_PLACES_KEY"), count or 1, MAX_FROM_HOME_M)


SKY = {0: "clear", 1: "mostly clear", 2: "partly cloudy", 3: "overcast", 45: "fog", 48: "fog", 51: "light drizzle",
       53: "drizzle", 55: "heavy drizzle", 61: "light rain", 63: "rain", 65: "heavy rain", 71: "light snow", 73: "snow",
       75: "heavy snow", 80: "light showers", 81: "showers", 82: "heavy showers", 95: "thunderstorm",
       96: "thunderstorm with hail", 99: "thunderstorm with hail"}


def get_weather():
    """The weather where the drone is, right now: wind, gusts, rain, temperature.

    Two free services, tried in turn, because either can be unreachable for a few minutes:
    open-meteo.com first (it also gives gusts and sunset), then the Norwegian weather institute (met.no).
    """
    lat, lon, _, _ = position()
    problems = []
    for service in (weather_open_meteo, weather_met_no):
        try:
            now = service(lat, lon)
        except Exception as error:
            problems.append(f"{service.__name__}: {error}")
            continue
        gusts = now.get("gusts_ms")
        strongest = gusts if gusts is not None else now["wind_ms"]          # no gust reading: judge by the steady wind
        return {"status": "done", **now, "too_windy_to_fly": strongest > WINDY_MS, "windy_above_ms": WINDY_MS}
    return failed("no weather service answered (" + "; ".join(problems) + ")")


def ask_web(host, path):
    """GET one JSON answer from a web service, giving up after 4 seconds."""
    service = http.client.HTTPSConnection(host, timeout=4)
    service.request("GET", path, headers={"User-Agent": "tron-s500-ground-station"})
    answer = json.loads(service.getresponse().read())
    service.close()
    return answer


def weather_open_meteo(lat, lon):
    found = ask_web("api.open-meteo.com",
                    f"/v1/forecast?latitude={lat:.4f}&longitude={lon:.4f}&wind_speed_unit=ms&timezone=auto&forecast_days=1"
                    "&daily=sunset&current=temperature_2m,wind_speed_10m,wind_gusts_10m,wind_direction_10m,precipitation,"
                    "cloud_cover,weather_code")
    now = found["current"]
    return {"sky": SKY.get(now["weather_code"], "unknown"),
            "temperature_c": round(now["temperature_2m"]),
            "wind_ms": round(now["wind_speed_10m"], 1),
            "gusts_ms": round(now["wind_gusts_10m"], 1),
            "wind_from_deg": round(now["wind_direction_10m"]),       # 0 means the wind comes from the north
            "rain_mm": now["precipitation"],
            "cloud_pct": now["cloud_cover"],
            "sunset": found["daily"]["sunset"][0][-5:],              # local time, like 19:48
            "source": "open-meteo.com"}


def weather_met_no(lat, lon):
    found = ask_web("api.met.no", f"/weatherapi/locationforecast/2.0/compact?lat={lat:.4f}&lon={lon:.4f}")
    hour = found["properties"]["timeseries"][0]["data"]
    now, ahead = hour["instant"]["details"], hour.get("next_1_hours", {})
    return {"sky": ahead.get("summary", {}).get("symbol_code", "unknown").split("_")[0],      # "clearsky_day" -> "clearsky"
            "temperature_c": round(now["air_temperature"]),
            "wind_ms": round(now["wind_speed"], 1),
            "gusts_ms": None,                                        # this service gives no gusts here
            "wind_from_deg": round(now["wind_from_direction"]),
            "rain_mm": ahead.get("details", {}).get("precipitation_amount", 0),
            "cloud_pct": round(now["cloud_area_fraction"]),
            "source": "met.no"}


def web_search(question):
    """Answer a general question from the internet. Claude searches the web and gives back a short answer."""
    lat, lon, _, _ = position()
    try:
        answer = anthropic.Anthropic(api_key=setting("ANTHROPIC_API_KEY")).messages.create(
            model="claude-haiku-5-5", max_tokens=400,
            thinking={"type": "disabled"}, output_config={"effort": "low"},     # one search, no pondering: about 2.5 s
            system="Answer in one or two short plain sentences that can be read aloud. No lists, links or symbols. "
                   f"Today is {time.strftime('%A %d %B %Y')}. The person is near latitude {lat:.3f}, longitude {lon:.3f}.",
            tools=[{"type": "web_search_20250305", "name": "web_search", "max_uses": 1}],
            messages=[{"role": "user", "content": question}])
    except anthropic.APIError as error:
        return failed(f"the search did not work: {error}")
    kinds = [part.type for part in answer.content]
    after = len(kinds) - kinds[::-1].index("web_search_tool_result") if "web_search_tool_result" in kinds else 0
    words = " ".join(part.text.strip() for part in answer.content[after:] if part.type == "text").strip()   # only what came after the search
    return {"status": "done", "answer": " ".join(words.split())} if words else failed("the search found no answer")


# Everything Tron can do. The LLM's description of each one is in agent.py (TOOLS).
COMMANDS = {
    "get_status": get_status,
    "takeoff": takeoff,
    "move": move,
    "turn": turn,
    "goto": goto,
    "set_speed": set_speed,
    "orbit": orbit,
    "hold": hold,
    "land": land,
    "return_home": return_home,
    "find_place": find_place,
    "get_weather": get_weather,
    "web_search": web_search,
}


def run(name, *numbers, note="", **named):
    """Run one command by name, time it, and save one line to the trace log.

    This is the only door into the commands: you, the keyboard and the LLM all use it.
    note is extra text for the trace line, e.g. which request and step this is.
    """
    inputs = [f"{n:.7f}".rstrip("0").rstrip(".") for n in numbers] + [f"{k}={v}" for k, v in named.items()]
    call = f"{name}({', '.join(inputs)})"
    start = time.time()
    try:
        result = COMMANDS[name](*numbers, **named)
    except Cancelled:
        halt()
        result = {"status": "cancelled", "reason": "interrupted, now hovering"}
    except Exception as error:                     # a crash is reported, never hidden
        result = failed(f"{type(error).__name__}: {error}")
    result["seconds"] = round(time.time() - start, 1)

    summary = result.get("reason") or ", ".join(f"{k}={v}" for k, v in result.items() if k not in ("status", "seconds"))
    trace("command", f"{note}{call:<18} {result['status']:<9} {summary}  [{result['seconds']} s]")
    return result


if __name__ == "__main__":
    name, numbers = sys.argv[1], [float(x) for x in sys.argv[2:]]
    connect()
    run(name, *numbers)
