"""The checks to pass before a real flight. Run it with the bridge running:

    python3 preflight.py

It asks the bridge (GET /preflight), which asks the drone, and prints one line per check:

    ok     fine
    WARN   it will fly, but read this first
    FAIL   do not fly until this is fixed

It only reads. It never changes a setting on the drone: its safety settings are yours to set, in QGroundControl.
The settings it looks at are ArduPilot's own safety nets. They work even if this laptop, the radio or the AI stops:

    FS_THR_ENABLE      what the drone does if it loses the RC controller
    FS_GCS_ENABLE      what it does if it loses the laptop (the telemetry radio)
    BATT_FS_LOW_ACT    what it does when the battery is low
    FENCE_ENABLE       the drone's own fence: how far and how high it may go, whatever our code asks for
"""
import json, sys, urllib.request
import commands
import commands_setup as drone

MIN_SATELLITES = 8


def checks():
    """Every check, as a list of {"check", "result", "detail"}. result is "ok", "warn" or "fail"."""
    found = []

    def add(check, result, detail):
        found.append({"check": check, "result": result, "detail": detail})

    unread = []

    def setting(name):
        value = drone.get_setting(name)
        if value is None:
            value = drone.get_setting(name)             # the radio can lose a question: ask twice
        if value is None:
            unread.append(name)
        return None if value is None else round(value, 2)

    simulator = setting("SIM_SPEEDUP") is not None
    add("What this is", "warn" if simulator else "ok",
        "the simulator, not the real drone" if simulator else "a real drone")
    add("Limits", "fail" if commands.SIMULATOR else "ok",
        f"one move {commands.MAX_MOVE_M} m, {commands.MAX_FROM_HOME_M} m from home, {commands.MAX_ALT_M} m high, "
        f"{commands.MAX_SPEED_MS} m/s" + (" (simulator limits: restart the bridge without --sim)" if commands.SIMULATOR else ""))

    try:
        gps, battery = drone.read("GPS_RAW_INT"), drone.read("SYS_STATUS")
        mode, armed = drone.mode(), drone.armed()
    except TimeoutError:
        add("Telemetry", "fail", "nothing is arriving from the drone: check the radio and MAVProxy")
        return found
    add("Telemetry", "ok", f"arriving, mode {mode}, {'ARMED' if armed else 'disarmed'}")

    try:                                    # the radio's own report of its signal, if it sends one
        radio = drone.read("RADIO_STATUS", max_age=10, timeout=3)
        add("Radio signal", "warn" if radio.rssi < 60 or radio.remrssi < 60 else "ok",
            f"laptop end {radio.rssi}, drone end {radio.remrssi} (above 100 is strong, below 60 is weak)")
    except TimeoutError:
        add("Radio signal", "warn", "the radio is not reporting its signal strength")

    fix = gps.fix_type >= 3
    add("GPS", "fail" if not fix else "warn" if gps.satellites_visible < MIN_SATELLITES else "ok",
        f"{'3D fix' if fix else 'no fix yet'}, {gps.satellites_visible} satellites (want {MIN_SATELLITES} or more)")

    percent, volts = drone.battery()                        # corrected by the voltage: see battery() in commands_setup.py
    if battery.battery_remaining - percent > 10:
        add("Battery", "fail" if percent < commands.MIN_BATTERY_PCT else "warn", f"about {percent}%, {volts:.1f} V. The drone itself says "
            f"{battery.battery_remaining}%, but it assumes the battery was full when it was switched on: the voltage says otherwise")
    elif percent < 0:
        add("Battery", "warn", f"{volts:.1f} V, but the drone reports no percentage (set BATT_CAPACITY). "
                               "The low-battery warning and the take-off battery check will not work")
    else:
        add("Battery", "fail" if percent < commands.MIN_BATTERY_PCT else "warn" if percent < 50 else "ok", f"{percent}%, {volts:.1f} V")

    rc = setting("FS_THR_ENABLE")
    add("Lost RC controller", "fail" if not rc else "ok",
        "FS_THR_ENABLE is off: the drone would do nothing if the RC controller dropped out" if not rc
        else f"FS_THR_ENABLE = {rc:g}: the drone acts by itself if the RC controller drops out")
    gcs = setting("FS_GCS_ENABLE")
    add("Lost laptop link", "warn" if not gcs else "ok",
        "FS_GCS_ENABLE is off: if the laptop or radio fails mid-flight the drone hovers where it is until you take over by RC"
        if not gcs else f"FS_GCS_ENABLE = {gcs:g}: the drone acts by itself if the laptop link drops out")
    low = setting("BATT_FS_LOW_ACT")
    add("Low battery action", "warn" if not low else "ok",
        "BATT_FS_LOW_ACT is off: the drone will not come home by itself on a low battery" if not low
        else f"BATT_FS_LOW_ACT = {low:g}: the drone acts by itself on a low battery")

    fence = setting("FENCE_ENABLE")
    if not fence:
        add("The drone's own fence", "warn", "FENCE_ENABLE is off: only our code's limits hold the drone in")
    else:
        radius, top = setting("FENCE_RADIUS"), setting("FENCE_ALT_MAX")
        tight = (radius or 0) < commands.MAX_FROM_HOME_M or (top or 0) < commands.MAX_ALT_M
        add("The drone's own fence", "warn" if tight else "ok",
            f"on: {radius:g} m out, {top:g} m up" + (". That is inside our code's limits, so the fence will trip first" if tight else ""))

    avoid, sensor = setting("AVOID_ENABLE"), setting("PRX1_TYPE")
    add("Obstacle avoidance", "ok" if not avoid or not sensor else "warn",
        "off, as chosen for now: nothing stops the drone flying into things, so fly in the open"
        if not avoid or not sensor else f"ON in the drone (AVOID_ENABLE {avoid:g}, PRX1_TYPE {sensor:g}): it may stop or slow moves our code asks for. "
                                        "Set AVOID_ENABLE to 0 in QGroundControl if you want it off")
    planner = setting("OA_TYPE")
    add("Obstacle path planning", "fail" if planner else "ok",
        f"OA_TYPE = {planner:g}: the drone re-routes moves around what its lidar sees, so it will not fly where our code sends it. "
        "Set OA_TYPE to 0 and restart the drone" if planner else "off" if planner == 0 else "could not read OA_TYPE")
    new_name, old_name = setting("RTL_ALT_M"), setting("RTL_ALT")     # ArduCopter 4.7 calls it RTL_ALT_M (metres); older ones RTL_ALT (cm)
    home_height = new_name if new_name is not None else (old_name or 0) / 100
    add("Height it flies home at", "ok", f"it climbs to {home_height:g} m to fly home: check that clears the trees and buildings around you"
        if home_height else "it flies home at whatever height it is at. Check that clears the trees and buildings around you")
    if not armed:
        ready = drone.ready_to_arm()
        add("Drone says Ready", "ok" if ready else "fail",
            "its own pre-arm checks pass" if ready else f"its own pre-arm checks fail: {drone.drone_said(40) or 'wait 30 s for it to say why, or look in QGroundControl'}")
    for name in sorted(set(unread)):
        if name not in ("SIM_SPEEDUP", "RTL_ALT", "RTL_ALT_M", "FENCE_RADIUS", "FENCE_ALT_MAX"):
            add(f"Could not read {name}", "warn", "the drone did not answer, so the line above about it may be wrong. Run this again")
    add("Armed", "warn" if armed else "ok", "the drone is ARMED right now" if armed else "disarmed, on the ground")
    return found


if __name__ == "__main__":
    try:
        found = json.loads(urllib.request.urlopen("http://localhost:5336/preflight", timeout=60).read())
    except OSError:
        sys.exit("The bridge is not running. Start it first: python3 bridge.py")
    words = {"ok": "ok  ", "warn": "WARN", "fail": "FAIL"}
    for line in found:
        print(f"  {words[line['result']]}  {line['check']:<24} {line['detail']}")
    fails, warns = [sum(line["result"] == kind for line in found) for kind in ("fail", "warn")]
    print("\n" + ("DO NOT FLY: fix the FAIL lines first." if fails else
                  f"Nothing is stopping a flight. Read the {warns} WARN lines first." if warns else "All clear."))
