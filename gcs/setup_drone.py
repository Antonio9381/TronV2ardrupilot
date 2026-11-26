"""Set up a new flight controller for Tron. Run it once per drone (or after its settings were reset):

    python3 setup_drone.py

MAVProxy must be running (it is how this reaches the drone). The bridge can be running too, or not.
The drone must be on the ground and disarmed.

It changes only the settings in WANTED below: the ones the first real flights proved Tron needs.
It shows you what it will change and waits for you to type yes. Then it reads each one back to prove it took.

It does NOT touch the drone's safety nets (lost RC, lost laptop, low battery, fence, the RC switches).
Those depend on where and how you fly, so they are yours to set in QGroundControl. It only shows them,
and preflight.py checks them before every flight.
"""
import sys
import commands_setup as drone

# setting: (the value Tron needs, why)
WANTED = {
    "AVOID_ENABLE": (0, "or the drone will not arm with anything within 60 cm of the lidar"),
    "OA_TYPE":      (0, "or its path planner re-routes moves, and it will not fly where Tron sends it"),
    "ATC_RATE_WPY_MAX": (100, "the fastest it may turn when told to, in degrees a second. At the usual 60 a full spin takes 6 s, not 4"),
    "WP_YAW_BEHAVIOR": (1, "so the drone turns to face home and flies back nose-first, not sideways or backwards"),
}

# shown, never changed: set these yourself in QGroundControl
YOURS = {
    "FS_THR_ENABLE":   "what it does if it loses the RC controller (0 is off)",
    "FS_GCS_ENABLE":   "what it does if it loses the laptop (0 is off)",
    "BATT_FS_LOW_ACT": "what it does on a low battery (0 is nothing)",
    "FENCE_ENABLE":    "the drone's own fence (0 is off)",
    "BATT_CAPACITY":   "the battery size in mAh: it must match your battery",
    "RTL_ALT_M":       "how high it climbs to fly home, in metres: it must clear the trees around you",
}

SIDE_PORT = "udpin:0.0.0.0:14553"       # MAVProxy's spare output, so this does not fight the bridge for 14551


def ask(name):
    """Read one setting. The radio loses messages, so ask up to three times."""
    for _ in range(3):
        value = drone.get_setting(name)
        if value is not None:
            return round(value, 2)
    return None


if __name__ == "__main__":
    print("connecting to the drone ...")
    try:
        drone.connect(SIDE_PORT)
    except (TimeoutError, OSError) as error:
        sys.exit(f"Nothing is arriving from the drone ({error}). Start MAVProxy first, with --out=udp:127.0.0.1:14553")
    if drone.armed():
        sys.exit("The drone is ARMED. Land and disarm it first: settings are never changed in the air.")

    print("\nSettings Tron needs:")
    to_change = []
    for name, (wanted, why) in WANTED.items():
        now = ask(name)
        if now is None:
            print(f"  ??    {name:<16} the drone did not answer. Run this again")
        elif now == wanted:
            print(f"  ok    {name:<16} {now:g}")
        else:
            print(f"  WRONG {name:<16} {now:g}, must be {wanted:g}: {why}")
            to_change.append(name)

    print("\nYour safety settings (not changed here, set them in QGroundControl):")
    for name, what in YOURS.items():
        now = ask(name)
        print(f"        {name:<16} {'no answer' if now is None else f'{now:g}':<10} {what}")

    if not to_change:
        sys.exit("\nNothing to change. Run python3 preflight.py before you fly.")
    if input(f"\nChange {', '.join(to_change)} on the drone? Type yes: ").strip().lower() != "yes":
        sys.exit("Nothing was changed.")

    failed = []
    for name in to_change:
        wanted = WANTED[name][0]
        for _ in range(3):                      # send, then read it back: a lost message must not look like success
            drone.set_setting(name, wanted)
            if ask(name) == wanted:
                break
        else:
            failed.append(name)
        print(f"  {'FAILED' if name in failed else 'set   '} {name} = {wanted:g}")
    if failed:
        sys.exit(f"\nCould not set {', '.join(failed)}. Check the radio link and run this again.")
    print("\nDone. Now restart the drone (unplug and replug its battery): OA_TYPE only takes effect after a restart.")
    print("Then run python3 preflight.py.")
