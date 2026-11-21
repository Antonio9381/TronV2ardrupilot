"""The chain of command: who is allowed to interrupt whom.

Lower number = more authority. Someone can interrupt anything at their own tier or below, never above.

    1  PILOT      the RC switch and ArduPilot's own failsafes. Enforced by the drone itself:
                  when the pilot flips out of GUIDED, every flying command refuses to run.
    2  OPERATOR   the keyboard and the page: Stop, Esc, Manual control, the Land / Return home buttons.
    3  PROMPT     a flying command a person asks the LLM to do "now" ("turn left").
    4  PLAN       the steps already waiting in the queue (a waypoint, a multi-step mission).

So "turn left" (3) pauses a waypoint (4). Stop (2) cancels both. The RC switch (1) beats everything.

Commands come in two kinds:
    FLYING   move the drone. One at a time, through the queue. These are the only things that interrupt.
    INSTANT  only read or set something. Run at once, any time, and never touch the flight.
"""

PILOT, OPERATOR, PROMPT, PLAN = 1, 2, 3, 4

FLYING = {"takeoff", "move", "turn", "goto", "orbit", "land", "return_home"}
INSTANT = {"get_status", "set_speed", "find_place", "get_weather", "web_search"}     # later: take_photo, start_recording ...

# An interrupted step goes back to the front of the plan, so "carry on" finishes it.
# goto, orbit, land and return_home are simply run again: they aim at a fixed place.
# move is finished as a goto to the point it was heading for (the queue remembers that point when the move starts),
# so "5 m forward" is never flown twice. turn is the one exception: it takes two seconds, so it is just dropped.
RESUMABLE = {"goto", "orbit", "land", "return_home", "move"}

manual = False      # True while Manual control is on: the keyboard flies, the plan waits, prompts are refused


def can_interrupt(new_tier, running_tier):
    """May something at new_tier cut in on something at running_tier?"""
    return new_tier <= running_tier
