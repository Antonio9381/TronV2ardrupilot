"""The queue: the list of flying steps, and the worker that flies them one at a time.

The LLM does not fly and does not wait. It adds steps here and is free again straight away.
This file (plain code, no AI) does the flying and the watching.

There are two queues. Both are first in, first out: steps join at the back and leave from the front.

    urgent   steps someone asked for "now". Always served first.
    plan     the LLM's plan. Served only when urgent is empty and the plan is not paused.

A plan can also hold a "check_in" step. It flies nothing: when the worker reaches it, the plan
pauses and the LLM is handed the results so far, to carry on, change the plan, or stop.

    add a step ──> [ back ...... front ] ──> running ──> result written to the trace
                     enqueue        dequeue   (one step at a time, never two)

    running  the one step in the air right now, or None
    paused   True = the plan waits (after an interruption, Stop, or a step that failed)

The four things that can happen to a queue are the four small functions below: enqueue, dequeue,
put_back and empty. Everything else in this file is built from those.

The worker never asks the LLM anything. It only sends news upwards (see tell): urgent news when a step
did not work, ordinary news when there is nothing left to do. If the internet drops, the plan still
finishes: nothing here needs the LLM.
"""
import threading, time
from collections import deque
import commands
import commands_setup as drone
import chain_of_command as chain

plan = deque()
urgent = deque()
running = None
paused = False
lock = threading.RLock()        # one thread at a time may change the four things above
steps_in_request = {}           # request number -> how many steps it has added, for "step 2/4"
results = []                    # what finished since the LLM was last told
finished = []                   # the same steps as (name, inputs), for the line said when the plan is done
added = {}                      # request number -> the step it added last (the workflow runner watches its step this way)
news = None                     # the bridge sets this: a function(text, urgent) that tells Tron, who tells the person


# ---- the four queue operations ----
def enqueue(queue, step):
    """Join the back of the queue."""
    queue.append(step)


def dequeue(queue):
    """Take the step at the front of the queue. It is no longer in the queue after this."""
    return queue.popleft()


def put_back(queue, step):
    """Return an interrupted step to the front, so it is the first to run on resume."""
    queue.appendleft(step)


def empty(queue):
    """Throw away every step in the queue."""
    queue.clear()


# ---- which step runs next ----
def next_step():
    """Dequeue the step that should run now, or None. This is the whole order of service."""
    if urgent:
        return dequeue(urgent)                          # "now" steps always go first
    if plan and not paused and not chain.manual:
        return dequeue(plan)                            # then the plan, unless it is paused
    return None


def describe(step):
    if "label" in step:
        return step["label"]                            # "the rest of move(...)": a move being finished after an interruption
    def show(value):
        return f"{value:.7f}".rstrip("0").rstrip(".") if isinstance(value, (int, float)) else str(value)
    inputs = ", ".join(f"{k}={show(v)}" for k, v in step["inputs"].items())
    return f"{step['name']}({inputs})"


# ---- what the LLM and the operator can do to the queues ----
def add(name, inputs, when, request, tier=chain.PROMPT, quiet=False):
    """Add one flying step. when is "plan" (back of the plan) or "now" (interrupt and do it first).

    quiet=True: no news is sent about this step. A workflow uses it, because it reports on itself.
    """
    global paused
    with lock:
        steps_in_request[request] = steps_in_request.get(request, 0) + 1
        step = {"name": name, "inputs": inputs, "request": request, "tier": tier,
                "number": steps_in_request[request], "from_plan": when == "plan", "quiet": quiet}
        added[request] = step
        # nothing in the way: this step starts at once, so whoever asked can be told at once if it is refused
        step["asker_waits"] = not running and not urgent and (when == "now" or not plan)
        if not plan and not (running and running["from_plan"]):
            paused = False                              # nothing left to hold back

        # Flying to the same fixed place twice in a row is never wanted. If it is already flying or waiting, say so
        # and add nothing. (An AI that is unsure sometimes asks twice; this makes that harmless.)
        last = plan[-1] if plan else urgent[-1] if urgent else running
        if name in ("goto", "land", "return_home") and last and last["name"] == name and last["inputs"] == inputs:
            steps_in_request[request] -= 1
            where = "being flown right now" if last is running else "waiting in the plan"
            return {"status": "done", "reason": f"{describe(last)} is already {where}: nothing was added, and nothing needs clearing"}

        if when == "plan":
            if paused:
                step["result"] = {"status": "blocked", "reason": f"the plan is paused with {len(plan)} earlier steps "
                                                                 "waiting: call resume_plan or clear_plan first"}
                return step["result"]
            enqueue(plan, step)
            drone.trace("queued", f"#{request} {step['number']}. {describe(step)}")
            ahead = len(plan) - 1 + (1 if running else 0)        # steps that will fly before this one
            answer = ({"status": "started", "reason": "the drone is doing it now"} if not ahead else
                      {"status": "added to the plan", "steps_before_it": ahead})
    if when == "plan":
        return refused_at_once(step) or answer
    with lock:

        # "now": interrupt whatever a different request is flying, if this tier is allowed to
        if urgent and urgent[0]["request"] != request:
            empty(urgent)                               # an older "now" request is replaced by this one
        if running and running["request"] != request:
            if not chain.can_interrupt(tier, running["tier"]):
                step["result"] = {"status": "blocked", "reason": f"{describe(running)} has priority and cannot be interrupted"}
                return step["result"]
            drone.cancel.set()                          # the running step stops and hovers
        waiting = ""
        if plan or (running and running["from_plan"]):
            paused = True
            flying = running if running and running["from_plan"] else None
            again = flying and flying["name"] in chain.RESUMABLE        # will it be repeated on resume?
            held = ([describe(flying)] if again else []) + [describe(s) for s in plan]
            waiting = f"paused the earlier plan, still to do: {', '.join(held) or 'nothing'}"
            if flying and not again:
                waiting += f". {describe(flying)} was stopped partway and will not be repeated"
            drone.trace("interrupt", f"#{request} {waiting}")
        enqueue(urgent, step)
        drone.trace("now", f"#{request} {step['number']}. {describe(step)}")
        answer = {"status": "started", "earlier_plan": waiting or "nothing was waiting"}
    return refused_at_once(step) or answer


def refused_at_once(step):
    """A safety rule refuses a step in the first few milliseconds, before anything flies.

    If this step could start straight away, wait up to a second to see whether it is refused, and if so
    return that refusal. Whoever asked then hears "blocked, because ..." as the answer to the request,
    not as surprise news a moment later. Returns None when the step was accepted (or had to wait its turn).
    """
    give_up = time.time() + 1
    while step["asker_waits"] and time.time() < give_up:
        with lock:
            if "result" in step or ("started" in step and time.time() - step["started"] > 0.5):
                break                                   # it finished, or it has been flying for half a second
        time.sleep(0.02)
    with lock:
        step["asker_waits"] = False                     # from here on, the worker reports this step as news
        result = step.get("result")
        return result if result and result["status"] == "blocked" else None


def stop(why):
    """Stop now and hover. The plan is kept but paused. Used by Stop, Esc, Manual control and the LLM's hold."""
    global paused
    with lock:
        drone.trace("operator", why)
        empty(urgent)
        paused = bool(plan) or bool(running and running["from_plan"] and running["name"] in chain.RESUMABLE)
        if running:
            drone.cancel.set()          # the running step sees this, stops the drone and hovers
        else:
            drone.halt()
        return {"status": "done", "reason": "hovering, the rest of the plan is paused" if paused else "hovering"}


def resume(request):
    """Un-pause: the worker carries on from the front of the plan."""
    global paused
    with lock:
        if chain.manual:
            return {"status": "blocked", "reason": "manual control is on"}
        if not plan:
            return {"status": "blocked", "reason": "there is no paused plan"}
        paused = False
        drone.trace("resumed", f"#{request} {', '.join(describe(s) for s in plan)}")
        return {"status": "done", "reason": f"carrying on with {', '.join(describe(s) for s in plan)}. "
                                            "These steps are in the plan already: do not add them again"}


def clear(request):
    """Throw away the steps still waiting in the plan. The step in the air, if any, is not touched."""
    global paused
    with lock:
        dropped = len(plan)
        empty(plan)
        paused = False
        drone.trace("cleared", f"#{request} dropped {dropped} waiting steps")
        return {"status": "done", "reason": f"dropped {dropped} waiting steps"}


def state():
    """What the queues hold right now, as text for the LLM."""
    with lock:
        return (f"flying now: {describe(running) if running else 'no step'}. "
                f"Waiting: {', '.join(describe(s) for s in list(urgent) + list(plan)) or 'nothing'}. "
                f"Plan paused: {'yes' if paused else 'no'}")


# ---- the worker ----
def work():
    """Runs forever in its own thread: dequeue the next step, fly it, record what happened, repeat."""
    global running, paused
    while True:
        time.sleep(0.05)
        with lock:
            if running:
                continue                                # one at a time
            step = next_step()
            if step is None:
                continue                                # nothing to do right now
            running = step
            step["started"] = time.time()
            drone.cancel.clear()

        note = f"#{step['request']} step {step['number']}/{steps_in_request[step['request']]}  "
        if step["name"] == "check_in":                  # not a flight: pause here and let the LLM look
            with lock:
                running = None
                paused = bool(plan)
                drone.trace("check_in", f"{note}{step['inputs']['note']}")
                tell(f"Check-in reached: {step['inputs']['note']}. So far: {'; '.join(results) or 'nothing yet'}. "
                     f"{len(plan)} steps are waiting, paused. Look at the results, then call resume_plan to carry on, "
                     "or clear_plan and plan again.", urgent=False)
            continue
        if step["name"] == "move":                      # remember where this move ends, so it can be finished if interrupted
            try:
                step["ends_at"] = commands.move_target(**step["inputs"])
            except Exception:
                pass
        result = commands.run(step["name"], note=note, **step["inputs"])       # this line flies the drone

        with lock:
            running = None
            if result["status"] == "cancelled" and step["from_plan"] and step["name"] in chain.RESUMABLE:
                if "ends_at" in step:                   # a move: finish it later as a goto to the same end point
                    lat, lon, alt, _ = step.pop("ends_at")
                    step.update(label=f"the rest of {describe(step)}", name="goto",
                                inputs={"lat": round(lat, 7), "lon": round(lon, 7), "alt_m": round(alt, 1)})
                put_back(plan, step)                    # it will be first again on resume
                continue
            step["result"] = result
            if result["status"] == "cancelled" or step["tier"] == chain.OPERATOR or step["quiet"]:
                continue                                # someone stopped it, pressed a button, or a workflow is watching: no news needed
            if result["status"] == "blocked" and step["asker_waits"]:
                empty(urgent)                           # refused at once: add() hands this to whoever asked
                paused = bool(plan)
                continue
            results.append(f"{describe(step)} {result['status']}: {result.get('reason', '')}")
            finished.append((step["name"], step["inputs"]))
            if result["status"] != "done":
                empty(urgent)
                paused = bool(plan)                     # do not fly on past a step that did not work
                tell(f"A step did not work. {'; '.join(results)}."
                     + (f" {len(plan)} later steps are paused." if plan else ""), urgent=True)
            elif not urgent and not plan:
                tell(f"All steps are finished. {'; '.join(results)}.", urgent=False, say=done_line(finished))


def done_line(steps):
    """What Tron says when everything asked for is finished. Written here, in code: the AI is not asked.

    Only the end of a flight is worth saying: "Landed." and "Landed safely at home."
    Everything else (a take-off, a move, a turn) finishes silently: the person can see it. '' means say nothing.
    """
    name, inputs = steps[-1]
    return {"land": "Landed.", "return_home": "Landed safely at home."}.get(name, "")


def tell(text, urgent, say=None):
    """Send news up to Tron. urgent=True cuts into the conversation; False waits until nobody is speaking.

    say: the exact words to speak, or '' for silence. When given, Tron is not asked to phrase anything.
    """
    results.clear()
    finished.clear()
    if news:
        threading.Thread(target=news, args=(text, urgent, say), daemon=True).start()
