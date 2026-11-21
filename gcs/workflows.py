"""Workflows: a saved list of steps the drone runs by itself. Like n8n, for a drone.

A workflow is one small JSON file in gcs/workflows/:

    {"name": "Square patrol", "repeat": 2,
     "steps": [{"kind": "takeoff", "inputs": {"alt_m": 10}},
               {"kind": "move",    "inputs": {"forward_m": 20, "right_m": 0, "up_m": 0}}, ...]}

There are two sorts of step (KINDS below lists them all):

    flying   takeoff, move, turn, goto, orbit, land, return_home
             These go through the same queue as Tron's steps (llm_queue.py), so the same safety limits,
             the same chain of command and the same trace apply. A workflow gets no special powers.
    other    wait, weather, record, report. These run right here and never touch the flight.

The runner is plain code with no AI in it. It does one step after another and keeps a live picture
of the run for the page. One workflow runs at a time.

Anything that interrupts the drone stops the workflow: Stop, Esc, Manual control, or a "now" step from Tron.
"""
import json, re, threading, time
from pathlib import Path
import commands
import commands_setup as drone
import chain_of_command as chain
import llm_queue

FOLDER = Path(__file__).parent / "workflows"
REPORTS = Path(__file__).parent.parent / "logs" / "reports"
MAX_REPEAT = 20

# Every kind of step: its name on the page, and its inputs as (label, starting value).
# A number means the input is a number, text means text, True/False means a yes/no switch.
KINDS = {
    "takeoff":     {"label": "Take off",    "group": "Fly",  "inputs": {"alt_m": ("Height, metres", 10)}},
    "move":        {"label": "Move",        "group": "Fly",  "inputs": {"forward_m": ("Forward, metres (minus is back)", 10),
                                                                        "right_m": ("Right, metres (minus is left)", 0),
                                                                        "up_m": ("Up, metres (minus is down)", 0)}},
    "turn":        {"label": "Turn",        "group": "Fly",  "inputs": {"degrees": ("Degrees (plus is right, minus is left)", 90)}},
    "goto":        {"label": "Fly to point", "group": "Fly", "inputs": {"lat": ("Latitude", 0.0), "lon": ("Longitude", 0.0),
                                                                        "alt_m": ("Height, metres", 10)}},
    "orbit":       {"label": "Orbit",       "group": "Fly",  "inputs": {"radius_m": ("Radius, metres", 10), "laps": ("Laps", 1)}},
    "return_home": {"label": "Return home", "group": "Fly",  "inputs": {}},
    "land":        {"label": "Land",        "group": "Fly",  "inputs": {}},
    "wait":        {"label": "Wait",        "group": "Flow", "inputs": {"seconds": ("Seconds to hover", 5)}},
    "weather":     {"label": "Check weather", "group": "Data", "inputs": {"stop_if_windy": ("Stop the workflow if it is too windy", True)}},
    "record":      {"label": "Record data", "group": "Data", "inputs": {"label": ("Name for this reading", "reading")}},
    "report":      {"label": "Write report", "group": "Data", "inputs": {"title": ("Report title", "Flight report")}},
}

run = None                  # the run going on now, or the last one that finished (see start for what is in it)
lock = threading.Lock()
news = None                 # the bridge sets this: a function(text, urgent) that tells Tron, who tells the person


# ---- saving and loading ----
def file_for(name):
    return FOLDER / (re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-") + ".json")


def saved():
    """Every saved workflow, by name."""
    FOLDER.mkdir(exist_ok=True)
    return sorted((json.loads(f.read_text()) for f in FOLDER.glob("*.json")), key=lambda w: w["name"].lower())


def checked(workflow):
    """The workflow, cleaned up, or an error if something in it makes no sense."""
    name = str(workflow.get("name", "")).strip()[:60]
    if not file_for(name).stem:
        raise ValueError("give the workflow a name")
    steps = []
    for number, step in enumerate(workflow.get("steps", []), 1):
        kind = KINDS.get(step.get("kind"))
        if not kind:
            raise ValueError(f"step {number}: there is no step called {step.get('kind')}")
        inputs = {}
        for key, (label, start) in kind["inputs"].items():
            value = step.get("inputs", {}).get(key, start)
            try:
                inputs[key] = bool(value) if isinstance(start, bool) else str(value)[:80] if isinstance(start, str) else float(value)
            except (TypeError, ValueError):
                raise ValueError(f"step {number} ({kind['label']}): {label} must be a number")
        steps.append({"kind": step["kind"], "inputs": inputs})
    if not steps:
        raise ValueError("add at least one step")
    repeat = max(1, min(MAX_REPEAT, int(workflow.get("repeat", 1) or 1)))
    return {"name": name, "repeat": repeat, "steps": steps}


def save(workflow):
    workflow = checked(workflow)
    FOLDER.mkdir(exist_ok=True)
    file_for(workflow["name"]).write_text(json.dumps(workflow, indent=2) + "\n")
    return workflow


def delete(name):
    file_for(name).unlink(missing_ok=True)


# ---- running ----
def start(workflow, request):
    """Start a run in its own thread. Returns blocked if the drone is busy."""
    global run
    try:
        workflow = checked(workflow)
    except ValueError as error:
        return drone.blocked(str(error))
    with lock:
        if run and run["status"] == "running":
            return drone.blocked(f'the workflow "{run["name"]}" is already running')
        if chain.manual:
            return drone.blocked("manual control is on")
        with llm_queue.lock:
            if llm_queue.running or llm_queue.urgent or llm_queue.plan:
                return drone.blocked("the drone is busy with other steps: wait for them or press Stop first")
        run = {"name": workflow["name"], "request": request, "status": "running", "round": 1, "rounds": workflow["repeat"],
               "at": None, "started": time.time(), "data": [], "report": None, "reason": "",
               "steps": [{**step, "status": "waiting", "result": None} for step in workflow["steps"]]}
    drone.trace("user", f'#{request} (workflow) Run "{workflow["name"]}"'
                        + (f', {workflow["repeat"]} times' if workflow["repeat"] > 1 else ""))
    threading.Thread(target=work, args=(run,), daemon=True).start()
    return drone.done(f'started "{workflow["name"]}"')


def stop():
    """Stop the run and hover. The same as pressing Stop: the runner notices and ends the run."""
    if run and run["status"] == "running":
        return llm_queue.stop(f'workflow "{run["name"]}" stopped by the person')
    return drone.blocked("no workflow is running")


def work(this):
    """The runner: one step after another, round after round, until done or something stops it."""
    for this["round"] in range(1, this["rounds"] + 1):
        for step in this["steps"]:
            step.update(status="waiting", result=None)          # a fresh round: wipe the last round's ticks
        for number, step in enumerate(this["steps"]):
            this["at"] = number
            step["status"] = "running"
            began = time.time()
            result = do(step, this)
            result["seconds"] = round(time.time() - began, 1)
            step.update(status=result["status"], result=result)
            if result["status"] != "done":
                return finish(this, "stopped" if result["status"] == "cancelled" else "failed",
                              f"step {number + 1} ({KINDS[step['kind']]['label']}) {result['status']}: {result.get('reason', '')}")
    finish(this, "done", f"{len(this['steps'])} steps" + (f", {this['rounds']} times" if this["rounds"] > 1 else ""))


def finish(this, status, reason):
    this.update(status=status, reason=reason, at=None, seconds=round(time.time() - this["started"]))
    drone.trace("workflow", f'#{this["request"]} "{this["name"]}" {status}: {reason}')
    if status != "done":
        llm_queue.clear(this["request"])                        # nothing of ours is left waiting in the plan
    if news and status != "stopped":                            # the person stopped it themselves: no need to tell them
        saved_to = f" The report is saved as {Path(this['report']).name}." if this["report"] else ""
        news(f'The workflow "{this["name"]}" ' + ("finished: " if status == "done" else "stopped early: ") + reason + "." + saved_to,
             urgent=status != "done")


def do(step, this):
    """Do one step and return its result: done, blocked, failed or cancelled."""
    kind, inputs, note = step["kind"], step["inputs"], f"#{this['request']} workflow  "
    if kind in chain.FLYING:
        return fly(kind, inputs, this["request"])
    if kind == "wait":
        end = time.time() + inputs["seconds"]
        while time.time() < end:
            if interrupted():
                return {"status": "cancelled", "reason": "interrupted while waiting"}
            time.sleep(0.1)
        return drone.done(f"waited {inputs['seconds']:g} s")
    if kind == "weather":
        result = commands.run("get_weather", note=note)
        this["data"].append({"what": "weather", "time": time.strftime("%H:%M:%S"), **result})
        if result["status"] == "done" and inputs["stop_if_windy"] and result["too_windy_to_fly"]:
            return drone.blocked(f"too windy to fly: gusts {result.get('gusts_ms', result['wind_ms'])} m/s")
        return result
    if kind == "record":
        result = commands.run("get_status", note=note)
        this["data"].append({"what": inputs["label"], "time": time.strftime("%H:%M:%S"), **result})
        return result
    if kind == "report":
        return write_report(inputs["title"], this)
    return drone.failed(f"no step called {kind}")


def fly(kind, inputs, request):
    """Put one flying step on the queue and wait here until the worker has flown it."""
    inputs = {key: int(value) if key == "laps" else value for key, value in inputs.items()}
    answer = llm_queue.add(kind, inputs, "plan", request, tier=chain.PLAN, quiet=True)
    if answer["status"] == "blocked":
        return answer
    step = llm_queue.added[request]
    while "result" not in step:
        if interrupted() and llm_queue.running is not step:
            return {"status": "cancelled", "reason": "interrupted, now hovering"}
        time.sleep(0.1)
    return dict(step["result"])


def interrupted():
    """Did Stop, Manual control or a "now" step from Tron cut in? Any of them pauses the plan."""
    return llm_queue.paused or chain.manual


def write_report(title, this):
    """Everything this run did and recorded, as a text file in logs/reports/."""
    REPORTS.mkdir(parents=True, exist_ok=True)
    lines = [f"# {title}", "", f"Workflow: {this['name']}", f"Date: {time.strftime('%Y-%m-%d %H:%M')}",
             f"Round: {this['round']} of {this['rounds']}", "", "## Steps", ""]
    for number, step in enumerate(this["steps"], 1):
        result = step["result"]
        if result:
            lines.append(f"{number}. {KINDS[step['kind']]['label']}: {result['status']}"
                         + (f", {result['reason']}" if result.get("reason") else "") + f" ({result.get('seconds', 0)} s)")
    lines += ["", "## Data recorded", ""]
    for reading in this["data"]:
        facts = ", ".join(f"{key} {value}" for key, value in reading.items() if key not in ("what", "time", "status", "seconds"))
        lines.append(f"- {reading['time']}  {reading['what']}: {facts}")
    if not this["data"]:
        lines.append("Nothing was recorded. Add a Record data step before the report.")
    file = REPORTS / f"{time.strftime('%Y-%m-%d-%H%M%S')}-{file_for(this['name']).stem}.md"
    file.write_text("\n".join(lines) + "\n")
    this["report"] = str(file)
    this["report_text"] = "\n".join(lines)
    return drone.done(f"saved {file.name}")


def state():
    """One sentence for Tron's state line, so he knows when a workflow is flying the drone."""
    if run and run["status"] == "running":
        return f' The person\'s saved workflow "{run["name"]}" is running (step {(run["at"] or 0) + 1} of {len(run["steps"])}).'
    return ""


# Two examples to start from, written the first time the folder is empty.
EXAMPLES = [
    {"name": "Square patrol", "repeat": 1, "steps":
        [{"kind": "takeoff", "inputs": {"alt_m": 10}}]
        + [{"kind": kind, "inputs": inputs} for _ in range(4)
           for kind, inputs in (("move", {"forward_m": 20, "right_m": 0, "up_m": 0}), ("turn", {"degrees": 90}))]
        + [{"kind": "return_home", "inputs": {}}]},
    {"name": "Site data run", "repeat": 1, "steps": [
        {"kind": "weather", "inputs": {"stop_if_windy": True}},
        {"kind": "takeoff", "inputs": {"alt_m": 15}},
        {"kind": "record", "inputs": {"label": "over home"}},
        {"kind": "move", "inputs": {"forward_m": 30, "right_m": 0, "up_m": 0}},
        {"kind": "record", "inputs": {"label": "30 m out"}},
        {"kind": "orbit", "inputs": {"radius_m": 10, "laps": 1}},
        {"kind": "record", "inputs": {"label": "after the orbit"}},
        {"kind": "return_home", "inputs": {}},
        {"kind": "report", "inputs": {"title": "Site data run"}}]},
]
if not FOLDER.exists():
    for example in EXAMPLES:
        save(example)
