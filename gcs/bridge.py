"""The bridge: one program that stays connected to the drone, and everything else talks to it.

    app / test page  --HTTP-->  bridge  --MAVLink-->  MAVProxy  -->  drone (simulated or real)

This file is only the front door. The thinking is in four other files:
    commands.py          what the drone can do
    chain_of_command.py  who may interrupt whom
    llm_queue.py         the plan, and the worker that flies it one step at a time
    agent.py             the LLM that turns words into steps

Start it:   python3 bridge.py        then open http://localhost:5336

What the app can ask for:
    GET  /status    the drone, who has control, the queue, the conversation, the last trace lines
    POST /prompt    {"text": "take off to 5 metres"}        typed words, answered by the LLM
    POST /tool      {"name": "takeoff", "inputs": {"alt_m": 5, "when": "plan"}}
                    one of Tron's tools, for the voice Tron (ElevenLabs), who does his own thinking
    POST /command   {"name": "land", "inputs": {}}          an operator button: runs now, ahead of the LLM
    POST /stop      stop and hover; the plan is kept, paused
    POST /resume    carry on with the paused plan
    POST /manual    {"on": true}       switch keyboard flying on or off
    POST /keys      {"forward": 1, "right": 0, "up": 0, "turn": 0}   which way the keys are pushing, -1 to 1
    GET  /preflight the checks to pass before a real flight           (run: python3 preflight.py)
    GET  /workflows the saved workflows and the run going on now      (the Workflow tab, see workflows.py)
    POST /workflows/save, /workflows/delete, /workflows/run, /workflows/stop
    POST /voicelog  {"text": "..."}    the page reporting a voice problem (connected, dropped, error), for the trace
    POST /say       {"text": "..."}    the words spoken in Tron's ElevenLabs voice, as MP3
    GET  /voice     a one-time link for a spoken conversation with the ElevenLabs voice agent
    POST /heard     {"who": "you", "text": "..."}   what was said in that conversation, for the trace
"""
import json, math, mimetypes, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import commands
import commands_setup as drone
import chain_of_command as chain
import llm_queue
import agent
import workflows
import preflight

PORT = 5336
HERE = Path(__file__).parent
KEY_SPEED_MS = 1.5      # keyboard flying: forwards and sideways
KEY_CLIMB_MS = 0.7      # up and down
KEY_TURN_DEG_S = 40     # turning
LOW_BATTERY_PCT = 25    # the person is told once when the battery falls to this in flight
CRITICAL_BATTERY_PCT = 15   # and told again, more firmly, at this
VOICE = "PA1XYeK584cPbgobwKAc"      # "Daryl", Tron's voice in the TRON Fly app

keys = {"forward": 0, "right": 0, "up": 0, "turn": 0}
keys_at = 0             # when the keys last arrived
chat = []               # the conversation, for the page: {"n": 1, "who": "you" or "tron", "text": "..."}
requests = 0            # every prompt gets a number, so each trace line can be tied back to it
voice_request = None    # the number of the spoken request the voice agent is working on
voice_seen = 0          # when the page last said a spoken conversation is going
waypoints = []          # [lat, lon, orbit radius] points on the map, in the order to fly them. The person clicks them, or Tron sets them.
                        # radius 0 is a point to fly to; a radius makes it a point to circle once
options = []            # the places find_place last found, shown on the map for the person to pick from
options_request = None  # the request those places were found for
home_at = None          # where home is, looked up now and then for the map
home_checked = 0


def next_request():
    global requests
    requests += 1
    return requests


def say(who, text, spoken=False):
    """Add a line to the conversation on the page. spoken=True: it was already said aloud, do not say it again."""
    chat.append({"n": len(chat) + 1, "who": who, "text": text, "spoken": spoken})


def run_tool(name, inputs, request):
    """Run one of Tron's tools, and hand back the result with the newest state attached.

    The state rides along on every result so Tron never has to remember what the drone is doing.
    """
    result = do_tool(name, inputs, request)
    return {**result, "state": state()}


def given(inputs):
    """Only the inputs that were really given. The voice agent fills an input it wants to leave out with
    the word "null" (that broke orbit on the first real flight: the centre arrived as "null", not as nothing)."""
    return {k: v for k, v in inputs.items() if v is not None and str(v).strip().lower() not in ("null", "none", "")}


def fly_waypoints(when, request, tier):
    """One step for each waypoint on the map, in order, at the height the drone is at when it gets to that step:
    a goto, or one lap of an orbit if the person made it an orbit point."""
    if chain.manual:
        return drone.blocked("manual control is on: the keyboard is flying")
    if not waypoints:
        return drone.blocked("there are no waypoints on the map. The person adds them by clicking the map, or asks you to set some")
    answers = []
    for lat, lon, radius in waypoints:
        step = ("orbit", {"radius_m": radius, "laps": 1, "lat": lat, "lon": lon}) if radius else ("goto", {"lat": lat, "lon": lon})
        answers.append(llm_queue.add(*step, "plan" if answers else when, request, tier))
    if answers[0]["status"] in ("blocked", "failed"):
        return answers[0]
    return {**answers[0], "reason": f"flying to the {len(waypoints)} waypoints on the map, in order"}


WAYPOINT_FAN_DEG = 120      # set_waypoints spreads its points over this angle, centred on where the drone is facing
WAYPOINT_DISTANCE_M = 40    # and puts them this far from the drone, unless the person gives a distance


def set_waypoints(count, distance_m=None):
    """Tron puts waypoints on the map himself: "set 2 waypoints". The person did not say where, so this code picks
    the spots (Tron never works out coordinates): a fan in front of the drone, left to right, all the same distance
    away. One waypoint goes straight ahead. They replace the waypoints already on the map. Nothing flies yet."""
    count, distance_m = int(count), float(distance_m or WAYPOINT_DISTANCE_M)
    if not 1 <= count <= 8:
        return drone.blocked("you can set 1 to 8 waypoints at a time")
    if not drone.has_position():
        return drone.blocked("the drone has no GPS position yet, so there is nowhere to measure the waypoints from")
    lat, lon, _, heading = drone.position()
    points = []
    for i in range(count):
        off_nose = WAYPOINT_FAN_DEG * (i / (count - 1) - 0.5) if count > 1 else 0     # 2 points: 60 left, 60 right
        bearing = math.radians(heading + off_nose)
        point = drone.shifted(lat, lon, distance_m * math.cos(bearing), distance_m * math.sin(bearing))
        from_home = drone.metres_between(*(home_at or drone.home()), *point)
        if from_home > commands.MAX_FROM_HOME_M:
            return drone.blocked(f"a waypoint {distance_m:.0f} m away would be {from_home:.0f} m from home, "
                                 f"the limit is {commands.MAX_FROM_HOME_M} m")
        points.append([*point, 0])
    waypoints[:] = points
    return {**drone.done(f"{count} waypoints are on the map, {distance_m:.0f} m from the drone. Nothing is flying yet: "
                         f"fly_waypoints flies them"), "waypoints_on_map": count}


def do_tool(name, inputs, request):
    """Flying tools go to the queue; the rest run right here, right now."""
    global options, options_request
    if name == "set_waypoints":
        answer = set_waypoints(**given(inputs))
        drone.trace("command", f"#{request} set_waypoints({', '.join(f'{k}={v}' for k, v in given(inputs).items())})  {answer['status']}  {answer['reason']}")
        return answer
    if name == "fly_waypoints":
        return fly_waypoints(inputs.get("when", "plan"), request, chain.PROMPT)
    if name in chain.FLYING:
        inputs.pop("step", None)                        # only for putting steps in order (the page does that for speech)
        if chain.manual:
            return drone.blocked("manual control is on: the keyboard is flying")
        if "lat" in inputs:
            options = []                                # a place was chosen: take the choices off the map
        when = inputs.pop("when", "plan")
        return llm_queue.add(name, given(inputs), when, request)
    if name == "check_in":
        return llm_queue.add("check_in", {"note": inputs.get("note", "")}, "plan", request)
    if name == "hold":
        return llm_queue.stop(f"#{request} hold")
    if name == "resume_plan":
        return llm_queue.resume(request)
    if name == "clear_plan":
        return llm_queue.clear(request)
    if name in chain.INSTANT:
        result = commands.run(name, note=f"#{request} ", **given(inputs))
        if name == "get_status":
            result["waypoints_on_map"] = len(waypoints)
        if name == "find_place" and "places" in result:
            # Shown on the map for the person to pick from. Several lookups in one request ("the airport and
            # a restaurant") are all kept and numbered on, so the number Tron says is the number on the map.
            options = (options if request == options_request else []) + result["places"]
            options_request = request
            for number, place in enumerate(options, 1):
                place["option"] = number
        return result
    return drone.blocked(f"there is no tool called {name}")


def state():
    """The truth about the drone right now, in plain words. Tron gets it with every message and tool result,
    so he never has to remember or work anything out."""
    plan = llm_queue.state()
    try:
        lat, lon, alt, heading = drone.position()
        mode, armed, step = drone.mode(), drone.armed(), llm_queue.running
        battery = drone.battery()[0]
        if not drone.has_position():
            return (f"The drone has no GPS position yet, so where it is and how far it is from home are unknown. "
                    f"It cannot fly until the GPS has a fix. Motors {'ON' if armed else 'off'}, "
                    f"battery {'level unknown' if battery < 0 else f'{battery}%'}. {plan}.")
        from_home = drone.metres_between(*(home_at or drone.home()), lat, lon)
    except TimeoutError:
        return f"No telemetry from the drone: where it is and its battery are unknown. {plan}."

    if chain.manual:
        control = "the person, flying by keyboard (manual control is on). You are not flying"
    elif armed and mode != "GUIDED" and not step:
        control = f"the pilot or the autopilot, in {mode} mode. You are not flying"
    else:
        control = "you (Tron)"

    if not armed:
        doing = "on the ground, motors off"
    elif step:
        doing = f"flying the step {llm_queue.describe(step)}"
        if step["tier"] == chain.OPERATOR:
            doing += ", which the person started with a button"
    elif chain.manual:
        doing = "in the air, moved by the person's keys"
    elif mode != "GUIDED":
        doing = f"in the air in {mode} mode"
    else:
        doing = "hovering, waiting for a step"

    flight = ""
    if armed and flight_started:                        # the same clock and distance the bottom bar shows
        minutes, seconds = divmod(round(time.time() - flight_started), 60)
        flight = f" In the air for {minutes} min {seconds} s, {flown_m:.0f} m flown this flight."
    return (f"Control: {control}. Drone: {doing}.{flight} Height {alt:.1f} m, {from_home:.0f} m from home "
            f"({commands.MAX_FROM_HOME_M - from_home:.0f} m of room left), facing {heading:.0f} degrees, "
            f"speed {drone.speed():.1f} m/s, battery {f'{battery}%' if battery >= 0 else 'level unknown'}. {plan}.{workflows.state()}")


def prompt(text):
    """Typed words from the person.

    One Tron at a time: while a spoken conversation is going, typed words join that conversation (the page
    with the talk passes them on), so the two Trons never both fly the drone.
    """
    if time.time() - voice_seen < 3:
        chat.append({"n": len(chat) + 1, "who": "you", "text": text, "spoken": True, "to_voice": True})
        agent.heard(f"person: {text}")
        return "(passed to the spoken conversation)"
    say("you", text)
    reply = agent.ask(text, run_tool, state, next_request())
    say("tron", reply)
    return reply


STARTING = {"takeoff": "Taking off now.", "land": "Landing now.", "return_home": "Returning home now.",
            "move": "Moving now.", "turn": "Turning now.", "orbit": "Orbiting now.", "goto": "Flying there now."}
tron_spoke = None            # the number of the last spoken request the voice Tron answered out loud


def say_start(name, request):
    """The voice Tron sometimes starts a step without a word. If he has said nothing 2 seconds on, the code says it."""
    global tron_spoke
    time.sleep(2)
    if tron_spoke == request:
        return
    tron_spoke = request
    line = STARTING.get(name, "Doing that now.")
    drone.trace("reply", f"#{request or 0} (scripted) {line}")
    agent.heard(f"Tron said: {line}")
    chat.append({"n": len(chat) + 1, "who": "tron", "text": line, "spoken": False, "scripted": True})


def news(event, urgent, say=None):
    """Something the person should hear: a plan finished, a step failed, the battery is low.

    say: the exact words, written by code ("Landed.", "Landed safely at home."), or '' for silence. They are
         spoken as they are, in Tron's voice, once nobody is talking. The AI is not asked, so it cannot interrupt.
    Without say, the AI puts the event into a sentence:
      urgent=True cuts into the conversation (a step failed, low battery, the pilot took over).
      urgent=False waits until nobody is speaking (a check-in, a workflow that finished).
    While a spoken conversation is going, the page hands it to the voice Tron. Otherwise the typed Tron gets it.
    """
    if say is not None:                  # the steps finished: say the scripted words, or nothing at all
        drone.trace("done", f"#{voice_request or 0} {say or '(silent)'}  ({event})")
        agent.heard(f"flight software: {event}" + (f"\nTron said: {say}" if say else ""))    # both Trons remember it happened
        if say:
            chat.append({"n": len(chat) + 1, "who": "tron", "text": say, "spoken": False, "scripted": True})
        return
    if time.time() - voice_seen < 3:
        drone.trace("urgent" if urgent else "news", f"#{voice_request or 0} (to voice) {event}")
        agent.heard(f"flight software: {event}")
        chat.append({"n": len(chat) + 1, "who": "bridge", "text": event, "spoken": False, "urgent": urgent})
    else:
        say("tron", agent.tell(event, urgent, run_tool, state, next_request()))


def watch():
    """Once a second, look for trouble the person must hear about. Each thing is said once.

    This is plain code: it decides what is urgent, not the AI.
    """
    battery_told, last_mode, lost, armed = 100, None, False, False
    while True:
        time.sleep(1)
        try:
            battery, mode, now_armed = drone.battery()[0], drone.mode(), drone.armed()
        except TimeoutError:
            if not lost:
                lost = True
                if armed:           # in the air this is urgent. On the ground (a restart, a loose plug) the page shows it: no need to talk
                    news("Telemetry from the drone is lost. Its position and battery are unknown.", urgent=True)
                else:
                    drone.trace("link", "telemetry lost (drone on the ground)")
            continue
        if lost:
            lost = False
            if armed:
                news("Telemetry from the drone is back.", urgent=False)
            else:
                drone.trace("link", "telemetry back")
        armed = now_armed

        for level, word in ((LOW_BATTERY_PCT, "low"), (CRITICAL_BATTERY_PCT, "critically low")):
            if armed and 0 <= battery <= level < battery_told:      # below 0 = the drone does not report a percentage
                news(f"The battery is {word} at {battery}%. Suggest returning home.", urgent=True)
        if battery >= 0:
            battery_told = battery if battery > LOW_BATTERY_PCT else min(battery_told, battery)

        # the mode changed away from GUIDED and it was not one of our own steps (land and return_home change it too)
        took_over = armed and mode != "GUIDED" and mode != last_mode and not llm_queue.running and not chain.manual
        if took_over and last_mode is not None:
            news(f"The drone switched to {mode} mode: the pilot or a failsafe has taken over. Tron is not flying it.", urgent=True)
        last_mode = mode


def set_manual(on):
    global keys_at
    if on:
        llm_queue.stop("manual control ON")
        chain.manual = True
    else:
        chain.manual = False
        keys_at = 0
        drone.trace("operator", "manual control OFF")
        if drone.armed() and drone.mode() == "GUIDED":
            drone.stop()


def keyboard_loop():
    """Ten times a second: while manual control is on, fly the way the keys are pushing."""
    while True:
        time.sleep(0.1)
        try:
            if not chain.manual or llm_queue.running or not drone.armed() or drone.mode() != "GUIDED":
                continue
            fresh = time.time() - keys_at < 0.5         # no key news for half a second means: stop
            push = keys if fresh else {"forward": 0, "right": 0, "up": 0, "turn": 0}
            drone.send_speed(push["forward"] * KEY_SPEED_MS, push["right"] * KEY_SPEED_MS,
                             push["up"] * KEY_CLIMB_MS, push["turn"] * KEY_TURN_DEG_S)
        except Exception as error:
            print("keyboard loop:", error)


trail = []              # GPS points the drone has flown through, for the line on the map
trail_armed = False
flight_started = 0      # when the drone last armed
flight_s = 0            # how long this flight has lasted (it stays on screen after landing)
flown_m = 0             # how far the drone has travelled this flight, along its path
flown_from = None       # the last point the distance was counted from


def status():
    global home_at, home_checked, trail_armed, flight_started, flight_s, flown_m, flown_from
    try:
        if time.time() - home_checked > 30:             # home only changes at take-off: look now and then
            home_checked = time.time()
            home_at = list(drone.home())
        lat, lon, alt, heading = drone.position()
        battery = drone.battery()[0]
        if drone.armed():                               # the trail: where the drone has flown since it last armed
            if not trail_armed:                         # a new flight: start the trail, the clock and the distance again
                trail.clear()
                flight_started, flown_m, flown_from = time.time(), 0, (lat, lon)
            flight_s = round(time.time() - flight_started)
            # distance: count it while the drone is really moving. A hovering drone's GPS wanders a little,
            # and that must not add up, so small steps only count when it has some speed.
            step = drone.metres_between(*flown_from, lat, lon)
            if step > 0.5 or (step > 0.05 and drone.speed() > 0.25):
                flown_m += step
                flown_from = (lat, lon)
            if not trail or drone.metres_between(*trail[-1], lat, lon) > 0.5:      # the line on the map: a point every half metre
                trail.append([lat, lon])
                del trail[:-5000]
        trail_armed = drone.armed()
        now = {"connected": True, "mode": drone.mode(), "armed": drone.armed(),
               "lat": lat, "lon": lon, "altitude_m": round(alt, 1), "heading": round(heading),
               "speed_ms": round(drone.speed(), 1), "flight_s": flight_s, "distance_m": round(flown_m, 1),
               "battery_pct": battery, "has_position": drone.has_position()}
    except TimeoutError:
        now = {"connected": False}
    with llm_queue.lock:
        queue = {"running": llm_queue.describe(llm_queue.running) if llm_queue.running else None,
                 "waiting": [llm_queue.describe(s) for s in list(llm_queue.urgent) + list(llm_queue.plan)],
                 "paused": llm_queue.paused,
                 # the GPS points still to be flown, for the line on the map
                 "route": [[s["inputs"]["lat"], s["inputs"]["lon"]]
                           for s in ([llm_queue.running] if llm_queue.running else []) + list(llm_queue.urgent) + list(llm_queue.plan)
                           if "lat" in s["inputs"]]}
    return {**now, **queue, "home": home_at, "trail": trail, "options": options, "waypoints": waypoints, "control": "manual" if chain.manual else "ai",
            "talking": time.time() - voice_seen < 3, "chat": chat[-30:], "trace": drone.recent_trace[-60:], "state": state()}


def spoken(text):
    """The words as MP3 in Tron's voice, from ElevenLabs. None if there is no key or it fails."""
    key = agent.setting("ELEVENLABS_API_KEY")
    if not key:
        return None
    ask = urllib.request.Request(
        f"https://api.elevenlabs.io/v1/text-to-speech/{VOICE}/stream?output_format=mp3_44100_128",
        data=json.dumps({"text": text[:1500], "model_id": "eleven_flash_v2_5"}).encode(),
        headers={"xi-api-key": key, "Content-Type": "application/json"})
    try:
        return urllib.request.urlopen(ask, timeout=20).read()
    except Exception as error:
        drone.trace("voice", f"ElevenLabs did not answer: {error}")
        return None


def voice_link():
    """A one-time link to talk with the ElevenLabs voice agent. The key stays here, never in the browser."""
    key, agent_id = agent.setting("ELEVENLABS_API_KEY"), agent.setting("ELEVENLABS_AGENT_ID")
    if not key or not agent_id:
        return None
    ask = urllib.request.Request(
        f"https://api.elevenlabs.io/v1/convai/conversation/get-signed-url?agent_id={agent_id}",
        headers={"xi-api-key": key})
    try:
        return json.loads(urllib.request.urlopen(ask, timeout=10).read())["signed_url"]
    except Exception as error:
        drone.trace("voice", f"ElevenLabs did not give a link: {error}")
        return None


class Handler(BaseHTTPRequestHandler):
    def reply(self, data, kind="application/json", code=200):
        body = data if isinstance(data, bytes) else json.dumps(data).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Access-Control-Allow-Origin", "*")        # lets the TRON Fly app call us
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.reply({})

    def do_GET(self):
        global voice_seen
        if self.path.startswith("/status"):
            if "talking" in self.path:              # the page adds ?talking while a spoken conversation is going
                voice_seen = time.time()
            self.reply(status())
        elif self.path == "/voice":
            link = voice_link()
            self.reply({"signedUrl": link}) if link else self.reply({"error": "no voice agent"}, code=503)
        elif self.path == "/trace":                 # every trace line since the bridge started, for the dev page
            self.reply({"trace": drone.recent_trace})
        elif self.path == "/preflight":             # the checks to pass before a real flight (see preflight.py)
            self.reply(preflight.checks())
        elif self.path == "/workflows":             # the saved workflows, the kinds of step, and the run going on now
            self.reply({"workflows": workflows.saved(), "kinds": workflows.KINDS, "run": workflows.run})
        elif self.path == "/builder":               # the Workflow tab: build a workflow and watch it run
            self.reply((HERE / "builder.html").read_bytes(), "text/html")
        elif self.path == "/dev":                   # the Activity tab: each request drawn as boxes
            self.reply((HERE / "dev.html").read_bytes(), "text/html")
        elif self.path.startswith("/ui/"):          # the page's own files: styles, pictures, scripts
            file = (HERE / "ui" / self.path[4:].split("?")[0]).resolve()
            if (HERE / "ui").resolve() in file.parents and file.is_file():
                self.reply(file.read_bytes(), mimetypes.guess_type(file.name)[0] or "application/octet-stream")
            else:
                self.reply({"error": "no such file"}, code=404)
        else:
            self.reply((HERE / "bridge.html").read_bytes(), "text/html")

    def do_POST(self):
        global keys, keys_at, voice_request, tron_spoke
        sent = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
        if self.path == "/prompt":
            self.reply({"reply": prompt(sent["text"])})
        elif self.path == "/tool":
            result = run_tool(sent["name"], dict(sent.get("inputs", {})), voice_request or next_request())
            if result["status"] == "started":
                threading.Thread(target=say_start, args=(sent["name"], voice_request), daemon=True).start()
            agent.heard(f"Tron called {sent['name']}({sent.get('inputs', {})}): {result['status']} {result.get('reason', '')}")
            self.reply(result)
        elif self.path == "/command":
            if sent["name"] not in chain.FLYING:
                self.reply(drone.blocked(f"{sent['name']} is not a flying command"))
            else:
                self.reply(llm_queue.add(sent["name"], sent.get("inputs", {}), "now", next_request(), chain.OPERATOR))
        elif self.path == "/workflows/save":
            try:
                self.reply({"status": "done", "workflow": workflows.save(sent)})
            except ValueError as error:
                self.reply(drone.blocked(str(error)))
        elif self.path == "/workflows/delete":
            workflows.delete(sent["name"])
            self.reply({"status": "done"})
        elif self.path == "/workflows/run":
            self.reply(workflows.start(sent, next_request()))
        elif self.path == "/workflows/stop":
            self.reply(workflows.stop())
        elif self.path == "/waypoints":                 # the page sends the whole list each time it changes
            waypoints[:] = [[float(p[0]), float(p[1]), min(max(float(p[2]), 2), commands.MAX_ORBIT_M) if len(p) > 2 and p[2] else 0]
                            for p in sent["points"]][:20]
            self.reply({"status": "done"})
        elif self.path == "/waypoints/fly":
            self.reply(fly_waypoints("now", next_request(), chain.OPERATOR))
        elif self.path == "/stop":
            self.reply(llm_queue.stop("STOP pressed"))
        elif self.path == "/resume":
            self.reply(llm_queue.resume(next_request()))
        elif self.path == "/manual":
            set_manual(bool(sent["on"]))
            self.reply({"control": "manual" if chain.manual else "ai"})
        elif self.path == "/keys":
            keys = {k: max(-1, min(1, float(sent.get(k, 0)))) for k in keys}
            keys_at = time.time()
            self.reply({"ok": True})
        elif self.path == "/heard":
            if sent["who"] == "you":            # a new spoken request: its tool calls share one number
                voice_request = next_request()
            if sent["who"] != "you":
                tron_spoke = voice_request
            drone.trace("user" if sent["who"] == "you" else "reply", f"#{voice_request or 0} (voice) {sent['text']}")
            say(sent["who"], sent["text"], spoken=True)
            agent.heard(f"{'person' if sent['who'] == 'you' else 'Tron'}: {sent['text']}")
            self.reply({"ok": True})
        elif self.path == "/voicelog":         # the page reports what happened to the spoken conversation
            drone.trace("voice", sent["text"])
            self.reply({"ok": True})
        elif self.path == "/say":
            audio = spoken(sent["text"])
            self.reply(audio, "audio/mpeg") if audio else self.reply({"error": "no voice"}, code=503)
        else:
            self.reply({"error": "unknown address"}, code=404)

    def log_message(self, *args):       # keep the terminal for the trace, not web requests
        pass


if __name__ == "__main__":
    print("connecting to the drone ...")
    drone.connect()
    # Only a simulator has a setting called SIM_SPEEDUP. The wide --sim limits must never reach a real drone.
    is_simulator = drone.get_setting("SIM_SPEEDUP") is not None
    if commands.SIMULATOR and not is_simulator:
        raise SystemExit("This is a real drone, not the simulator. Start again without --sim.")
    print(f"{'simulator' if is_simulator else 'REAL DRONE'}: one move up to {commands.MAX_MOVE_M} m, "
          f"up to {commands.MAX_FROM_HOME_M} m from home, up to {commands.MAX_ALT_M} m high")
    # On return home the drone turns to face home, so it flies back nose-first (ArduPilot's WP_YAW_BEHAVIOR 1).
    # It makes that turn itself, at its own top turn speed (ATC_RATE_WPY_MAX). 0 here means it never turns by itself.
    if not drone.set_setting("WP_YAW_BEHAVIOR", 1):
        print("could not set WP_YAW_BEHAVIOR: the drone may fly home without turning to face home")
    llm_queue.news = workflows.news = news
    threading.Thread(target=watch, daemon=True).start()
    threading.Thread(target=llm_queue.work, daemon=True).start()
    threading.Thread(target=keyboard_loop, daemon=True).start()
    print(f"bridge ready: open http://localhost:{PORT}")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
