# Tron intelligence layer

You talk or type. Tron (an AI) turns your words into flying steps. Plain code flies them, one at a time, and writes down everything that happens.

```
you (voice or typing)
      │
      ▼
 the page  ──HTTP──►  the bridge  ──MAVLink──►  MAVProxy  ──►  the drone (simulator or real)
 bridge.html          bridge.py                                 ArduCopter
```

The bridge is the only program connected to the drone. Everything else talks to the bridge.

## Start it

```bash
# 1. the simulator (its own terminal)
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduCopter -A --serial5=sim:rplidara2 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14553

# 2. the bridge (another terminal). --sim switches on the wide simulator limits
source ~/venv-ardupilot/bin/activate
cd ~/TronV2ardrupilot/gcs
python3 bridge.py --sim
```

### On the real drone

```bash
# 1. the radio link (its own terminal). Plug in the SiK radio, then find its name with: ls /dev/tty.usb*
source ~/venv-ardupilot/bin/activate
mavproxy.py --master=/dev/tty.usbserial-XXXX --baud 57600 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14553

# 2. the bridge (another terminal). No --sim: the real limits apply. It refuses --sim on a real drone.
source ~/venv-ardupilot/bin/activate
cd ~/TronV2ardrupilot/gcs
python3 bridge.py

# 3. the checks before flying (a third terminal)
python3 preflight.py
```

`preflight.py` prints ok, WARN or FAIL for the link, GPS, battery, limits, and the drone's own safety nets (lost RC, lost laptop, low battery, fence). It only reads. Do not fly on a FAIL.

### Setting up on a new computer (real drone)

You do not need the ArduPilot source code or the simulator for a real flight: the drone already has its firmware. Simulation is not a setting. It is only the `--sim` flag on the bridge, so leave it off.

Once per computer:

```bash
# 1. the code
git clone https://github.com/Antonio9381/TronV2ardrupilot.git
cd TronV2ardrupilot && git checkout bas-code

# 2. Python and its three packages
python3 -m venv ~/venv-ardupilot && source ~/venv-ardupilot/bin/activate
pip install pymavlink MAVProxy anthropic

# 3. your keys: make the file gcs/.env with these lines (git ignores it, never commit it)
#      ANTHROPIC_API_KEY=...        the typed Tron
#      ELEVENLABS_API_KEY=...       the spoken Tron
#      GOOGLE_PLACES_KEY=...        optional: only for "fly to the nearest park"

# 4. create the Tron voice agent in your ElevenLabs account (it saves its id into gcs/.env)
cd gcs && python3 voice_agent_setup.py
```

Once per drone (a new flight controller, or after its settings were reset). With MAVProxy running:

```bash
python3 setup_drone.py
```

It sets `AVOID_ENABLE = 0`, `OA_TYPE = 0` and `WP_YAW_BEHAVIOR = 1` (the drone turns to face home when it returns) and `ATC_RATE_WPY_MAX = 100` (how fast it may turn), shows them to you first, and reads them back. Restart the drone afterwards. These settings are saved on the drone, not on the laptop, so a drone that has been set up needs nothing from a new computer. Its safety nets (lost RC, lost laptop, low battery, fence) are yours to set in QGroundControl.

### Before every flight

1. Plug in the SiK radio. Switch on the RC controller, then the drone. Put the drone in the open, 10 m clear all round.
2. Start MAVProxy, then the bridge **without** `--sim` (the three commands above). The bridge prints `REAL DRONE` and its limits.
3. If you want QGroundControl, open it now, after MAVProxy. Mute its voice in Application Settings, or it talks over Tron.
4. Run `python3 preflight.py`. Fix every FAIL and read every WARN. Wait for 8 or more satellites.
5. Know the RC switches (see below) and keep the RC in your hands, mode switch ready for LOITER.

### Flying

1. Open http://localhost:5336, click the microphone once, wait for "Hold Space to talk".
2. Hold Space and speak, or type. Start small: "take off to 3 metres", "fly forward 2 metres", "turn right 90 degrees", "land". Try a 90 degree turn before a full spin. Holding Space while Tron is talking cuts him off; the drone carries on.
3. To stop at any moment: the red Stop button or say "stop" (the drone hovers), or take over on the RC by switching to LOITER.
4. "Return home" climbs to `RTL_ALT_M`, flies back and lands. Tron says "Landed safely at home." when the motors are off.
5. Afterwards, everything that happened is in `logs/trace.log`.

### What the first real flights taught us (21 November 2026)

- **Both of ArduPilot's obstacle features must be off**, or the drone will not fly where Tron sends it. `AVOID_ENABLE = 0` (otherwise it will not arm with anything within 60 cm of the lidar) and `OA_TYPE = 0` (otherwise its path planner re-routes every move: it flew 7 m the wrong way on a 1 m move). `OA_TYPE` only changes after a restart. Preflight fails if either is on.
- **Start MAVProxy before QGroundControl.** Only one program can hold the USB radio. If QGroundControl's save does not stick, read the setting back: its saves can get lost on a busy radio.
- **The radio loses messages.** So arm, take-off and Stop are sent more than once, and a failed step tells Tron what the drone itself said ("PreArm: ...").
- **Do not restart the drone unless you must.** Each restart takes about 40 s to find GPS again, drops telemetry, and resets the drone's battery percentage to 99%.
- **The battery percentage is corrected by the voltage** (`battery()` in `commands_setup.py`). The drone assumes the battery was full when it was switched on. Not yet checked on the real drone.
- **Know the RC switches before take-off.** Channel 5 is the mode switch (low STABILIZE, middle LOITER, high RTL): take over in LOITER, never STABILIZE with the throttle down. Channel 7 is arm/disarm and channel 8 is the motor stop: either one drops the drone out of the sky.
- **Return home climbs to 15 m first** (`RTL_ALT_M`).
- **Read the drone's own flight log when a movement looks wrong.** The trace log only says a step finished. The drone's log (the `.BIN` file on its SD card, or `~/ardupilot/logs` for the simulator) has the turn rate many times a second: that is what showed the fast swings on return home.

Then open http://localhost:5336. The page has four tabs:

- **Fly**: the map, the plan, the prompt box, the Talk button and the flight buttons.
- **Chat**: the whole conversation beside the raw trace log.
- **Workflow**: build your own workflow from steps, press Run, and watch each node light up as the drone does it.
- **Activity**: every request drawn as a row of nodes, with timings. Click a node for its details.

## The files, in the order to read them

| File | What it is |
|---|---|
| `commands.py` | Everything Tron can do, on one page. Also holds the safety limits. |
| `commands_setup.py` | The plumbing under the commands: the radio link, reading telemetry, the trace log. |
| `chain_of_command.py` | Who may interrupt whom. 32 lines. |
| `llm_queue.py` | The plan, and the worker that flies it one step at a time. |
| `agent.py` | The AI: its instructions and the description of each tool. |
| `preflight.py` | The checks to run before a real flight. |
| `setup_drone.py` | Sets up a new flight controller for Tron: the two settings it needs. Run once per drone. |
| `workflows.py` | Saved workflows and the runner that does them step by step. No AI in it. |
| `bridge.py` | The front door. Takes requests from the page and hands them to the files above. |
| `bridge.html` | The page. |
| `builder.html` | The Workflow tab. |
| `dev.html` | The Activity tab. |
| `ui/` | Styles and pictures the pages share. |
| `workflows/` | One small JSON file for each saved workflow. |
| `places.py` | The Google Maps lookup that `find_place` uses. |
| `voice_agent_setup.py` | Creates or updates the ElevenLabs voice agent. Run it after changing `agent.py`. |

## The key ideas

### 1. Two kinds of tool

This is the most important rule in the project. It is set in `chain_of_command.py`.

- **Flying** (`takeoff`, `move`, `turn`, `goto`, `orbit`, `land`, `return_home`): these go on the queue, run one at a time, and are the only things that can interrupt each other.
- **Instant** (`get_status`, `set_speed`, `find_place`, `get_weather`, `web_search`): these run straight away, at any time, and never touch the flight.

So asking "what's the weather?" halfway through a long move does not slow or stop the drone.

### 2. The AI plans, plain code flies

Tron never flies the drone himself and never waits for it. A flying tool only adds a step to the queue and returns at once. The worker in `llm_queue.py` (no AI in it) takes the next step, flies it, watches telemetry until it is done, and writes the result to the trace.

The worker never asks Tron anything. It only sends him news (see "News" below). If the internet drops mid-flight, the plan still finishes.

The rule behind the whole design: **Tron never remembers and never calculates. The code knows, and tells him.**

### 3. The queue

There are two lines, both first in, first out:

- **urgent**: steps someone asked for "now" ("turn left"). Always served first.
- **plan**: the steps of a request. Served when urgent is empty and the plan is not paused.

Only one step is ever in the air. When a "now" step cuts in, the running step is cancelled, the drone hovers, and the plan is paused. Tron then asks whether to carry on. "Yes" resumes the plan, "no" clears it.

**Several steps in one sentence.** "Take off, fly forward 5, do a 360, return home" makes Tron call four tools in the same instant, and they can reach the page in any order. So every flying tool carries a `step` number (1 for the first thing asked for, 2 for the second). The page waits a third of a second, sorts the calls by that number, and hands them to the bridge in order (`sendBatch` in `bridge.html`).

**Turns.** `turn` is one ArduPilot command (CONDITION_YAW, relative): this many degrees, left or right, at `TURN_RATE_DEG_S` (100 degrees a second, so a full spin takes 4 s). Left (anticlockwise) is the default. There is no "short way round": a 360 is one full revolution. The drone caps its own turn speed with `ATC_RATE_WPY_MAX`: at the usual 60 a spin takes 6 s.

**Return home.** The drone turns to face home, flies back nose-first, and turns back to its take-off heading before landing (`WP_YAW_BEHAVIOR = 1`, set by the bridge when it starts). Those turns are the drone's own, at `ATC_RATE_WPY_MAX`.

A step that was cut off goes back to the front of the plan, so "carry on" finishes it. `goto`, `orbit`, `land` and `return_home` are simply run again, because they aim at a fixed place. A `move` is finished as a `goto` to the point it was heading for, so "5 m forward" is never flown twice. A `turn` is just dropped.

### 4. The chain of command

Lower number wins. Anyone can interrupt their own level or below, never above.

| Level | Who | Example |
|---|---|---|
| 1 | Pilot | The RC switch, and ArduPilot's own failsafes |
| 2 | Operator | Stop, Esc, Manual control, the Land and Return home buttons |
| 3 | Prompt | A flying step you ask Tron to do now |
| 4 | Plan | Steps already waiting in the queue |

Stop and Esc go straight to the bridge. They do not go through the AI, so they work even if the AI is busy or offline.

### 5. Can I interrupt Tron while he is thinking or searching?

The drone, yes, always: press Stop or Esc.

Tron himself handles one thing at a time. If you say "turn right" while he is in the middle of a web search (about 3 seconds), nothing is lost. He finishes the search, then acts on "turn right". The delay is the rest of that search, not more.

### 6. Safety limits

They live at the top of `commands.py` and every flying command checks them before it sends anything:

| Limit | Real drone (the default) | With `--sim` |
|---|---|---|
| Height | 1.5 to 30 m | same |
| One move | **100 m** | 2000 m |
| Distance from home | **200 m** | 2000 m |
| Speed | 0.5 to 5 m/s | same |
| Orbit radius | 2 to 40 m | same |
| Battery to take off | 15% | same |

The real values are the default. The wide ones only apply when the bridge is started with `--sim`, and the bridge refuses `--sim` if it is connected to a real drone.

Tron does not check the limits himself. He calls the tool, and the code answers at once: `blocked`, with the reason and what is allowed instead ("the drone may go up to 30 m"). He passes that on and offers the allowed thing.

Every command returns one of three results: `done`, `blocked` (a safety rule said no) or `failed` (it was tried and did not work).

### 7. Two Trons, one set of tools, one memory

- **Typed**: `agent.py` calls Claude Haiku directly.
- **Voice**: an ElevenLabs agent listens and speaks, with the same model, instructions and tools. When it wants a tool, the page runs it through the bridge, so voice and typing fly the same queue.

They share one memory. Everything said and done by voice is handed to the typed Tron before his next reply. When a talk starts, the voice Tron is handed the conversation so far.

Both are given the **state line** with every message and every tool result. The voice Tron also gets it each time the plan moves on, and every 10 seconds in flight. It is written by `state()` in `bridge.py` and looks like this:

```
Control: you (Tron). Drone: flying the step move(forward_m=150). Height 30.0 m, 41 m from home
(1959 m of room left), facing 84 degrees, speed 4.9 m/s, battery 98%. flying now: move(...).
Waiting: nothing. Plan paused: no.
```

When you switch on Manual control it says "Control: the person, flying by keyboard. You are not flying", so Tron knows.

After changing the tools or instructions in `agent.py`, run `python3 voice_agent_setup.py` so the voice agent gets them too.

### 8. News: how the flight software talks to Tron

There is one flight queue. The conversation is not in it. News goes up to Tron at two speeds, and plain code decides which:

| Speed | When | What Tron says |
|---|---|---|
| **urgent** | a step failed or was refused, low battery, the pilot or a failsafe took over, telemetry lost in the air | Cuts in at once. Tron words it and suggests one thing to do. |
| **normal** | a workflow finished, a check-in was reached | Waits until nobody is speaking. Tron words it in one sentence. |
| **scripted** | a landing or a return home finished | Code writes the words (`done_line` in `llm_queue.py`): "Landed." or "Landed safely at home." They are played in Tron's voice once nobody is speaking. The AI is not asked. |
| **silent** | a take-off, move, turn or orbit finished | Nothing is said. The person can see it. Tron is told quietly so he knows. |

The queue sends its news from `tell()` in `llm_queue.py`. The battery, mode and telemetry checks are `watch()` in `bridge.py`.

### 9. Workflows

A workflow is a saved row of steps: fly steps (the same seven flying commands), Wait, Check weather, Record data and Write report. It can repeat up to 20 times.

The runner in `workflows.py` puts each flying step on the same queue Tron uses, so the same limits and the same chain of command apply. Stop, Esc, Manual control or a "now" step from Tron stops a workflow. Reports are saved in `logs/reports/`.

Take photo and Record video are not there yet: the drone has no camera.

### 10. Everything is written down

Every prompt, thought, tool call, flying step and reply is one line in `logs/trace.log`, tagged with the request number:

```
08:45:01  user      #8 (voice) take off
08:45:02  queued    #8 1. takeoff(alt_m=10)
08:45:02  reply     #8 (voice) Taking off to ten metres.
08:45:12  command   #8 step 1/1  takeoff(alt_m=10)  done      at 10.0 m  [10.6 s]
```

The Workflow tab draws the same lines as nodes. To watch the log live in a terminal:

```bash
tail -f ~/TronV2ardrupilot/logs/trace.log
```

## Adding a new tool

1. Write the function in `commands.py` and add it to `COMMANDS` at the bottom.
2. Add its name to `FLYING` or `INSTANT` in `chain_of_command.py`.
3. Describe it for the AI in `TOOLS` in `agent.py`.
4. Add its name to the `TOOLS` list near the bottom of `bridge.html` (for voice).
5. Restart the bridge and run `python3 voice_agent_setup.py`.

## Keys

Keys live in `gcs/.env`, which git ignores: `ANTHROPIC_API_KEY`, `ELEVENLABS_API_KEY`, `ELEVENLABS_AGENT_ID`, `GOOGLE_PLACES_KEY`. Weather needs no key.

## Not built yet

- Obstacle avoidance with the lidar. Left out for now on purpose: fly in the open.
- The link from Cloudspace / TRON Fly to this page.
- A camera, so workflows can take photos.
- Starting a workflow on a timer, or by asking Tron.
