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
| One move | **15 m** | 2000 m |
| Distance from home | **90 m** | 2000 m |
| Speed | 0.5 to 5 m/s | same |
| Orbit radius | 2 to 20 m | same |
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
| **urgent** | a step failed or was refused, low battery, the pilot or a failsafe took over, telemetry lost | Cuts in: "Sorry to interrupt, the battery is low ..." |
| **normal** | the plan finished, a workflow finished, a check-in was reached | Waits until nobody is speaking: "By the way, we are now at 30 metres." |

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
