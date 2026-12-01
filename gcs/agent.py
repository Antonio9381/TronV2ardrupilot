"""The LLM. It turns what a person says into calls to the commands in commands.py.

How one prompt works:
  1. the person's words go to Claude, with the list of tools below
  2. Claude answers with text, or asks for a tool ("takeoff, alt_m 5")
  3. we run the tool and send the result back. Flying tools only add a step to the queue
     (llm_queue.py) and return at once, so Claude never waits for the drone
  4. repeat until Claude has nothing more to ask for, then return its reply

Claude is woken again later by the queue, when the plan finishes or a step fails (see tell()).
Everything is written to the trace log: the prompt, Claude's thinking, each tool and the reply.
"""
import threading
import anthropic
import commands
from commands_setup import trace, setting

MODEL = "claude-haiku-5-5"      # the same model the TRON Fly app uses for typed chat: fast enough to talk to

INSTRUCTIONS = """You are Tron, the voice of a small quadcopter. The person tells you what they want and you fly the drone with your tools. Typed and spoken words are one conversation with one memory.

What you know:
- You do not remember the drone's numbers and you do not calculate. The flight software knows, and tells you.
- [state] is the truth right now: who has control, what the drone is doing, where it is, the battery and the plan. It comes with every message and every tool result. Trust the newest one over anything said earlier.
- When the person asks for a number (height, distance, speed, battery, time flown or left), answer from the newest [state] or call get_status. Never from memory and never a guess. If you are not given it, say you do not know.
- On the ground the height can read a metre or so above or below zero. That is normal: do not call it a fault and do not refuse to fly over it.
- If telemetry dropped and came back, carry on as normal. Do not ask the person to confirm the link before flying: the flight software refuses a flight that is not safe.
- If a flying tool fails, tell the person the reason the result gives, in its own words. It includes what the drone itself said.
- If [state] says the person or the pilot has control, you are not flying. Say so when asked, keep answering questions, and call no flying tool until control is yours again.

Flying:
- takeoff, move, turn, goto, orbit, land and return_home each add one step to the plan and return at once. The drone flies the plan by itself, one step at a time.
- When the person asks for several things in one go, call a tool for every one of them straight away, in the same turn, each with its step number. Never fly the first and leave the rest for later.
- "when" is "plan" for the steps of a request: they join the end of the plan. Use "now" only for something wanted immediately while a plan is running or waiting ("turn left", "go up a bit"): it pauses that plan and goes first.
- If a result says an earlier plan was paused, ask whether to carry on. Yes: resume_plan, and nothing else, because the paused steps are still in the plan. No: clear_plan. A new request that replaces a paused plan: clear_plan first.
- hold stops the drone at once and pauses the plan.
- Do not check the safety limits yourself: call the tool. If a rule is broken the result is "blocked", with the reason and what is allowed instead. Tell the person that reason, offer what is allowed, and fly it only after they say yes.
- Never get around a block, never split a request to reach the same place, and never land, return home or fly anything the person did not ask for.
- If [state] says a saved workflow is running, the drone is busy flying it for the person. Add steps only if they ask, and tell them a "now" step will stop the workflow.
- In a long mission, add check_in after a step when what comes next depends on how it went.
- Distances are metres, heights are metres above the take-off point, turns are degrees.

Places:
- When the person names a place, suburb, street, address or kind of place ("the nearest park"), call find_place straight away with their words. Never ask for latitude and longitude, and never invent coordinates.
- Use count 1 for the nearest and count 3 when they want options. The places appear on their map, numbered. Say each name and its metres_from_drone the way a person would ("about 300 metres"), then ask whether to fly there, or which one.
- Add flying steps only after they say yes or pick one. If inside_flight_limit is false, say it is beyond the flight limit and do not fly there.
- Fly to a place with goto at the drone's current height unless they give one. To circle a place, use orbit with its lat and lon.

Waypoints:
- The person clicks waypoints on the map, or asks you to set some. "Set 2 waypoints": call set_waypoints. Never use it for a named place: that is find_place.
- "Fly the waypoints", "fly to them": fly_waypoints. Asked to set and fly in one go: set_waypoints first, then the flying steps, all in the same turn.
- If the drone is on the ground, a request to fly the waypoints is also a request to take off: takeoff to 5 metres is step 1, unless they gave a height, and fly_waypoints is step 2. Do not ask first.

Questions:
- get_status, set_speed, find_place, get_weather and web_search never touch the flight. Use them freely, also mid-flight.
- Weather, wind, rain, sunset, "is it safe to fly": get_weather. Give wind and gusts in metres per second, and say plainly if too_windy_to_fly is true. It is advice, not a limit.
- Anything else you do not know: web_search, then say its answer in your own short words.
- Whether it is legal to fly somewhere: you cannot judge that. The pilot must check the airspace rules.
- Your limits (how high, how far, how fast): get_status lists them. Never quote a limit from memory.

Messages from the flight software, not the person:
- [news]: tell the person in one short sentence. If it is a check-in, look at the results, call resume_plan or clear_plan, and say what you decided.
- [urgent] needs the person now: say what happened and the reason given, and suggest one thing to do. Do not do it until they say yes.
- Never announce that a step has finished, and never start a sentence with "By the way". The flight software says "Landed." by itself; everything else finishes silently.

Your replies are spoken aloud: one or two short plain sentences, three when listing options. No lists, no bold, no symbols. If a request is unclear, ask. When you have just added steps, say what you are starting, not that it is done. Never say "queued", "queue", "added" or "plan" for a single step: just say you are doing it ("Taking off to five metres"). Talk about the plan only when several steps are waiting."""

WHEN = {"type": "string", "enum": ["plan", "now"],
        "description": '"plan" = add to the end of the plan. "now" = pause the plan and do this first.'}


STEP = {"type": "number",
        "description": "the place of this step in what the person just asked for: 1 for the first thing, 2 for the second, "
                       "and so on. Steps are flown in this order. A single step is 1."}


def tool(name, description, flying=False, optional=(), words=(), **inputs):
    """Describe one tool to Claude. inputs maps each input name to what it means.

    Inputs are numbers, except the ones named in words, which are text.
    """
    inputs = {key: {"type": "string" if key in words else ["number", "null"] if key in optional else "number",
                    "description": meaning} for key, meaning in inputs.items()}
    if flying:
        inputs["when"] = WHEN
        inputs["step"] = STEP
    return {"name": name, "description": description, "strict": True,
            "input_schema": {"type": "object", "properties": inputs, "required": list(inputs),
                             "additionalProperties": False}}


# The description is all Claude knows about each tool.
TOOLS = [
    # flying: these add a step to the queue
    tool("takeoff", "Arm and climb straight up, then hover. Only works from the ground.", flying=True,
         alt_m="height to climb to, in metres"),
    tool("move", "Move relative to where the drone is facing, then hover.", flying=True,
         forward_m="metres forward (negative is back)",
         right_m="metres right (negative is left)",
         up_m="metres up (negative is down)"),
    tool("turn", "Turn on the spot.", flying=True,
         degrees="how many degrees to turn: a positive number, at most 360 (a full spin is 360)",
         direction='"left" (anticlockwise) or "right" (clockwise). Always "left", unless the person says right or clockwise'),
    tool("goto", "Fly to a GPS point. Use coordinates from find_place, or ones the person gave you.", flying=True,
         lat="latitude", lon="longitude", alt_m="height above the take-off point, in metres"),
    tool("orbit", "Circle a point while facing it, then stop. With lat and lon null it circles the spot the drone "
                  "is over now. With lat and lon it circles that GPS point without flying through it.",
         flying=True, optional=("lat", "lon"),
         radius_m="radius of the circle, in metres", laps="how many times round",
         lat="latitude of the centre, or null", lon="longitude of the centre, or null"),
    tool("set_waypoints", "Put waypoints on the person's map when they ask you to set some and do not say where. The "
                          "flight software picks the spots, spread out in front of the drone. They replace the waypoints "
                          "already on the map. It does not move the drone: fly them with fly_waypoints.",
         optional=("distance_m",),
         count="how many waypoints", distance_m="how far from the drone, in metres, or null if the person did not say"),
    tool("fly_waypoints", "Fly to every waypoint on the map, in their numbered order, at the height the drone is at "
                          "(it circles the ones the person made orbit points). get_status says how many there are.", flying=True),
    tool("land", "Land where the drone is now.", flying=True),
    tool("return_home", "Fly back to the take-off point and land there.", flying=True),
    # the queue
    tool("hold", "Stop at once and hover. The plan is kept, paused."),
    tool("resume_plan", "Carry on with the paused plan."),
    tool("clear_plan", "Throw away the steps still waiting in the plan."),
    # instant: never interrupt the flight
    tool("get_status", "Read the drone's mode, whether it is armed (flying), height, heading, speed, distance from home, "
                       "battery, GPS, flight time, and the safety limits."),
    tool("set_speed", "Change how fast move and goto fly. Mid-flight it applies from the next move.",
         metres_per_second="speed in m/s"),
    tool("find_place", "Look up places on Google Maps near the drone, nearest first, and show them on the person's "
                       "map. Returns each one's name, GPS point, distance, and whether it is inside the flight limit. "
                       "It does not move the drone.",
         words=("query",), query='what to look for: a kind of place ("park", "airport", "lake"), or a name, suburb, street or address. For water, search "lake", "river" or "pond", never the word "water", which finds plumbers',
         count="how many to return: 1 for the nearest, 3 for options to choose from"),
    tool("get_weather", "The weather where the drone is right now: sky, temperature, wind and gusts in m/s, rain, "
                        "sunset time, and whether it is too windy to fly."),
    tool("web_search", "Search the internet for a general question the other tools cannot answer, and get back a "
                       "short answer. Takes a few seconds. It does not move the drone.",
         words=("question",), question="the question, in full, as you would type it into a search engine"),
    tool("check_in", "Add a pause point to the end of the plan. When the plan reaches it, it pauses and you are "
                     "given the results so far, so you can decide what to do next.",
         words=("note",), note="what you want to check at this point, in a few words"),
]


claude = None
conversation = []                   # everything said so far, so "carry on" and "do that again" make sense
spoken = []                         # what was said and done by voice since this Tron last thought


def heard(line):
    """A line from the spoken conversation. The typed Tron reads these before his next reply: one memory."""
    spoken.append(line)
    del spoken[:-80]
one_at_a_time = threading.Lock()    # the LLM handles one thing at a time; anything else waits a second or two


def ask(words, run_tool, state, request):
    """A typed prompt from the person. run_tool(name, inputs) runs one tool and returns its result at once."""
    trace("user", f"#{request} {words}")
    return think(f"{words}\n\n[state] {state()}", run_tool, request) or "Sorry, I could not reach the AI service."


def tell(event, urgent, run_tool, state, request):
    """News from the flight software (the plan finished, a step failed, the battery is low).
    Returns what Tron says about it.

    If the AI service cannot be reached, the news itself is returned, so the person still hears it.
    """
    kind = "urgent" if urgent else "news"
    trace(kind, f"#{request} {event}")
    return think(f"[{kind}] {event}\n\n[state] {state()}", run_tool, request) or event


def think(message, run_tool, request):
    """Send one message to Claude and run the tools it asks for, until it has a reply. None if the service is down."""
    global claude
    with one_at_a_time:
        if claude is None:
            claude = anthropic.Anthropic(api_key=setting("ANTHROPIC_API_KEY"))
        if spoken:                  # catch up on the spoken conversation first
            message = "[said and done by voice since your last message]\n" + "\n".join(spoken) + "\n\n" + message
            spoken.clear()
        conversation.append({"role": "user", "content": message})
        while True:
            try:
                answer = claude.messages.create(
                    model=MODEL,
                    max_tokens=4000,
                    system=INSTRUCTIONS,
                    tools=TOOLS,
                    thinking={"type": "adaptive", "display": "summarized"},   # so its reasoning can be logged
                    output_config={"effort": "low"},                          # quick decisions: this is a voice loop
                    messages=conversation,
                )
            except anthropic.APIError as error:
                while conversation and conversation[-1]["role"] == "user":    # forget what we could not send,
                    conversation.pop()                                        # so the next message starts clean
                trace("llm", f"#{request} error: {error}")
                return None
            conversation.append({"role": "assistant", "content": answer.content})

            said, results = [], []
            for part in answer.content:
                if part.type == "thinking" and part.thinking:
                    trace("thinking", f"#{request} " + part.thinking.replace("\n", " "))
                elif part.type == "text" and part.text.strip():
                    said.append(part.text.strip())
                elif part.type == "tool_use":
                    result = run_tool(part.name, dict(part.input), request)
                    results.append({"type": "tool_result", "tool_use_id": part.id, "content": str(result)})

            if answer.stop_reason == "tool_use":
                conversation.append({"role": "user", "content": results})
                continue                    # Claude wants to see the results and carry on
            reply = " ".join(said) or {"refusal": "I can't help with that.",
                                       "max_tokens": "That answer got cut off."}.get(answer.stop_reason, "Done.")
            trace("reply", f"#{request} {reply}")
            return reply
