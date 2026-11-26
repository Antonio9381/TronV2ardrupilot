"""Create (or update) the ElevenLabs voice agent for this drone.

ElevenLabs does the talking: it hears you, knows when you have finished, lets you talk over it, and speaks.
Its brain is Claude, with the same tools and instructions as the typed chat (agent.py).
When it wants a tool, the page runs it through the bridge (POST /tool), so voice and typing fly the same queue.

Run it once, and again whenever the tools or instructions in agent.py change:

    python3 voice_agent_setup.py

It only ever touches the agent and tools it made itself (their ids are kept in .voice_agent.json).
It never changes another agent in the account, such as the TRON Fly app's DJI agent.
"""
import json, re, urllib.request, urllib.error
from pathlib import Path
import agent

API = "https://api.elevenlabs.io/v1/convai"
LLM = "claude-haiku-5-5"            # Claude, as ElevenLabs offers it (the same model as the typed Tron)
VOICE = "PA1XYeK584cPbgobwKAc"      # "Daryl", Tron's voice
MINE = Path(__file__).parent / ".voice_agent.json"      # the ids of what this script created
ENV = Path(__file__).parent / ".env"

# Extra instructions for speaking instead of typing.
VOICE_NOTES = """

This is a spoken conversation:
- [state] and [memory] notes arrive by themselves while you talk. They are not the person speaking: never reply to them.
- Before a tool that flies, first say what you are about to do in a few words ("Flying home now"), then call the tool.
- The microphone also hears the ground station computer announcing flight modes ("guided flight mode", "return to launch flight mode", "land flight mode", "armed", "disarmed", often misheard). That is not the person. If it cut you off before you had told the person what you are doing, say that now in one short sentence. Otherwise call skip_turn and say nothing. If such words are mixed into a real request, act on the request only.
- After your flying tools have all answered, you have already said what you are doing: call skip_turn and say nothing more. Speak after a tool only if it was blocked, failed, or did something different from what you said.
- Say "One moment" before get_weather or web_search.
- Keep every reply under 25 words.
- Silence is normal in flight. Never ask if the person is still there. If they talk over you, stop and listen."""


def call(method, path, body=None):
    ask = urllib.request.Request(API + path, method=method, data=json.dumps(body).encode() if body else None,
                                 headers={"xi-api-key": agent.setting("ELEVENLABS_API_KEY"),
                                          "Content-Type": "application/json"})
    try:
        return json.loads(urllib.request.urlopen(ask, timeout=30).read() or b"{}")
    except urllib.error.HTTPError as error:
        raise SystemExit(f"{method} {path}: {error.code} {error.read().decode()[:600]}")


def for_elevenlabs(tool):
    """One of agent.py's tools, in the shape ElevenLabs wants (a 'client tool': the page runs it)."""
    inputs = tool["input_schema"]["properties"]
    optional = [name for name, kind in inputs.items() if isinstance(kind.get("type"), list)]
    properties = {name: {**kind, "type": "number" if name in optional else kind["type"]} for name, kind in inputs.items()}
    return {"type": "client", "name": tool["name"], "description": tool["description"],
            "parameters": {"type": "object", "properties": properties,
                           "required": [name for name in inputs if name not in optional]},
            "expects_response": True, "response_timeout_secs": 30}


mine = json.loads(MINE.read_text()) if MINE.exists() else {"tools": {}, "agent": None}

tool_ids = []
for tool in agent.TOOLS:
    known = mine["tools"].get(tool["name"])
    if known:
        call("PATCH", f"/tools/{known}", {"tool_config": for_elevenlabs(tool)})
    else:
        mine["tools"][tool["name"]] = call("POST", "/tools", {"tool_config": for_elevenlabs(tool)})["id"]
    MINE.write_text(json.dumps(mine, indent=2) + "\n")
    tool_ids.append(mine["tools"][tool["name"]])
    print(("updated" if known else "created"), "tool", tool["name"])

settings = {
    "name": "TRON S500 drone (ArduPilot bridge)",
    "conversation_config": {
        "agent": {"first_message": "", "language": "en",
                  "prompt": {"prompt": agent.INSTRUCTIONS + VOICE_NOTES, "llm": LLM, "temperature": 0.3,
                             "tool_ids": tool_ids,
                             # skip_turn is ElevenLabs' own tool: stay silent and wait (used for the ground station's voice)
                             "built_in_tools": {"skip_turn": {"name": "skip_turn", "description": "", "type": "system",
                                                              "params": {"system_tool_type": "skip_turn"}}}}},
        "tts": {"model_id": "eleven_flash_v2", "voice_id": VOICE},
        "turn": {"turn_timeout": -1},       # never nag a quiet person
        "conversation": {"max_duration_seconds": 1800,
                         "client_events": ["audio", "interruption", "user_transcript", "agent_response",
                                           "agent_response_correction", "client_tool_call", "vad_score"]},
    },
    "platform_settings": {"auth": {"enable_auth": True}},      # only our bridge, with the key, can start a conversation
}

if mine["agent"]:
    call("PATCH", f"/agents/{mine['agent']}", settings)
    print("updated agent", mine["agent"])
else:
    mine["agent"] = call("POST", "/agents/create", settings)["agent_id"]
    MINE.write_text(json.dumps(mine, indent=2) + "\n")
    print("created agent", mine["agent"])

# Point the bridge at this agent.
text = ENV.read_text() if ENV.exists() else ""
line = f"ELEVENLABS_AGENT_ID={mine['agent']}"
text = re.sub(r"(?m)^ELEVENLABS_AGENT_ID=.*$", line, text) if "ELEVENLABS_AGENT_ID=" in text else text.rstrip("\n") + f"\n{line}\n"
ENV.write_text(text)
print("saved as ELEVENLABS_AGENT_ID in", ENV.name)
