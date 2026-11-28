"""Radio messages between the two robots: JSON encoding and the radio wrapper.

Messages are dictionaries sent as JSON text (SPEC §8), for example:

    {"v": 1, "type": "junction", "robot": 1, "t": 12.34,
     "pos": [0.52, 1.10], "exits": {"N": "explored", "E": "unexplored"},
     "from": [0.52, 0.85], "dir": "N"}

Types and their extra fields:
    junction: "pos", "exits", optional "from" + "dir" (corridor used to arrive)
    survivor: "pos" of the survivor
    hazard:   "pos" of the hazard, "jid_pos" and "dir" of the blocked exit
    status:   "state" of the sender

Devices: the e-puck radio emitter and receiver. They are passed in by
`scout.py` through `init()`, so this module never imports Webots and its
encoding functions can be tested with pytest.
"""

import json
from typing import TYPE_CHECKING

import config

if TYPE_CHECKING:
    from controller import Emitter, Receiver

MESSAGE_TYPES = ("junction", "survivor", "hazard", "status")

# Radio devices and this robot's id, set once by init().
_emitter: "Emitter | None" = None
_receiver: "Receiver | None" = None
_robot_id = 0


def make_message(msg_type: str, robot_id: int, t: float, **fields: object) -> dict:
    """Build a message dictionary with the common header fields.

    Args:
        msg_type: One of MESSAGE_TYPES.
        robot_id: Id of the sending robot.
        t: Simulation time in seconds when the message is created.
        **fields: The type-specific fields, for example pos=[x, y].

    Returns:
        The message dictionary.
    """
    return {"v": config.MESSAGE_VERSION, "type": msg_type, "robot": robot_id,
            "t": round(t, 3), **fields}


def encode(msg: dict) -> str:
    """Turn a message dictionary into JSON text for the radio."""
    # json.dumps escapes non-ASCII characters by default, so the text length
    # equals its byte length, which Emitter.send() relies on.
    return json.dumps(msg)


def decode(text: str) -> dict | None:
    """Turn received JSON text back into a message dictionary.

    Broken or unknown messages are dropped instead of raising an error, so
    one bad packet cannot crash the robot's controller.

    Args:
        text: The received text.

    Returns:
        The message, or None if it is not valid JSON, not a dictionary, has a
        different version, or has an unknown type.
    """
    try:
        msg = json.loads(text)
    except json.JSONDecodeError:
        return None
    if not isinstance(msg, dict):
        return None
    if msg.get("v") != config.MESSAGE_VERSION:
        return None
    if msg.get("type") not in MESSAGE_TYPES:
        return None
    return msg


def init(emitter: "Emitter", receiver: "Receiver", robot_id: int, time_step_ms: int) -> None:
    """Set up the radio. Call once before send() or receive_all().

    Args:
        emitter: The robot's radio emitter device.
        receiver: The robot's radio receiver device.
        robot_id: Id of this robot, used to ignore its own messages.
        time_step_ms: Simulation time step in milliseconds; the receiver is
            sampled at this rate.
    """
    global _emitter, _receiver, _robot_id
    _emitter = emitter
    _receiver = receiver
    _robot_id = robot_id
    emitter.setChannel(config.RADIO_CHANNEL)
    receiver.setChannel(config.RADIO_CHANNEL)
    receiver.enable(time_step_ms)


def send(msg: dict) -> None:
    """Broadcast a message to the other robot."""
    if _emitter is None:
        raise RuntimeError("comms.init() must be called before send()")
    _emitter.send(encode(msg))


def receive_all() -> list[dict]:
    """Return all valid messages from the other robot received since last call.

    Messages from this robot itself are skipped; broken or unknown messages
    are dropped (see decode()).
    """
    if _receiver is None:
        raise RuntimeError("comms.init() must be called before receive_all()")
    messages = []
    while _receiver.getQueueLength() > 0:
        msg = decode(_receiver.getString())
        _receiver.nextPacket()
        if msg is not None and msg.get("robot") != _robot_id:
            messages.append(msg)
    return messages
