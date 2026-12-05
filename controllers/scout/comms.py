"""Radio messages between the two robots: JSON encoding and the radio wrapper.

Messages are dictionaries sent as JSON text (SPEC §8), for example:

    {"v": 1, "type": "survivor", "robot": 1, "t": 12.34, "pos": [0.52, 1.10]}

Types and their extra fields:
    survivor: "pos" of the survivor (estimated by the sender)
    hazard:   "pos" of the hazard (allowed by the format; the scout does not send it)
    status:   "pos" of the sender, its "state" and "half_done" (True once it has
              reached the other robot's entrance; the finish rule needs it)

Survivors from both robots are merged without duplicates: a sighting near a
known survivor is the same survivor (is_new_survivor).

For the message-loss experiment, received messages can be dropped at random
(config.RADIO_DROP_RATE, see keep_message()). The format itself never changes.

Devices: the e-puck radio emitter and receiver. They are passed in by
`scout.py` through `init()`, so this module never imports Webots and its
encoding functions can be tested with pytest.
"""

import json
import math
import random
from typing import TYPE_CHECKING

import config

if TYPE_CHECKING:
    from controller import Emitter, Receiver

MESSAGE_TYPES = ("survivor", "hazard", "status")

# Radio devices and this robot's id, set once by init().
_emitter: "Emitter | None" = None
_receiver: "Receiver | None" = None
_robot_id = 0
_drop_rng = random.Random(0)  # replaced in init(); used only when RADIO_DROP_RATE > 0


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


def is_new_survivor(pos: tuple[float, float], known: list[tuple[float, float]], radius_m: float) -> bool:
    """Check whether a survivor sighting is a survivor not known yet.

    Both robots estimate survivor positions from their own odometry, so the same
    survivor gets slightly different positions. Survivors stand in different
    dead ends, far apart, so any sighting within radius_m of a known survivor
    is taken to be that survivor.

    Args:
        pos: Estimated (x, y) of the sighting in metres.
        known: Positions of the survivors known so far (own and received).
        radius_m: Sightings closer than this to a known survivor are duplicates.

    Returns:
        True if no known survivor is within radius_m.
    """
    return all(math.dist(pos, other) > radius_m for other in known)


def keep_message(rng: random.Random, drop_rate: float) -> bool:
    """Decide whether a received message survives the simulated packet loss.

    Args:
        rng: Random generator of this robot's radio (seeded per run and robot).
        drop_rate: Probability (0..1) that a message is lost.

    Returns:
        True if the message is kept. With drop_rate <= 0 no random number is
        drawn, so runs without loss behave exactly as before the setting existed.
    """
    return drop_rate <= 0 or rng.random() >= drop_rate


def init(emitter: "Emitter", receiver: "Receiver", robot_id: int, time_step_ms: int) -> None:
    """Set up the radio. Call once before send() or receive_all().

    Args:
        emitter: The robot's radio emitter device.
        receiver: The robot's radio receiver device.
        robot_id: Id of this robot, used to ignore its own messages.
        time_step_ms: Simulation time step in milliseconds; the receiver is
            sampled at this rate.
    """
    global _emitter, _receiver, _robot_id, _drop_rng
    _emitter = emitter
    _receiver = receiver
    _robot_id = robot_id
    # Its own generator (not the sensor-noise one in sensing.py), so message loss
    # never shifts the noise draws; seeded by run seed and robot id for repeatable runs.
    _drop_rng = random.Random(f"radio-{config.SEED}-{robot_id}")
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
    are dropped (see decode()), and so is a share of the partner's messages
    when config.RADIO_DROP_RATE > 0 (simulated packet loss).
    """
    if _receiver is None:
        raise RuntimeError("comms.init() must be called before receive_all()")
    messages = []
    while _receiver.getQueueLength() > 0:
        msg = decode(_receiver.getString())
        _receiver.nextPacket()
        if msg is not None and msg.get("robot") != _robot_id and keep_message(_drop_rng, config.RADIO_DROP_RATE):
            messages.append(msg)
    return messages
