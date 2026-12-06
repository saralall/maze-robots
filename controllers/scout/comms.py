"""Radio messages between the two robots: JSON format and the radio (emitter + receiver).

Two message types:
    {"type": "survivor", "robot": 1, "pos": [x, y]}
    {"type": "status", "robot": 2, "state": "DONE", "half_done": true}
Pure Python: the devices are passed in, so the module is tested without Webots.
"""

import json
import math
import random
from typing import TYPE_CHECKING

import config

if TYPE_CHECKING:
    from controller import Emitter, Receiver

MESSAGE_TYPES = ("survivor", "status")


def make_message(msg_type: str, robot_id: int, **fields: object) -> dict:
    return {"type": msg_type, "robot": robot_id, **fields}


def encode(msg: dict) -> str:
    # json.dumps escapes non-ASCII characters, so the text length equals the byte
    # length, which Emitter.send() relies on.
    return json.dumps(msg)


def decode(text: str) -> dict | None:
    """Parse a received message; None for anything broken or unknown, so a bad packet can't crash a controller."""
    try:
        msg = json.loads(text)
    except json.JSONDecodeError:
        return None
    if not isinstance(msg, dict) or msg.get("type") not in MESSAGE_TYPES or "robot" not in msg:
        return None
    return msg


def is_new_survivor(pos: tuple[float, float], known: list[tuple[float, float]], radius_m: float) -> bool:
    # Both robots estimate positions from their own odometry, so the same survivor gets
    # slightly different positions. Survivors stand in different dead ends, far apart,
    # so a sighting within radius_m of a known survivor is that survivor.
    return all(math.dist(pos, other) > radius_m for other in known)


def keep_message(rng: random.Random, drop_rate: float) -> bool:
    """Decide whether a received message survives the simulated packet loss."""
    # No random draw when the drop rate is 0, so default runs stay identical.
    return drop_rate <= 0 or rng.random() >= drop_rate


class Radio:
    """The robot's emitter and receiver on the shared channel."""

    def __init__(self, emitter: "Emitter", receiver: "Receiver", robot_id: int, time_step_ms: int) -> None:
        self.emitter = emitter
        self.receiver = receiver
        self.robot_id = robot_id
        # Its own generator, so message loss never shifts the sensor-noise draws.
        self.drop_rng = random.Random(f"radio-{config.SEED}-{robot_id}")
        emitter.setChannel(config.RADIO_CHANNEL)
        receiver.setChannel(config.RADIO_CHANNEL)
        receiver.enable(time_step_ms)

    def send(self, msg: dict) -> None:
        self.emitter.send(encode(msg))

    def receive_all(self) -> list[dict]:
        """Return the partner's valid messages received since the last call."""
        messages = []
        while self.receiver.getQueueLength() > 0:
            msg = decode(self.receiver.getString())
            self.receiver.nextPacket()
            if (
                msg is not None
                and msg.get("robot") != self.robot_id
                and keep_message(self.drop_rng, config.RADIO_DROP_RATE)
            ):
                messages.append(msg)
        return messages
