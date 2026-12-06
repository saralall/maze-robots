"""Radio messages between the two robots: JSON format, duplicate check and the radio.

Messages: survivor and hazard ({"type", "robot", "pos": [x, y]}) and status ("state", "half_done").
Pure Python: the emitter and receiver are passed in, so the module is tested without Webots.
"""

import json
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from controller import Emitter, Receiver

MESSAGE_TYPES = ("survivor", "hazard", "status")


def make_message(msg_type: str, robot_id: int, **fields: object) -> dict:
    return {"type": msg_type, "robot": robot_id, **fields}


def decode(text: str) -> dict | None:
    """Parse a received message; None for anything broken or unknown, so a bad packet can't crash a controller."""
    try:
        msg = json.loads(text)
    except json.JSONDecodeError:
        return None
    if not isinstance(msg, dict) or msg.get("type") not in MESSAGE_TYPES or "robot" not in msg:
        return None
    return msg


def is_new_place(pos: tuple[float, float], known: list[tuple[float, float]], radius_m: float) -> bool:
    # Both robots estimate positions from their own odometry, so the same survivor or hazard
    # gets slightly different positions. They lie in different dead ends, far apart, so a
    # report within radius_m of a known place of the same type is that place.
    return all(math.dist(pos, other) > radius_m for other in known)


class Radio:
    """The robot's emitter and receiver on the shared channel."""

    def __init__(self, emitter: "Emitter", receiver: "Receiver", robot_id: int, time_step_ms: int) -> None:
        self.emitter = emitter
        self.receiver = receiver
        self.robot_id = robot_id
        # Both use the e-puck PROTO's default channel 1, which the supervisor listens on too.
        receiver.enable(time_step_ms)

    def send(self, msg: dict) -> None:
        # json.dumps escapes non-ASCII characters, so the text length equals the byte
        # length, which Emitter.send() relies on.
        self.emitter.send(json.dumps(msg))

    def receive_all(self) -> list[dict]:
        """Return the partner's valid messages received since the last call."""
        messages = []
        while self.receiver.getQueueLength() > 0:
            msg = decode(self.receiver.getString())
            self.receiver.nextPacket()
            if msg is not None and msg.get("robot") != self.robot_id:
                messages.append(msg)
        return messages
