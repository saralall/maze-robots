import json
import math

# the only message types a robot accepts
MESSAGE_TYPES = ("survivor", "hazard", "status")


def decode(text):
    """Parse a received message, None for anything broken or unknown, so a bad packet can't crash a controller"""
    try:
        msg = json.loads(text)
    except json.JSONDecodeError:
        return None
    if not isinstance(msg, dict) or msg.get("type") not in MESSAGE_TYPES or "robot" not in msg:
        return None
    return msg


def is_new_place(pos, known, radius_m):
    """
    True if pos is farther than radius_m from every known place of the same type.

    Each robot estimates positions with its own odometry, so the same survivor or hazard
    gets slightly different positions from the two robots. Survivors and hazards lie far
    apart, so a report within radius_m of a known place is that same place.
    """
    for other in known:
        if math.dist(pos, other) <= radius_m:
            return False
    return True


class Radio:
    """
    The robot's emitter and receiver on channel 1, the e-puck default, which the supervisor also hears.
    Messages are JSON: survivor and hazard {"type", "robot", "pos": [x, y]} and
    status {"type", "robot", "state", "half_done"}.
    """

    def __init__(self, emitter, receiver, robot_id, time_step_ms):
        self.emitter = emitter
        self.receiver = receiver
        self.robot_id = robot_id
        receiver.enable(time_step_ms)

    def send(self, msg):
        """
        Send a message as JSON.
        json.dumps writes plain ASCII, so the text length equals its size in bytes, as Emitter.send() needs.
        """
        self.emitter.send(json.dumps(msg))

    def receive_all(self):
        """Return the partner's valid messages received since the last call"""
        messages = []
        while self.receiver.getQueueLength() > 0:
            msg = decode(self.receiver.getString())
            self.receiver.nextPacket()
            if msg is not None and msg.get("robot") != self.robot_id:
                messages.append(msg)
        return messages
