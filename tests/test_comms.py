"""Tests for comms.py: message building, encoding, decoding and filtering."""

import comms


class FakeEmitter:
    """Stands in for a Webots Emitter; remembers what was sent."""

    def __init__(self) -> None:
        """Start with no sent packets."""
        self.sent: list[str] = []
        self.channel = -1

    def setChannel(self, channel: int) -> None:
        """Remember the radio channel."""
        self.channel = channel

    def send(self, text: str) -> None:
        """Remember a sent packet."""
        self.sent.append(text)


class FakeReceiver:
    """Stands in for a Webots Receiver with a queue of packets."""

    def __init__(self, packets: list[str]) -> None:
        """Start with the given packets in the queue."""
        self.packets = list(packets)
        self.channel = -1

    def setChannel(self, channel: int) -> None:
        """Remember the radio channel."""
        self.channel = channel

    def enable(self, time_step_ms: int) -> None:
        """Do nothing; a real receiver starts listening here."""

    def getQueueLength(self) -> int:
        """Return the number of waiting packets."""
        return len(self.packets)

    def getString(self) -> str:
        """Return the oldest waiting packet."""
        return self.packets[0]

    def nextPacket(self) -> None:
        """Drop the oldest waiting packet."""
        self.packets.pop(0)


def test_make_message_has_header() -> None:
    """Every message carries version, type, sender and time."""
    msg = comms.make_message("survivor", 2, 12.34567, pos=[1.0, 2.0])
    assert msg == {"v": 1, "type": "survivor", "robot": 2, "t": 12.346, "pos": [1.0, 2.0]}


def test_encode_decode_round_trip() -> None:
    """A message survives encoding and decoding unchanged."""
    msg = comms.make_message("status", 1, 3.0, pos=[0.5, 1.1], state="EXPLORE", half_done=False)
    assert comms.decode(comms.encode(msg)) == msg


def test_decode_drops_invalid_messages() -> None:
    """Broken JSON, non-dictionaries, wrong versions and unknown types are dropped."""
    assert comms.decode("{not json") is None
    assert comms.decode("[1, 2, 3]") is None
    assert comms.decode('{"v": 2, "type": "status", "robot": 1, "t": 0}') is None
    assert comms.decode('{"v": 1, "type": "selfie", "robot": 1, "t": 0}') is None


def test_send_and_receive_skip_own_messages() -> None:
    """receive_all returns the other robot's valid messages only."""
    own = comms.encode(comms.make_message("status", 1, 1.0, state="EXPLORE"))
    other = comms.encode(comms.make_message("status", 2, 1.0, state="EXPLORE"))
    emitter = FakeEmitter()
    receiver = FakeReceiver([own, "garbage", other])
    comms.init(emitter, receiver, robot_id=1, time_step_ms=32)  # pyright: ignore[reportArgumentType]

    messages = comms.receive_all()
    assert [m["robot"] for m in messages] == [2]
    assert receiver.getQueueLength() == 0

    comms.send({"v": 1, "type": "status"})
    assert emitter.sent == ['{"v": 1, "type": "status"}']
    assert emitter.channel == receiver.channel == 1


def test_junction_type_is_no_longer_accepted() -> None:
    """The junction message of the old map-sharing plan is dropped as an unknown type."""
    assert comms.decode('{"v": 1, "type": "junction", "robot": 1, "t": 0}') is None


def test_is_new_survivor_merges_close_sightings() -> None:
    """A sighting near a known survivor is a duplicate; a far one is new."""
    known = [(0.9, 0.3)]
    assert not comms.is_new_survivor((0.95, 0.4), known, 0.25)
    assert comms.is_new_survivor((0.3, 0.3), known, 0.25)
    assert comms.is_new_survivor((0.3, 0.3), [], 0.25)
