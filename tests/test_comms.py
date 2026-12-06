"""Tests for comms.py: message building, encoding, decoding and filtering."""

import json

import comms


class FakeEmitter:
    """Stands in for a Webots Emitter; remembers what was sent."""

    def __init__(self) -> None:
        """Start with no sent packets."""
        self.sent: list[str] = []

    def send(self, text: str) -> None:
        """Remember a sent packet."""
        self.sent.append(text)


class FakeReceiver:
    """Stands in for a Webots Receiver with a queue of packets."""

    def __init__(self, packets: list[str]) -> None:
        """Start with the given packets in the queue."""
        self.packets = list(packets)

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


def test_make_message_has_type_and_sender() -> None:
    msg = comms.make_message("survivor", 2, pos=[1.0, 2.0])
    assert msg == {"type": "survivor", "robot": 2, "pos": [1.0, 2.0]}


def test_every_message_type_survives_the_round_trip() -> None:
    for msg in (
        comms.make_message("status", 1, state="EXPLORE", half_done=False),
        comms.make_message("survivor", 1, pos=[0.9, 0.3]),
        comms.make_message("hazard", 2, pos=[-0.3, 0.6]),
    ):
        assert comms.decode(json.dumps(msg)) == msg


def test_decode_drops_invalid_messages() -> None:
    assert comms.decode("{not json") is None
    assert comms.decode("[1, 2, 3]") is None
    assert comms.decode('{"type": "selfie", "robot": 1}') is None
    assert comms.decode('{"type": "status"}') is None


def test_radio_skips_own_and_broken_messages() -> None:
    own = json.dumps(comms.make_message("status", 1, state="EXPLORE"))
    other = json.dumps(comms.make_message("status", 2, state="EXPLORE"))
    emitter = FakeEmitter()
    receiver = FakeReceiver([own, "garbage", other])
    radio = comms.Radio(emitter, receiver, robot_id=1, time_step_ms=32)  # pyright: ignore[reportArgumentType]

    assert [m["robot"] for m in radio.receive_all()] == [2]
    assert receiver.getQueueLength() == 0

    radio.send({"type": "status"})
    assert emitter.sent == ['{"type": "status"}']


def test_is_new_place_merges_close_reports() -> None:
    """A report near a known place is a duplicate; a far one is new."""
    known = [(0.9, 0.3)]
    assert not comms.is_new_place((0.95, 0.4), known, 0.25)
    assert comms.is_new_place((0.3, 0.3), known, 0.25)
    assert comms.is_new_place((0.3, 0.3), [], 0.25)
