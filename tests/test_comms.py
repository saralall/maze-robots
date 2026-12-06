"""Tests for comms.py: message building, encoding, decoding and filtering."""

import random

import pytest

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


def test_make_message_has_type_and_sender() -> None:
    msg = comms.make_message("survivor", 2, pos=[1.0, 2.0])
    assert msg == {"type": "survivor", "robot": 2, "pos": [1.0, 2.0]}


def test_encode_decode_round_trip() -> None:
    msg = comms.make_message("status", 1, state="EXPLORE", half_done=False)
    assert comms.decode(comms.encode(msg)) == msg


def test_decode_drops_invalid_messages() -> None:
    assert comms.decode("{not json") is None
    assert comms.decode("[1, 2, 3]") is None
    assert comms.decode('{"type": "selfie", "robot": 1}') is None
    assert comms.decode('{"type": "hazard", "robot": 1}') is None
    assert comms.decode('{"type": "status"}') is None


def test_radio_skips_own_and_broken_messages() -> None:
    own = comms.encode(comms.make_message("status", 1, state="EXPLORE"))
    other = comms.encode(comms.make_message("status", 2, state="EXPLORE"))
    emitter = FakeEmitter()
    receiver = FakeReceiver([own, "garbage", other])
    radio = comms.Radio(emitter, receiver, robot_id=1, time_step_ms=32)  # pyright: ignore[reportArgumentType]

    assert [m["robot"] for m in radio.receive_all()] == [2]
    assert receiver.getQueueLength() == 0

    radio.send({"type": "status"})
    assert emitter.sent == ['{"type": "status"}']
    assert emitter.channel == receiver.channel == 1


def test_is_new_survivor_merges_close_sightings() -> None:
    """A sighting near a known survivor is a duplicate; a far one is new."""
    known = [(0.9, 0.3)]
    assert not comms.is_new_survivor((0.95, 0.4), known, 0.25)
    assert comms.is_new_survivor((0.3, 0.3), known, 0.25)
    assert comms.is_new_survivor((0.3, 0.3), [], 0.25)


def test_keep_message_draws_nothing_without_loss() -> None:
    """With drop rate 0 every message is kept and the generator is not touched."""
    rng = random.Random(1)
    state = rng.getstate()
    assert all(comms.keep_message(rng, 0.0) for _ in range(100))
    assert rng.getstate() == state


def test_keep_message_drops_about_the_given_share() -> None:
    """With drop rate 0.5 about half of many messages are dropped, and always the same ones per seed."""
    rng_a, rng_b = random.Random(7), random.Random(7)
    run_a = [comms.keep_message(rng_a, 0.5) for _ in range(2000)]
    run_b = [comms.keep_message(rng_b, 0.5) for _ in range(2000)]
    assert run_a == run_b
    assert 0.45 < sum(run_a) / len(run_a) < 0.55
    assert not any(comms.keep_message(rng_a, 1.0) for _ in range(100))


def test_radio_drops_partner_messages_at_full_loss(monkeypatch: pytest.MonkeyPatch) -> None:
    """RADIO_DROP_RATE = 1 loses every message from the partner, but the queue is still emptied."""
    monkeypatch.setattr(comms.config, "RADIO_DROP_RATE", 1.0)
    other = comms.encode(comms.make_message("status", 2, state="EXPLORE"))
    receiver = FakeReceiver([other, other])
    radio = comms.Radio(FakeEmitter(), receiver, robot_id=1, time_step_ms=32)  # pyright: ignore[reportArgumentType]
    assert radio.receive_all() == []
    assert receiver.getQueueLength() == 0
