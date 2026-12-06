"""Binary protocol, receiver, and simulated-link regression tests."""
import math
import struct
import zlib

import pytest

from hive.consensus import HiveNode, QuantizedPacket, quantize_latent
from hive.protocol import (
    MAX_FRAME_BYTES,
    MAX_SEQUENCE,
    SYNTHETIC_VECTOR_SCHEMA,
    Message,
    PeerInbox,
    ProtocolError,
    decode,
    encode,
)
from sim.run_benchmark import run_simulation


def packet(sender="a", vector=None):
    return quantize_latent(sender, vector if vector is not None else [0.5, -0.2], 0.75)


def frame(sender="a", seq=0, vector=None, schema=SYNTHETIC_VECTOR_SCHEMA):
    return encode(Message(schema, seq, packet(sender, vector)))


def test_roundtrip_and_wire_is_deterministic():
    original = Message(SYNTHETIC_VECTOR_SCHEMA, MAX_SEQUENCE, packet())
    encoded = encode(original)
    assert decode(encoded) == original
    assert encode(original) == encoded
    assert encoded[:5] == b"HVMP\x01"
    assert len(encoded) <= MAX_FRAME_BYTES


def test_all_truncations_corruption_and_trailing_bytes_rejected():
    original = frame()
    for length in range(len(original)):
        with pytest.raises(ProtocolError):
            decode(original[:length])
    for i in range(len(original)):
        changed = bytearray(original)
        changed[i] ^= 1
        with pytest.raises(ProtocolError):
            decode(bytes(changed))
    with pytest.raises(ProtocolError):
        decode(original + b"\x00")
    with pytest.raises(ProtocolError):
        decode(b"a" * (MAX_FRAME_BYTES + 1))


def _with_crc(data):
    return data[:-4] + struct.pack("!I", zlib.crc32(data[:-4]))


def test_rejects_valid_crc_but_invalid_content():
    original = frame()
    # A valid CRC cannot legitimize an illegal int8 payload or invalid scale.
    bad_payload = bytearray(original)
    bad_payload[-5] = 128  # -128 is outside the codec's allowed range.
    with pytest.raises(ProtocolError):
        decode(_with_crc(bytes(bad_payload)))
    bad_scale = bytearray(original)
    # Header: magic(4), version(1), schema(2), sequence(8), lengths(2).
    struct.pack_into("!d", bad_scale, 17, float("nan"))
    with pytest.raises(ProtocolError):
        decode(_with_crc(bytes(bad_scale)))


@pytest.mark.parametrize("message", [
    Message(0, 0, packet()), Message(65536, 0, packet()), Message(1, -1, packet()),
    Message(1, MAX_SEQUENCE + 1, packet()), Message(1, True, packet()),
    Message(1, 0, QuantizedPacket("!", 1, 0.5, (1,))),
    Message(1, 0, QuantizedPacket("x" * 33, 1, 0.5, (1,))),
    Message(1, 0, QuantizedPacket("a", 1, 0.5, (1,) * 65)),
    Message(1, 0, QuantizedPacket("a", math.inf, 0.5, (1,))),
])
def test_rejects_invalid_messages(message):
    with pytest.raises(ProtocolError):
        encode(message)


def test_inbox_filters_and_commits_sequence_only_on_success():
    node = HiveNode("local", [0.0, 0.0])
    inbox = PeerInbox(node, allowed_senders={"a"}, schema=SYNTHETIC_VECTOR_SCHEMA)
    before = node.latent[:]
    for bad in (frame("unknown"), frame("a", schema=2), frame("a", vector=[1.0])):
        with pytest.raises(ProtocolError):
            inbox.receive(bad)
        assert node.latent == before
    # Invalid blend must not consume the sequence.
    with pytest.raises(ValueError):
        inbox.receive(frame("a", seq=10), max_blend=-0.5)
    assert node.latent == before
    assert inbox.receive(frame("a", seq=10))
    after = node.latent[:]
    assert not inbox.receive(frame("a", seq=10))
    assert not inbox.receive(frame("a", seq=9))
    assert node.latent == after
    assert inbox.receive(frame("a", seq=11))
    assert node.latent != after


def test_simulated_loss_delay_are_deterministic_and_have_expected_boundaries():
    options = {"scenario": "rotor_degradation", "num_agents": 5, "steps": 25, "seed": 8}
    solo = run_simulation(**options, use_hive=False)
    assert run_simulation(**options, use_hive=True, packet_loss=1.0) == solo
    assert run_simulation(**options, use_hive=True, delay_steps=25) == solo
    with_loss = run_simulation(**options, use_hive=True, packet_loss=0.3, delay_steps=2)
    assert with_loss == run_simulation(**options, use_hive=True, packet_loss=0.3, delay_steps=2)
    for loss, delay in ((float("nan"), 0), (-0.1, 0), (1.1, 0), (0, -1), (0, 1001)):
        with pytest.raises(ValueError):
            run_simulation(**options, use_hive=True, packet_loss=loss, delay_steps=delay)


def test_ring_topology_for_one_and_two_nodes():
    for count in (1, 2):
        kwargs = {"scenario": "wind_shear", "num_agents": count, "steps": 12, "use_hive": True, "seed": 4}
        assert run_simulation(**kwargs, topology="ring") == run_simulation(**kwargs, topology="full")
    with pytest.raises(ValueError):
        run_simulation("wind_shear", 5, 12, True, topology="unknown")
