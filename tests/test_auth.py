"""Experimental authenticated envelope and in-memory replay checks."""
import struct
import zlib

import pytest

from hive.auth import (
    AUTH_MAGIC,
    MAX_AUTH_FRAME_BYTES,
    TAG_BYTES,
    AuthenticatedPeerInbox,
    AuthenticationError,
    encode_authenticated,
    verify_authenticated,
)
from hive.consensus import HiveNode, quantize_latent
from hive.protocol import SYNTHETIC_VECTOR_SCHEMA, Message
from sim.run_benchmark import run_simulation

KEY_A = bytes(range(32))  # Public test vector only; never use for real keys.
KEY_B = bytes(range(1, 33))


def message(sender="a", sequence=1, values=None, schema=SYNTHETIC_VECTOR_SCHEMA):
    return Message(schema, sequence, quantize_latent(sender, values or [1.0, -0.5], 0.8))


def test_authenticated_round_trip_and_bounds():
    original = message()
    envelope = encode_authenticated(original, key=KEY_A)
    assert envelope.startswith(AUTH_MAGIC)
    assert len(envelope) <= MAX_AUTH_FRAME_BYTES
    decoded, inner = verify_authenticated(envelope, keys={"a": KEY_A})
    assert decoded == original
    assert inner.startswith(b"HVMP")
    assert envelope == encode_authenticated(original, key=KEY_A)
    with pytest.raises(ValueError):
        encode_authenticated(original, key=b"short")


def test_tampering_unknown_sender_wrong_keys_rejected():
    envelope = encode_authenticated(message(), key=KEY_A)
    for i in range(len(envelope)):
        modified = bytearray(envelope)
        modified[i] ^= 1
        with pytest.raises(AuthenticationError):
            verify_authenticated(bytes(modified), keys={"a": KEY_A})
    for length in range(len(envelope)):
        with pytest.raises(AuthenticationError):
            verify_authenticated(envelope[:length], keys={"a": KEY_A})
    for keys in ({}, {"a": KEY_B}, {"b": KEY_A}, {"a": b"short"}):
        with pytest.raises(AuthenticationError):
            verify_authenticated(envelope, keys=keys)
    with pytest.raises(AuthenticationError):
        verify_authenticated(envelope + b"\0", keys={"a": KEY_A})


def test_recomputed_crc_does_not_bypass_hmac():
    encoded = bytearray(encode_authenticated(message(), key=KEY_A))
    # Change a signed payload byte and recompute the CRC without changing the tag.
    inner_end = len(encoded) - TAG_BYTES
    encoded[inner_end - 5] ^= 1
    crc = zlib.crc32(encoded[len(AUTH_MAGIC):inner_end - 4])
    struct.pack_into("!I", encoded, inner_end - 4, crc)
    with pytest.raises(AuthenticationError):
        verify_authenticated(bytes(encoded), keys={"a": KEY_A})


def test_authentication_happens_before_sequence_and_state_updates():
    node = HiveNode("local", [0.0, 0.0])
    inbox = AuthenticatedPeerInbox(node, peer_keys={"a": KEY_A}, schema=1)
    before = node.latent[:]
    forged = encode_authenticated(message(sequence=99), key=KEY_B)
    with pytest.raises(AuthenticationError):
        inbox.receive(forged)
    assert node.latent == before
    frame = encode_authenticated(message(sequence=2), key=KEY_A)
    assert inbox.receive(frame)  # Forgery did not consume sequence 99.
    after = node.latent[:]
    assert not inbox.receive(frame)
    assert node.latent == after
    with pytest.raises(ValueError):
        inbox.receive(encode_authenticated(message(sequence=3), key=KEY_A), max_blend=-1)
    assert node.latent == after
    assert inbox.receive(encode_authenticated(message(sequence=3), key=KEY_A))


def test_authenticated_simulation_preserves_loss_and_delay_behavior():
    for topology in ("ring", "full"):
        for loss in (0.0, 0.3, 1.0):
            options = {"scenario": "rotor_degradation", "num_agents": 5, "steps": 25, "use_hive": True,
                           "seed": 9, "topology": topology, "packet_loss": loss, "delay_steps": 2}
            assert run_simulation(**options, authenticated=True) == run_simulation(**options)
    with pytest.raises(ValueError):
        run_simulation("wind_shear", 1, 1, True, authenticated=1)


def test_authenticated_wrong_schema_and_dimensions_do_not_consume_sequence():
    node = HiveNode("local", [0.0, 0.0])
    inbox = AuthenticatedPeerInbox(node, peer_keys={"a": KEY_A}, schema=1)
    for bad in (message(sequence=7, schema=2), message(sequence=7, values=[1.0])):
        with pytest.raises(ValueError):
            inbox.receive(encode_authenticated(bad, key=KEY_A))
        assert node.latent == [0.0, 0.0]
    assert inbox.receive(encode_authenticated(message(sequence=7), key=KEY_A))


def test_reject_invalid_key_configuration_and_plain_frames():
    from hive.protocol import encode

    node = HiveNode("local", [0.0, 0.0])
    with pytest.raises(ValueError):
        AuthenticatedPeerInbox(node, peer_keys={"a": b"short"}, schema=1)
    inbox = AuthenticatedPeerInbox(node, peer_keys={"a": KEY_A}, schema=1)
    with pytest.raises(AuthenticationError):
        inbox.receive(encode(message()))
    assert node.latent == [0.0, 0.0]


def test_authenticated_wire_test_vector():
    expected = bytes.fromhex(
        "484d413148564d50010001000000000000000101023f802040810204083fe999999999999a"
        "617fc00c27db05c1d95c7b7e628258107574ded7f9243861189229bc5894f5322ec3106ae3b783"
    )
    assert encode_authenticated(message(), key=KEY_A) == expected
    assert verify_authenticated(expected, keys={"a": KEY_A})[0] == message()


def test_hmac_verification_uses_constant_time_comparison(monkeypatch):
    from hive import auth

    calls = []
    original = auth.hmac.compare_digest

    def compare(actual, expected):
        calls.append((actual, expected))
        return original(actual, expected)

    monkeypatch.setattr(auth.hmac, 'compare_digest', compare)
    frame = encode_authenticated(message(), key=KEY_A)
    assert verify_authenticated(frame, keys={'a': KEY_A})[0] == message()
    assert len(calls) == 1 and all(len(value) == TAG_BYTES for value in calls[0])
