"""Bounded versioned binary frames for experiments, NOT an authenticated protocol.

CRC detects accidental corruption only. Sender IDs can be forged, and sequence
tracking is in-memory and resets on restart. Never use for aircraft control.
"""
from __future__ import annotations

import math
import re
import struct
import zlib
from dataclasses import dataclass

from hive.consensus import MAX_ABS_VALUE, HiveNode, QuantizedPacket, dequantize_latent
from hive.policy import SelectivePolicy

MAGIC = b"HVMP"
VERSION = 1
SYNTHETIC_VECTOR_SCHEMA = 1
# Schema 2: world-frame environmental acceleration (x, y, z), m/s².
ENVIRONMENT_WIND_SCHEMA = 2
# Schema 3: x/y/z acceleration and x/y/z boolean validity masks.
ROBUST_WIND_SCHEMA = 3
# Schema 4: raw model residual samples (world acceleration, m/s²), not wind estimates.
SPECTRAL_RESIDUAL_SCHEMA = 4
# Schema 5: measured world position, corrected residual, and local fault flag.
HYBRID_RESIDUAL_SCHEMA = 5
MAX_SENDER_BYTES = 32
MAX_DIMENSIONS = 64
MAX_PEERS = 256
MAX_SEQUENCE = (1 << 64) - 1
_HEADER = struct.Struct("!4sBHQBBdd")
_CRC = struct.Struct("!I")
MAX_FRAME_BYTES = _HEADER.size + MAX_SENDER_BYTES + MAX_DIMENSIONS + _CRC.size
_SENDER = re.compile(r"[A-Za-z0-9._-]{1,32}\Z", re.ASCII)


class ProtocolError(ValueError):
    """A frame or receiver configuration violates the protocol contract."""


@dataclass(frozen=True)
class Message:
    schema: int
    sequence: int
    packet: QuantizedPacket


def _sender_bytes(sender_id: str) -> bytes:
    if not isinstance(sender_id, str) or _SENDER.fullmatch(sender_id) is None:
        raise ProtocolError("sender_id must be 1–32 ASCII letters, digits, '.', '_' or '-'")
    return sender_id.encode("ascii")


def encode(message: Message) -> bytes:
    """Encode a message in network byte order with a trailing CRC-32."""
    if type(message.schema) is not int or not 1 <= message.schema <= 65535:
        raise ProtocolError("schema must be an integer in [1, 65535]")
    if type(message.sequence) is not int or not 0 <= message.sequence <= MAX_SEQUENCE:
        raise ProtocolError("sequence must be an unsigned 64-bit integer")
    packet = message.packet
    sender = _sender_bytes(packet.sender_id)
    if not 1 <= len(packet.payload) <= MAX_DIMENSIONS:
        raise ProtocolError("payload dimension must be in [1, 64]")
    try:
        dequantize_latent(packet)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ProtocolError(f"invalid packet: {exc}") from exc
    if packet.scale > MAX_ABS_VALUE:
        raise ProtocolError("scale exceeds protocol limit")
    header = _HEADER.pack(MAGIC, VERSION, message.schema, message.sequence, len(sender),
                          len(packet.payload), packet.scale, packet.confidence)
    payload = struct.pack(f"!{len(packet.payload)}b", *packet.payload)
    body = header + sender + payload
    return body + _CRC.pack(zlib.crc32(body))


def decode(frame: bytes) -> Message:
    """Parse a complete frame, rejecting corruption, malformed values and trailing bytes."""
    if not isinstance(frame, bytes):
        raise ProtocolError("frame must be bytes")
    if not _HEADER.size + 1 + 1 + _CRC.size <= len(frame) <= MAX_FRAME_BYTES:
        raise ProtocolError("invalid frame length")
    magic, version, schema, sequence, sender_len, dim, scale, confidence = _HEADER.unpack_from(frame)
    if magic != MAGIC or version != VERSION:
        raise ProtocolError("unsupported magic or version")
    if schema == 0 or not 1 <= sender_len <= MAX_SENDER_BYTES or not 1 <= dim <= MAX_DIMENSIONS:
        raise ProtocolError("invalid schema, sender length or dimension")
    if len(frame) != _HEADER.size + sender_len + dim + _CRC.size:
        raise ProtocolError("frame length does not match header")
    expected_crc = _CRC.unpack_from(frame, len(frame) - _CRC.size)[0]
    if zlib.crc32(frame[:-_CRC.size]) != expected_crc:
        raise ProtocolError("CRC mismatch")
    try:
        sender = frame[_HEADER.size:_HEADER.size + sender_len].decode("ascii")
    except UnicodeDecodeError as exc:
        raise ProtocolError("sender is not ASCII") from exc
    _sender_bytes(sender)
    payload = struct.unpack_from(f"!{dim}b", frame, _HEADER.size + sender_len)
    packet = QuantizedPacket(sender, scale, confidence, payload)
    try:
        dequantize_latent(packet)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ProtocolError(f"invalid packet: {exc}") from exc
    if scale > MAX_ABS_VALUE:
        raise ProtocolError("scale exceeds protocol limit")
    return Message(schema, sequence, packet)


class PeerInbox:
    """Allowlisted, monotonic in-memory sequencing for one experimental node.

    This is not authentication or durable replay protection. Create only from
    trusted local configuration; anyone able to inject a frame can spoof an ID
    or advance its sequence number. This object is not thread-safe.
    """

    def __init__(self, node: HiveNode, *, allowed_senders: set[str], schema: int,
                 policy: SelectivePolicy | None = None) -> None:
        if type(schema) is not int or not 1 <= schema <= 65535:
            raise ProtocolError("schema must be an integer in [1, 65535]")
        if len(allowed_senders) > MAX_PEERS:
            raise ProtocolError("too many allowed senders")
        for sender in allowed_senders:
            _sender_bytes(sender)
            if sender == node.agent_id:
                raise ProtocolError("allowlist must not include this node")
        if policy is not None and not isinstance(policy, SelectivePolicy):
            raise ProtocolError("invalid selective policy")
        self.node = node
        self.policy = policy
        self.schema = schema
        self.allowed_senders = frozenset(allowed_senders)
        self._last_sequence: dict[str, int] = {}

    def receive(self, frame: bytes, *, max_blend: float = 0.35) -> bool:
        """Merge a new frame; return False for stale or policy-rejected frames.

        Errors leave replay state unchanged. A valid policy-rejected message
        consumes its sequence so it cannot later be replayed as a new message.
        """
        message = decode(frame)
        if message.schema != self.schema:
            raise ProtocolError("schema mismatch")
        if message.packet.sender_id not in self.allowed_senders:
            raise ProtocolError("sender not allowlisted")
        if len(message.packet.payload) != len(self.node.latent):
            raise ProtocolError("latent dimension mismatch")
        last = self._last_sequence.get(message.packet.sender_id)
        if last is not None and message.sequence <= last:
            return False
        if not math.isfinite(max_blend) or not 0.0 <= max_blend <= 1.0:
            raise ValueError("max_blend must be finite and between 0 and 1")
        if not math.isfinite(self.node.confidence) or not 0.0 <= self.node.confidence <= 1.0:
            raise ValueError("confidence must be finite and between 0 and 1")
        if self.policy is not None and not self.policy.accepts(self.node, dequantize_latent(message.packet)):
            self._last_sequence[message.packet.sender_id] = message.sequence
            return False
        self.node.merge_peer(message.packet, max_blend=max_blend)
        self._last_sequence[message.packet.sender_id] = message.sequence
        return True
