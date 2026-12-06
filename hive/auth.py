"""Experimental HMAC envelope for in-memory protocol experiments.

This is not a complete secure transport or a flight-safety mechanism. In
particular, keys and sequence counters are not persisted or provisioned here.
"""
from __future__ import annotations

import hashlib
import hmac
from collections.abc import Mapping

from hive.consensus import HiveNode
from hive.policy import SelectivePolicy
from hive.protocol import (
    MAX_FRAME_BYTES,
    MAX_PEERS,
    Message,
    PeerInbox,
    ProtocolError,
    decode,
    encode,
)

AUTH_MAGIC = b"HMA1"
TAG_BYTES = hashlib.sha256().digest_size
MAX_AUTH_FRAME_BYTES = len(AUTH_MAGIC) + MAX_FRAME_BYTES + TAG_BYTES
_DOMAIN = b"HiveMorph authenticated frame v1\0"


class AuthenticationError(ProtocolError):
    """A frame cannot be authenticated against the configured peer keys."""


def _validate_key(key: bytes) -> None:
    if type(key) is not bytes or len(key) != 32:
        raise ValueError("key must be exactly 32 bytes")


def encode_authenticated(message: Message, *, key: bytes) -> bytes:
    """Wrap a v1 frame with HMAC-SHA256, using an externally provisioned key."""
    _validate_key(key)
    body = AUTH_MAGIC + encode(message)
    tag = hmac.new(key, _DOMAIN + body, hashlib.sha256).digest()
    return body + tag


def verify_authenticated(envelope: bytes, *, keys: Mapping[str, bytes]) -> tuple[Message, bytes]:
    """Verify one complete envelope and return its parsed message and inner frame.

    The bounded inner frame is parsed before authentication only to select the
    claimed sender's key; no model or replay state is changed by this function.
    Parsing and key lookup are not constant-time. Unknown sender, corruption,
    malformed frames and bad tags all raise AuthenticationError.
    """
    if (type(envelope) is not bytes or len(envelope) < len(AUTH_MAGIC) + TAG_BYTES + 1
            or len(envelope) > MAX_AUTH_FRAME_BYTES or not envelope.startswith(AUTH_MAGIC)):
        raise AuthenticationError("invalid authenticated frame")
    body, tag = envelope[:-TAG_BYTES], envelope[-TAG_BYTES:]
    inner = body[len(AUTH_MAGIC):]
    try:
        message = decode(inner)
    except ProtocolError as exc:
        raise AuthenticationError("invalid authenticated frame") from exc
    key = keys.get(message.packet.sender_id)
    if type(key) is not bytes or len(key) != 32:
        raise AuthenticationError("invalid authenticated frame")
    expected = hmac.new(key, _DOMAIN + body, hashlib.sha256).digest()
    if not hmac.compare_digest(tag, expected):
        raise AuthenticationError("invalid authenticated frame")
    return message, inner


class AuthenticatedPeerInbox:
    """HMAC verification followed by existing schema/sequence/merge checks.

    Key provisioning, secure storage, restart/session handling and durable
    replay protection are outside this prototype. This object is not thread-safe.
    """

    def __init__(self, node: HiveNode, *, peer_keys: Mapping[str, bytes], schema: int,
                 policy: SelectivePolicy | None = None) -> None:
        if len(peer_keys) > MAX_PEERS:
            raise ProtocolError("too many peer keys")
        for key in peer_keys.values():
            _validate_key(key)
        self._keys = dict(peer_keys)
        self._inbox = PeerInbox(node, allowed_senders=set(self._keys), schema=schema, policy=policy)

    def receive(self, envelope: bytes, *, max_blend: float = 0.35) -> bool:
        """Authenticate first; return False for a stale or policy-rejected frame."""
        _, inner = verify_authenticated(envelope, keys=self._keys)
        return self._inbox.receive(inner, max_blend=max_blend)
