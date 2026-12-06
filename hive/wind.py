"""Typed environmental-only hive frames for the experimental physical simulator."""
from __future__ import annotations

import math
from collections.abc import Mapping

from hive.auth import AuthenticatedPeerInbox, encode_authenticated, verify_authenticated
from hive.consensus import HiveNode, dequantize_latent, quantize_latent
from hive.protocol import ENVIRONMENT_WIND_SCHEMA, Message, ProtocolError

WIND_LIMIT = 5.0  # m/s², numerical protocol bound, not a flight-safety limit.


def _check_wind(values) -> None:
    if len(values) != 3 or any(not math.isfinite(v) or abs(v) > WIND_LIMIT for v in values):
        raise ProtocolError("wind must be three finite world-frame accelerations within ±5 m/s²")


def encode_wind(sender: str, sequence: int, wind, confidence: float, *, key: bytes) -> bytes:
    _check_wind(wind)
    packet = quantize_latent(sender, list(wind), confidence)
    return encode_authenticated(Message(ENVIRONMENT_WIND_SCHEMA, sequence, packet), key=key)


class WindInbox:
    """Authenticate and enforce wind semantics before blending any state."""
    def __init__(self, node: HiveNode, *, peer_keys: Mapping[str, bytes]):
        _check_wind(node.latent)
        self._keys = dict(peer_keys)
        self._inbox = AuthenticatedPeerInbox(node, peer_keys=self._keys, schema=ENVIRONMENT_WIND_SCHEMA)

    def receive(self, frame: bytes) -> bool:
        message, _ = verify_authenticated(frame, keys=self._keys)
        if message.schema != ENVIRONMENT_WIND_SCHEMA:
            raise ProtocolError("wind schema mismatch")
        _check_wind(dequantize_latent(message.packet))
        return self._inbox.receive(frame)
