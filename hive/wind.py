"""Typed environmental-only hive frames for the experimental physical simulator."""
from __future__ import annotations

import math
from collections.abc import Mapping

from hive.auth import AuthenticatedPeerInbox, encode_authenticated, verify_authenticated
from hive.consensus import HiveNode, dequantize_latent, quantize_latent
from hive.protocol import ENVIRONMENT_WIND_SCHEMA, ROBUST_WIND_SCHEMA, Message, ProtocolError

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

# Schema 3 is separate from schema 2: x/y/z wind plus x/y/z validity masks.
# Mask values are quantized along with the wind and validated near 0 or 1.


def encode_masked_wind(sender: str, sequence: int, wind, confidence: float, *, key: bytes, axis_valid) -> bytes:
    _check_wind(wind)
    if len(axis_valid) != 3 or any(type(flag) is not bool for flag in axis_valid):
        raise ProtocolError("axis_valid must contain exactly three booleans")
    # A withheld axis has no value on the wire, only a zero placeholder and a
    # false mask; receivers must never interpret that placeholder as an estimate.
    packet = quantize_latent(sender, [*(v if ok else 0. for v, ok in zip(wind, axis_valid)),
                                      *(float(flag) for flag in axis_valid)], confidence)
    return encode_authenticated(Message(ROBUST_WIND_SCHEMA, sequence, packet), key=key)


class RobustWindInbox:
    """Authenticated latest-per-peer snapshots, TTL and coordinate median fusion.

    Requires two fresh peers per axis and consensus consistency with local state.
    This is an experimental heuristic, not Byzantine consensus or flight safety.
    """
    def __init__(self, node: HiveNode, *, peer_keys: Mapping[str, bytes], ttl_steps=30):
        import statistics
        _check_wind(node.latent)
        if type(ttl_steps) is not int or ttl_steps < 1:
            raise ValueError("ttl_steps must be a positive integer")
        self.node = node
        self._keys = dict(peer_keys)
        self._auth = AuthenticatedPeerInbox(HiveNode(node.agent_id, [0.]*6), peer_keys=self._keys,
                                            schema=ROBUST_WIND_SCHEMA)
        self._latest = {}
        self._ttl = ttl_steps
        self._statistics = statistics
        self.fusion_count = [0, 0, 0]

    def receive(self, frame: bytes, *, now: int) -> bool:
        message, _ = verify_authenticated(frame, keys=self._keys)
        if message.schema != ROBUST_WIND_SCHEMA:
            raise ProtocolError("robust wind schema mismatch")
        values = dequantize_latent(message.packet)
        if len(values) != 6:
            raise ProtocolError("robust wind expects three values and three masks")
        _check_wind(values[:3])
        if any(min(abs(v), abs(v-1.)) > 0.05 for v in values[3:]):
            raise ProtocolError("invalid axis mask")
        if any(mask < .5 and abs(value) > 1e-12 for value, mask in zip(values[:3], values[3:])):
            raise ProtocolError("masked axis must have zero placeholder")
        if type(now) is not int or message.sequence > now:
            raise ProtocolError("invalid future sequence")
        # Replay checked by the existing authenticated protocol, with blending
        # disabled on a private scratch node. Rejected inputs do not change it.
        if not self._auth.receive(frame, max_blend=0.):
            return False
        self._latest[message.packet.sender_id] = (message.sequence, tuple(values[:3]),
                                                   tuple(v > .5 for v in values[3:]))
        return True

    def fuse(self, now: int, *, axis_valid=(True, True, True)):
        """Blend coordinate median only with two fresh peers and local consistency."""
        if type(now) is not int or now < 0:
            raise ValueError("now must be a nonnegative tick")
        self._latest = {sid: sample for sid, sample in self._latest.items() if 0 <= now-sample[0] <= self._ttl}
        if len(axis_valid) != 3 or any(type(flag) is not bool for flag in axis_valid):
            raise ValueError("axis_valid must contain three booleans")
        local = tuple(self.node.latent)
        for axis in range(3):
            if not axis_valid[axis]:
                continue
            # Conservative vertical quorum: any missing/stale or masked peer
            # disables Z fusion. A false healthy flag can still pass this gate.
            if axis == 2 and (len(self._latest) != len(self._keys) or
                              any(not sample[2][2] for sample in self._latest.values())):
                continue
            peers = [v[axis] for _, v, mask in self._latest.values() if mask[axis]]
            if len(peers) < 2:
                continue
            if axis == 2 and any(abs(v-local[axis]) > .02 for v in peers):
                continue
            median = self._statistics.median([local[axis], *peers])
            mad = self._statistics.median(abs(v-median) for v in [local[axis], *peers])
            if abs(local[axis]-median) > max(.15, 3*mad):
                continue
            consistent = [v for v in peers if abs(v-median) <= max(.15, 3*mad)]
            if len(consistent) < 2:
                continue
            consensus = self._statistics.median([local[axis], *consistent])
            delta = .10*(consensus-local[axis])
            self.node.latent[axis] += delta
            if abs(delta) > 1e-12:
                self.fusion_count[axis] += 1
