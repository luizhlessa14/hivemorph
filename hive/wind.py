"""Typed environmental-only hive frames for the experimental physical simulator."""
from __future__ import annotations

import math
from collections.abc import Mapping

from hive.auth import AuthenticatedPeerInbox, encode_authenticated, verify_authenticated
from hive.consensus import HiveNode, QuantizedPacket, dequantize_latent, quantize_latent
from hive.protocol import ENVIRONMENT_WIND_SCHEMA, HYBRID_RESIDUAL_SCHEMA, ROBUST_WIND_SCHEMA, SPECTRAL_RESIDUAL_SCHEMA, Message, ProtocolError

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


def encode_spectral_residual(sender, sequence, residual, confidence, *, key):
    """Raw modeled force residuals, which may include faults and sensor errors."""
    _check_wind(residual)
    packet = quantize_latent(sender, list(residual), confidence)
    return encode_authenticated(Message(SPECTRAL_RESIDUAL_SCHEMA, sequence, packet), key=key)


class SpectralWindInbox:
    """Strictly matched authenticated peer samples; no imputation of missing data.

    This experimental synchronized-tick adapter is not a real transport. Each
    complete column contains one observation for every configured peer and self.
    Missing, stale and masked samples are never substituted with zeros.
    """
    def __init__(self, node: HiveNode, *, peer_keys: Mapping[str, bytes], own_key: bytes,
                 sigma, library=None, window=16, ttl_steps=60):
        from core.binding import SpectralFilter
        self.node = node
        self.keys = dict(peer_keys)
        self.own_key = own_key
        self.names = tuple(sorted([node.agent_id, *self.keys]))
        self.index = self.names.index(node.agent_id)
        self.filter = SpectralFilter(len(self.names), window, sigma, library=library)
        self._auth = AuthenticatedPeerInbox(HiveNode(node.agent_id, [0.]*3), peer_keys=self.keys,
                                            schema=SPECTRAL_RESIDUAL_SCHEMA)
        self.pending = {}
        self.last_processed = -1
        self.ttl = ttl_steps
        self.updates = 0
        self.ready = 0
        self.last_result = None
        self.ever_quarantined = [False] * len(self.names)
        self.fusion_count = [0, 0, 0]

    def close(self):
        self.filter.close()

    def add_local(self, frame, now):
        message, _ = verify_authenticated(frame, keys={self.node.agent_id: self.own_key})
        if message.schema != SPECTRAL_RESIDUAL_SCHEMA or message.sequence != now:
            raise ProtocolError('invalid local spectral frame')
        values = dequantize_latent(message.packet)
        _check_wind(values)
        self.pending.setdefault(message.sequence, {})[self.node.agent_id] = values

    def receive(self, frame, *, now):
        message, _ = verify_authenticated(frame, keys=self.keys)
        if message.schema != SPECTRAL_RESIDUAL_SCHEMA or message.sequence > now:
            raise ProtocolError('invalid spectral schema or timestamp')
        values = dequantize_latent(message.packet)
        _check_wind(values)
        if not self._auth.receive(frame, max_blend=0.):
            return False
        if message.sequence <= self.last_processed or now-message.sequence > self.ttl:
            return False
        self.pending.setdefault(message.sequence, {})[message.packet.sender_id] = values
        return True

    def fuse(self, now, *, axis_valid=(True, True, True)):
        self.pending = {seq: values for seq, values in self.pending.items()
                        if self.last_processed < seq and now-seq <= self.ttl}
        for seq in sorted(self.pending):
            column = self.pending[seq]
            if any(name not in column for name in self.names):
                continue
            out = self.filter.update([column[name] for name in self.names])
            self.last_processed = seq
            self.last_result = out
            self.updates += 1
            if out.status != 1:
                continue
            self.ready += 1
            self.ever_quarantined = [old or bool(new) for old, new in zip(self.ever_quarantined, out.quarantined)]
            for a in range(3):
                if not axis_valid[a] or (a == 2 and out.local_fault[self.index] >= .5):
                    continue
                delta = .10*(out.wind[a]-self.node.latent[a])
                self.node.latent[a] += delta
                if abs(delta) > 1e-12:
                    self.fusion_count[a] += 1
        self.pending = {seq: v for seq, v in self.pending.items() if seq > self.last_processed}


def encode_hybrid_sample(sender, sequence, position, residual, fault_suspected, confidence, *, key):
    """Authenticated measured position + residual; fault is an untrusted peer claim."""
    if (len(position) != 3 or any(not math.isfinite(v) or abs(v) > 10 for v in position)
            or type(fault_suspected) is not bool):
        raise ProtocolError('invalid hybrid observed position or fault flag')
    _check_wind(residual)
    # A fault-masked Z is an invalid placeholder, never an environmental value.
    shared_residual = (residual[0], residual[1], 0. if fault_suspected else residual[2])
    packet = quantize_latent(sender, [*position, *shared_residual], confidence)
    # The last int8 is a literal flag, not a scaled physical quantity.
    packet = QuantizedPacket(packet.sender_id, packet.scale, packet.confidence,
                             (*packet.payload, int(fault_suspected)))
    return encode_authenticated(Message(HYBRID_RESIDUAL_SCHEMA, sequence, packet), key=key)


def _decode_hybrid_sample(message):
    if message.schema != HYBRID_RESIDUAL_SCHEMA or len(message.packet.payload) != 7:
        raise ProtocolError('hybrid sample schema mismatch')
    flag = message.packet.payload[6]
    if flag not in (0, 1):
        raise ProtocolError('invalid hybrid fault flag')
    values = dequantize_latent(message.packet)
    # A half quantization step of error is admissible at the physical bounds.
    tolerance = message.packet.scale/2 + 1e-12
    if (message.packet.scale > 10/127 + 1e-6 or
            any(abs(v) > 10+tolerance for v in values[:3]) or
            any(abs(v) > WIND_LIMIT+tolerance for v in values[3:6])):
        raise ProtocolError('hybrid sample out of range')
    return tuple(values[:3]), tuple(values[3:6]), bool(flag)


class HybridWindInbox:
    """Synchronize authenticated observed batches; experimental, in-memory only."""
    def __init__(self, node, *, peer_keys, own_key, sigma, library=None, window=16, dt=.02, ttl_steps=60):
        from core.binding import SpatialRbfFilter
        if not math.isfinite(dt) or dt <= 0 or type(ttl_steps) is not int or ttl_steps < 1:
            raise ValueError('invalid hybrid clock configuration')
        self.node, self.keys, self.own_key, self.dt, self.ttl = node, dict(peer_keys), own_key, dt, ttl_steps
        self.names = tuple(sorted([node.agent_id, *self.keys]))
        self.index = self.names.index(node.agent_id)
        self.filter = SpatialRbfFilter(len(self.names), window, sigma, library=library, masked=True)
        self._auth = AuthenticatedPeerInbox(HiveNode(node.agent_id, [0.]*7), peer_keys=self.keys,
                                             schema=HYBRID_RESIDUAL_SCHEMA)
        self.pending = {}
        self.last_processed = -1
        self.last_result = None
        self.ever_suspicious = [False] * len(self.names)
        self.updates = self.ready = self.prediction_count = 0
        self.fusion_count = [0, 0, 0]

    def close(self):
        self.filter.close()

    def add_local(self, frame, now):
        message, _ = verify_authenticated(frame, keys={self.node.agent_id: self.own_key})
        if message.sequence != now:
            raise ProtocolError('invalid local hybrid time')
        sample = _decode_hybrid_sample(message)
        self.pending.setdefault(message.sequence, {})[self.node.agent_id] = sample

    def receive(self, frame, *, now):
        message, _ = verify_authenticated(frame, keys=self.keys)
        if type(now) is not int or message.sequence > now:
            raise ProtocolError('invalid hybrid timestamp')
        sample = _decode_hybrid_sample(message)
        if not self._auth.receive(frame, max_blend=0.):
            return False
        if message.sequence <= self.last_processed or now-message.sequence > self.ttl:
            return False
        self.pending.setdefault(message.sequence, {})[message.packet.sender_id] = sample
        return True

    def fuse(self, now, *, axis_valid=(True, True, True)):
        self.pending = {seq: col for seq, col in self.pending.items()
                        if self.last_processed < seq and 0 <= now-seq <= self.ttl}
        for seq in sorted(self.pending):
            column = self.pending[seq]
            if any(name not in column for name in self.names):
                continue
            samples = [column[name] for name in self.names]
            self.last_result = self.filter.update([x[0] for x in samples], [x[1] for x in samples],
                                                  [x[2] for x in samples], seq*self.dt)
            self.last_processed = seq
            self.updates += 1
            self.ready += self.last_result.status == 1
            if self.last_result.status == 1:
                self.ever_suspicious = [old or bool(new) for old, new in
                                        zip(self.ever_suspicious, self.last_result.suspicious)]
        self.pending = {seq: col for seq, col in self.pending.items() if seq > self.last_processed}

    def correction(self, forecast, *, axis_valid=(True, True, True), k_snr_xy=1.8, k_snr_z=2.5):
        """Soft residual feedforward, not a calibrated or flight-safe controller.

        A fresh, uncapped peer anchor with posterior variance below the prior
        can retain a stable field after its spectral innovation returns to bulk.
        Z additionally requires an explicitly smooth above-edge spatial mode and
        a reliable local actuator hypothesis; callers supply local axis_valid.
        """
        result = self.last_result
        if result is None or result.status != 1:
            return (0., 0., 0.)
        correction = []
        for axis in range(3):
            recent = forecast.recent_validated_axis[axis] > 0 and forecast.variance[axis] < 1. - 1e-12
            eligible = (axis_valid[axis] and forecast.used_axis[axis] > 0 and
                        (result.largest[axis] > result.critical[axis] or recent))
            if axis == 2:
                eligible = eligible and not result.local_fault[self.index] and 1 in result.regime[2]
            if not eligible:
                correction.append(0.)
                continue
            mean, std = forecast.mean[axis], math.sqrt(forecast.variance[axis])
            k = k_snr_z if axis == 2 else k_snr_xy
            w_ff = mean * max(0., 1. - k*std/(abs(mean)+1e-12))
            correction.append(max(-.2, min(.2, .10*w_ff/(1.+forecast.variance[axis]))))
        return tuple(correction)

    def predict_future(self, position, velocity, tick, horizon=.2):
        """LODO forecast from measured navigation only; caller bounds correction."""
        if (self.last_result is None or self.last_result.status != 1 or
                not math.isfinite(horizon) or not 0 <= horizon <= 1 or
                len(position) != 3 or len(velocity) != 3):
            return None
        future = tuple(position[i] + horizon*velocity[i] for i in range(3))
        try:
            return self.filter.predict(self.index, future, tick*self.dt+horizon)
        except ValueError:
            return None  # invalid or out-of-bounds navigation: local fallback
