"""In-memory prototype of quantized latent adaptation; not a network protocol."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

# Defensive numerical bound for this prototype, not a physical safety limit.
MAX_ABS_VALUE = 1_000_000.0


def _vector(values: list[float], name: str) -> None:
    if not values:
        raise ValueError(f"{name} must not be empty")
    if any(not math.isfinite(v) or abs(v) > MAX_ABS_VALUE for v in values):
        raise ValueError(f"{name} must contain finite values within ±{MAX_ABS_VALUE:g}")


def _unit_interval(value: float, name: str) -> None:
    if not math.isfinite(value) or not 0.0 <= value <= 1.0:
        raise ValueError(f"{name} must be finite and between 0 and 1")


@dataclass
class QuantizedPacket:
    """In-memory int8 representation, without serialization or authentication."""

    sender_id: str
    scale: float
    confidence: float
    payload: tuple[int, ...]


def quantize_latent(sender_id: str, vector: list[float], confidence: float) -> QuantizedPacket:
    """Quantize a finite nonempty vector using a symmetric per-vector scale."""
    if not isinstance(sender_id, str) or not sender_id:
        raise ValueError("sender_id must be a nonempty string")
    _vector(vector, "vector")
    _unit_interval(confidence, "confidence")
    max_abs = max(abs(v) for v in vector)
    scale = max(max_abs / 127.0, 1e-6)
    payload = tuple(max(-127, min(127, round(v / scale))) for v in vector)
    return QuantizedPacket(sender_id, scale, confidence, payload)


def dequantize_latent(packet: QuantizedPacket) -> list[float]:
    """Validate and reconstruct a received packet before using it."""
    if not isinstance(packet.sender_id, str) or not packet.sender_id:
        raise ValueError("sender_id must be a nonempty string")
    _unit_interval(packet.confidence, "confidence")
    if not math.isfinite(packet.scale) or packet.scale <= 0.0:
        raise ValueError("scale must be finite and positive")
    if not packet.payload or any(type(q) is not int or not -127 <= q <= 127 for q in packet.payload):
        raise ValueError("payload must contain integers between -127 and 127")
    values = [q * packet.scale for q in packet.payload]
    _vector(values, "decoded vector")
    return values


@dataclass
class HiveNode:
    """Local state and in-memory blending; no transport or peer authentication."""

    agent_id: str
    latent: list[float]
    confidence: float = 0.2
    learning_rate: float = 0.12
    neighbors: list[str] = field(default_factory=list)
    _local_updates: int = field(default=0, init=False, repr=False)

    @property
    def local_updates(self) -> int:
        """Count successful local observations, not peer merges."""
        return self._local_updates

    def __post_init__(self) -> None:
        if not isinstance(self.agent_id, str) or not self.agent_id:
            raise ValueError("agent_id must be a nonempty string")
        _vector(self.latent, "latent")
        _unit_interval(self.confidence, "confidence")
        _unit_interval(self.learning_rate, "learning_rate")
        self.latent = list(self.latent)

    def adapt_local(self, target_disturbance: list[float]) -> float:
        """Adapt to an observed target; return the pre-update RMSE."""
        _vector(self.latent, "latent")
        _vector(target_disturbance, "target_disturbance")
        _unit_interval(self.learning_rate, "learning_rate")
        if len(target_disturbance) != len(self.latent):
            raise ValueError("target and latent dimensions must match")
        errors = [target - value for target, value in zip(target_disturbance, self.latent)]
        rmse = math.hypot(*errors) / math.sqrt(len(errors))
        updated = [value + self.learning_rate * error for value, error in zip(self.latent, errors)]
        self.latent[:] = updated
        self.confidence = max(0.05, min(1.0, 1.0 / (1.0 + rmse)))
        self._local_updates += 1
        return rmse

    def broadcast(self) -> QuantizedPacket:
        return quantize_latent(self.agent_id, self.latent, self.confidence)

    def merge_peer(self, packet: QuantizedPacket, max_blend: float = 0.35) -> None:
        """Blend a validated peer vector, bounded by max_blend."""
        _unit_interval(max_blend, "max_blend")
        _unit_interval(self.confidence, "confidence")
        _vector(self.latent, "latent")
        peer_vec = dequantize_latent(packet)
        if len(peer_vec) != len(self.latent):
            raise ValueError("peer and latent dimensions must match")
        if packet.sender_id == self.agent_id:
            return
        denom = self.confidence + packet.confidence
        if denom <= 0.0:
            return
        weight = (packet.confidence / denom) * max_blend
        self.latent[:] = [
            (1.0 - weight) * local_v + weight * peer_v
            for local_v, peer_v in zip(self.latent, peer_vec)
        ]
