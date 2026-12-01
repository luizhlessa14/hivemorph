"""Decentralized confidence-weighted consensus for HiveMorph swarm agents."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class QuantizedPacket:
    """Compact int8 representation of a UAV latent adaptation vector."""

    sender_id: str
    scale: float
    confidence: float
    payload: tuple[int, ...]


def quantize_latent(
    sender_id: str,
    vector: list[float],
    confidence: float,
) -> QuantizedPacket:
    """Compress float latent state to symmetric int8 values for low-bandwidth links."""
    max_abs = max((abs(v) for v in vector), default=0.0)
    scale = max(max_abs / 127.0, 1e-6)
    payload = tuple(max(-127, min(127, round(v / scale))) for v in vector)
    return QuantizedPacket(
        sender_id=sender_id,
        scale=scale,
        confidence=max(0.0, min(1.0, confidence)),
        payload=payload,
    )


def dequantize_latent(packet: QuantizedPacket) -> list[float]:
    """Reconstruct float latent vector from a quantized packet."""
    return [q * packet.scale for q in packet.payload]


@dataclass
class HiveNode:
    """Single UAV participating in peer-to-peer latent state gossip."""

    agent_id: str
    latent: list[float]
    confidence: float = 0.2
    learning_rate: float = 0.12
    neighbors: list[str] = field(default_factory=list)

    def adapt_local(self, target_disturbance: list[float]) -> float:
        """Update local self-model from observed dynamics residual."""
        sq_err = 0.0
        for i, target in enumerate(target_disturbance):
            err = target - self.latent[i]
            self.latent[i] += self.learning_rate * err
            sq_err += err * err
        rmse = (sq_err / len(self.latent)) ** 0.5
        self.confidence = max(0.05, min(1.0, 1.0 / (1.0 + rmse)))
        return rmse

    def broadcast(self) -> QuantizedPacket:
        return quantize_latent(self.agent_id, self.latent, self.confidence)

    def merge_peer(self, packet: QuantizedPacket, max_blend: float = 0.35) -> None:
        """Merge an incoming peer adaptation prior weighted by relative confidence."""
        if packet.sender_id == self.agent_id:
            return
        peer_vec = dequantize_latent(packet)
        denom = self.confidence + packet.confidence
        if denom <= 0.0:
            return
        weight = min(max_blend, (packet.confidence / denom) * max_blend)
        self.latent = [
            (1.0 - weight) * local_v + weight * peer_v
            for local_v, peer_v in zip(self.latent, peer_vec)
        ]
