"""Unit tests for HiveMorph quantized latent consensus and fault-injection benchmark."""

from hive.consensus import HiveNode, dequantize_latent, quantize_latent
from sim.run_benchmark import SCENARIOS, run_simulation


def test_quantize_dequantize_roundtrip() -> None:
    original = [0.35, -0.20, 0.0, 0.50, -0.45, 0.12, -0.08, 0.25]
    packet = quantize_latent("uav-0", original, confidence=0.85)
    reconstructed = dequantize_latent(packet)

    assert packet.sender_id == "uav-0"
    assert 0.0 <= packet.confidence <= 1.0
    assert all(-127 <= q <= 127 for q in packet.payload)
    for orig, rec in zip(original, reconstructed):
        assert abs(orig - rec) < 0.01


def test_quantize_zero_vector() -> None:
    packet = quantize_latent("uav-zero", [0.0, 0.0, 0.0, 0.0], confidence=0.5)
    assert packet.payload == (0, 0, 0, 0)
    assert dequantize_latent(packet) == [0.0, 0.0, 0.0, 0.0]


def test_local_adaptation_reduces_error() -> None:
    target = [0.4, -0.3, 0.2, -0.1]
    node = HiveNode(agent_id="uav-0", latent=[0.0, 0.0, 0.0, 0.0])

    first_err = node.adapt_local(target)
    last_err = first_err
    for _ in range(15):
        last_err = node.adapt_local(target)

    assert last_err < first_err
    assert node.confidence > 0.5


def test_merge_peer_ignores_self_and_blends_peer() -> None:
    node_a = HiveNode(agent_id="uav-a", latent=[0.0, 0.0], confidence=0.2)
    node_b = HiveNode(agent_id="uav-b", latent=[1.0, -1.0], confidence=0.8)

    node_a.merge_peer(node_a.broadcast())
    assert node_a.latent == [0.0, 0.0]

    node_a.merge_peer(node_b.broadcast())
    assert node_a.latent[0] > 0.0
    assert node_a.latent[1] < 0.0


def test_hive_outperforms_solo_across_scenarios() -> None:
    for scenario in SCENARIOS:
        solo_rmse = run_simulation(scenario, num_agents=5, steps=25, use_hive=False)
        hive_rmse = run_simulation(scenario, num_agents=5, steps=25, use_hive=True)
        assert hive_rmse < solo_rmse
