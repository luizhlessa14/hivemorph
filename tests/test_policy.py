"""Selective peer blending is an experimental heuristic, not a safety guard."""
import pytest

from hive.auth import AuthenticatedPeerInbox, encode_authenticated
from hive.consensus import HiveNode, quantize_latent
from hive.policy import SelectivePolicy
from hive.protocol import Message, PeerInbox, encode
from sim.run_benchmark import run_simulation


def test_policy_waits_for_local_observations_and_rejects_disagreement():
    node = HiveNode("local", [0.0, 0.0])
    policy = SelectivePolicy(min_local_updates=2, max_rmse=0.05)
    assert not policy.accepts(node, [0.0, 0.0])
    with pytest.raises(ValueError):
        node.adapt_local([1.0])
    assert node.local_updates == 0
    node.adapt_local([1.0, 1.0])
    node.adapt_local([1.0, 1.0])
    assert node.local_updates == 2
    assert policy.accepts(node, node.latent[:])
    assert not policy.accepts(node, [-1.0, -1.0])
    with pytest.raises(ValueError):
        policy.accepts(node, [float("nan"), 0.0])
    with pytest.raises(ValueError):
        policy.accepts(node, [1.0])


@pytest.mark.parametrize("authenticated", [False, True])
def test_policy_rejections_consume_sequence_not_state(authenticated):
    node = HiveNode("local", [0.0, 0.0])
    policy = SelectivePolicy(min_local_updates=1, max_rmse=0.1)
    key = bytes(range(32))
    if authenticated:
        inbox = AuthenticatedPeerInbox(node, peer_keys={"peer": key}, schema=1, policy=policy)
        wrap = lambda msg: encode_authenticated(msg, key=key)
    else:
        inbox = PeerInbox(node, allowed_senders={"peer"}, schema=1, policy=policy)
        wrap = encode
    msg = Message(1, 1, quantize_latent("peer", [0.0, 0.0], 0.8))
    assert not inbox.receive(wrap(msg))
    assert node.latent == [0.0, 0.0]
    node.adapt_local([0.0, 0.0])
    assert not inbox.receive(wrap(msg))  # Cannot replay a formerly rejected prior.
    msg = Message(1, 2, quantize_latent("peer", [1.0, 1.0], 0.8))
    with pytest.raises(ValueError):
        inbox.receive(wrap(msg), max_blend=-1)
    assert not inbox.receive(wrap(msg))  # valid but too different
    close = Message(1, 3, quantize_latent("peer", [0.05, 0.05], 0.8))
    assert inbox.receive(wrap(close))
    assert node.latent[0] > 0.0
    assert node.local_updates == 1


@pytest.mark.parametrize("kwargs", [
    {"min_local_updates": 0}, {"min_local_updates": True},
    {"max_rmse": -1.0}, {"max_rmse": float("nan")}, {"max_rmse": float("inf")},
])
def test_invalid_policy_parameters(kwargs):
    with pytest.raises(ValueError):
        SelectivePolicy(**kwargs)


def test_mixed_population_reproducible_and_can_expose_negative_transfer():
    opts = {"scenario": "rotor_degradation", "num_agents": 5, "steps": 25, "seed": 42, "population": "mixed"}
    solo = run_simulation(**opts, use_hive=False)
    always = run_simulation(**opts, use_hive=True)
    selective = run_simulation(**opts, use_hive=True, selective=True)
    assert always > solo
    assert selective < always  # A regression case, not a general performance guarantee.
    assert selective == run_simulation(**opts, use_hive=True, selective=True, authenticated=True)
    assert solo == run_simulation(**opts, use_hive=True, selective=True, packet_loss=1.0)
    with pytest.raises(ValueError):
        run_simulation("wind_shear", 5, 10, True, population="invalid")


def test_hive_batch_results_are_paired_and_reproducible():
    from sim.evaluate_hive import evaluate

    options = {"seeds": [2, 3], "agents": 4, "steps": 12, "topology": "ring", "packet_loss": 0.3,
                   "delay_steps": 1, "authenticated": True}
    result = evaluate(**options)
    assert result == evaluate(**options)
    assert {group["population"] for group in result["groups"]} == {"shared", "mixed"}
    for group in result["groups"]:
        assert [row["seed"] for row in group["runs"]] == [2, 3]
        assert 0 <= group["summary"]["selective"]["lower_than_solo_count"] <= 2
    for kwargs in ({"seeds": []}, {"seeds": [1, 1]}, {"seeds": [1], "agents": 65},
                   {"seeds": [1], "steps": 0}, {"seeds": [1], "populations": ("bad",)},
                   {"seeds": [1], "min_local_updates": 0},
                   {"seeds": [1], "max_peer_rmse": float("nan")}):
        with pytest.raises(ValueError):
            evaluate(**kwargs)


def test_hive_batch_cli_json():
    import json
    import subprocess
    import sys

    command = [sys.executable, "-m", "sim.evaluate_hive", "--seeds", "1", "--authenticated"]
    result = subprocess.run(command, text=True, check=True, capture_output=True)
    data = json.loads(result.stdout)
    assert len(data["groups"]) == 2
    assert data["settings"]["authenticated"] is True
    invalid = subprocess.run([sys.executable, "-m", "sim.evaluate_hive", "--seeds", "0"],
                             text=True, capture_output=True, check=False)
    assert invalid.returncode != 0
    assert "--seeds" in invalid.stderr
