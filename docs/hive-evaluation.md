# Synthetic hive transfer experiment

This experiment compares peer-sharing strategies in an **eight-dimensional synthetic vector model**, not a physical swarm, real network, or safe aircraft controller. It tests a specific negative-transfer hypothesis: agents may be harmed by incorporating another agent's state when their underlying disturbances differ.

## Populations and policies

- `shared`: every agent ultimately observes the same base vector.
- `mixed`: even-indexed agents ultimately observe the base vector and odd-indexed agents its sign-flipped vector. This is a deliberately simple way to exercise incompatibility, not a model of a real fault.
- Both populations use staggered onset: agent `i` starts observing its assigned target at step `i * 4`; before then its target is zero. Each local observation adds independent Gaussian noise. The same seed gives the same local observations to the solo and peer-sharing variants. The link has a separate random stream.
- `solo` does not share; `always` merges any valid peer frame; `selective` uses the experimental `SelectivePolicy`.

The selective policy accepts a candidate only if the receiving node has performed at least `min_local_updates` successful local adaptations and the RMSE between its current latent vector and the dequantized peer vector is at most `max_peer_rmse`. Defaults are 3 and 0.15. Only local adaptations count; peer merges do not. A valid but rejected message consumes its sequence number so it cannot be replayed later if the local state changes. Invalid frames do not consume sequence numbers. `receive` returns `False` for both rejection and stale frames.

The acceptance rule assumes all vector dimensions have meaningful, comparable scales. It does not know whether a state reflects a common wind disturbance, a vehicle-specific fault, a malicious sender, a stale observation, or noise. Similar harmful vectors can pass, and useful but different priors can be blocked. There is no guarantee of improvement or stability. In particular, waiting for local evidence and filtering can eliminate benefits of early sharing.

## Reproduce paired results

```sh
python -m sim.evaluate_hive --seeds 5 --populations shared mixed > hive-results.json
python -m sim.run_benchmark --population mixed --selective --authenticated
```

Batch JSON contains every seed's final mean per-agent RMSE, mean and population standard deviation by strategy and population, and the number of runs with lower RMSE than solo. Paired comparisons use the same seeds, topology, loss, delay and observations. The tool caps its work budget; use smaller runs when exploring. `--authenticated` uses deterministic **public** simulation keys, not actual network security.

For example, at the default settings over seeds 0–4, the shared-target mean RMSE was approximately 0.0360 solo, 0.0126 with unrestricted sharing, and 0.0545 with selective sharing. In the mixed-target case it was approximately 0.0365 solo, 0.2234 unrestricted, and 0.0435 selective. Here selective filtering reduced negative transfer relative to unrestricted sharing in the mixed case, but was worse than solo in both populations and blocked much of the shared-case benefit. These numbers are illustrative of this model and these seeds, not evidence of general effectiveness.

Remaining work includes per-dimension semantics, uncertainty, changing disturbances, sensor and network failures, time-varying topologies, and comparisons to other calibrated strategies. Any physical system needs separate model, robustness, security and safety validation.
