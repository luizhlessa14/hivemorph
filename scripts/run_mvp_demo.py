"""Run the integrated research simulation and offline telemetry replay."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path

from sim.run_integrated import evaluate
from telemetry.imu_log import convert, replay_core, write_converted
from telemetry.synthetic_imu import generate


def run(output: Path, *, library=None, seeds=2, agents=4, steps=300):
    if not 2 <= seeds <= 20:
        raise ValueError("at least two and at most 20 seeds are required for a session split")
    output.mkdir(parents=True, exist_ok=True)
    seed_list = list(range(seeds))
    simulation = evaluate(seeds=seed_list, library=library, agents=agents, steps=steps, include_spectral=True)
    healthy = evaluate(seeds=seed_list, library=library, agents=agents, steps=steps, scenario="healthy", include_spectral=True)
    degraded = evaluate(seeds=seed_list, library=library, agents=agents, steps=steps,
                        scenario="heterogeneous", loss=.7, max_delay=40, include_spectral=True)
    attacks = {}
    if agents > 1:
        for kind, count in (("extreme", 1), ("inverted", 1),
                            ("oscillatory", min(2, agents-1)), ("oscillatory", agents-1)):
            label = f"attack_{kind}_{count}"
            if label not in attacks:
                attacks[label] = evaluate(seeds=seed_list, library=library, agents=agents, steps=steps,
                                          include_spectral=True, attack_count=count, attack_type=kind)
    traces = generate(output / "synthetic_imu.csv", seeds=seed_list, library=library, agents=agents, steps=steps)
    sessions, quality = convert(output / "synthetic_imu.csv")
    write_converted(output / "world_telemetry.csv", sessions)
    train_ids = [f"flight-{seed_list[0]}"]
    holdout_ids = [f"flight-{seed}" for seed in seed_list[1:]]
    replay = replay_core(sessions, library=library, train_ids=train_ids, holdout_ids=holdout_ids)
    # Independently rerun the same simulation with logging enabled and check
    # that recording did not change any physical or network result.
    for run in simulation["runs"]:
        sid = f"flight-{run['seed']}"
        if asdict(traces[sid]) != run["hive"]:
            raise RuntimeError("logged simulation differs from benchmark")
        expected = traces[sid].final_core_latents[0]
        actual = replay[sid]["final_local_latent"]
        if replay[sid]["invalid"] or any(abs(a-b) > 1e-5 for a, b in zip(actual, expected)):
            raise RuntimeError("offline native replay diverges from logged simulation")
    report = {"warning": "Synthetic research demo only. No hardware or flight control.",
              "simulation": simulation, "scenarios": {"healthy": healthy,
                  "heterogeneous": simulation, "degraded_network": degraded, **attacks}, "telemetry": {"quality": quality, "train_sessions": train_ids,
                  "holdout_sessions": holdout_ids, "core_replay": replay,
                  "note": "Each session is independently replayed with a fresh core; no model is trained across sessions."}}
    (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    lines = ["# HiveMorph integrated MVP demo", "", report["warning"], "",
             f"Seeds: {', '.join(map(str, seed_list))}; agents: {agents}; steps: {steps}.", "",
             "| Scenario | Mode | Trajectory RMSE (m) | Altitude RMSE (m) | Tilt RMSE (°) | Failure rate | Recovery (recovered/total) |",
             "|---|---|---:|---:|---:|---:|---:|"]
    for scenario, result in report["scenarios"].items():
        for mode in ("baseline", "solo", "hive", "spectral"):
            row = result["summary"][mode]
            recovery = row["recovery_mean_s_recovered_only"]
            recovered = "—" if recovery is None else f"{recovery:.3f} s"
            lines.append(f"| {scenario} | {mode} | {row['trajectory_rmse_m']:.6f} | {row['altitude_rmse_m']:.6f} | "
                         f"{row['tilt_rmse_deg']:.6f} | {row['failure_rate']:.1%} | "
                         f"{recovered} ({row['recovered_agents']}/{row['total_agents']}) |")
    lines.extend(["", "## Spectral participation", "",
                  "| Scenario | Complete columns | Ready updates |",
                  "|---|---:|---:|"])
    for scenario, result in report["scenarios"].items():
        lines.append(f"| {scenario} | {sum(r['spectral']['spectral_windows'] for r in result['runs'])} | "
                     f"{sum(r['spectral']['spectral_ready'] for r in result['runs'])} |")
    lines.extend(["", f"Telemetry: {quality['rows_read']} rows; {len(sessions)} independent sessions; "
                  f"{sum(item['invalid'] for item in replay.values())} invalid native updates.",
                  f"Train sessions: {', '.join(train_ids)}; holdout: {', '.join(holdout_ids)}.",
                  "No cross-session model training or holdout performance claim is made.", "",
                  "Attack rows score honest drones only; f denotes the configured sender count, not a proven breakdown point.",
                  "Paired regressions, packet counts, complete spectral columns and quarantine flags are in report.json.",
                  "Recovery and failure use illustrative envelopes; see docs/integrated-pipeline.md. "
                  "No guarantee of safety or absence of negative transfer; native state is diagnostic."])
    (output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("build/mvp-demo"))
    parser.add_argument("--library", type=Path)
    parser.add_argument("--seeds", type=int, default=2)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--steps", type=int, default=300)
    args = parser.parse_args()
    try:
        run(args.output, library=args.library, seeds=args.seeds, agents=args.agents, steps=args.steps)
    except (ValueError, RuntimeError, OSError) as exc:
        parser.exit(1, f"demo failed: {exc}\n")
    print(f"Reports: {args.output / 'report.json'} and {args.output / 'report.md'}")


if __name__ == "__main__":
    main()
