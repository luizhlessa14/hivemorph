"""Run the integrated research simulation and offline telemetry replay."""
from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path

from sim.run_integrated import evaluate, simulate
from telemetry.imu_log import convert, replay_core, write_converted
from telemetry.synthetic_imu import generate
from viz.export_html import export_html
from viz.schema import validate_trace


def run(output: Path, *, library=None, seeds=2, agents=4, steps=300, include_hybrid=False, replay_enabled=True):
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
    if include_hybrid:
        # Partial T04 matrix: the current formation has no scouts/followers in
        # column; its gust result must not be presented as that scenario.
        configurations = {
            "healthy": {"scenario": "healthy"},
            "shear": {"scenario": "wind", "environment": "shear"},
            "vortex": {"scenario": "wind", "environment": "vortex"},
            "gust_no_column": {"scenario": "wind", "environment": "gust"},
            "shear_rotor": {"scenario": "rotor_wind", "environment": "shear"},
        }
        if agents > 1:
            configurations["shear_inverted"] = {"scenario": "wind", "environment": "shear",
                                                 "attack_count": 1, "attack_type": "inverted"}
        report["hybrid_scenarios"] = {name: evaluate(seeds=seed_list, library=library, agents=agents,
            steps=steps, include_hybrid=True, spectral_window=8, **options)
            for name, options in configurations.items()}
    if replay_enabled:
        frames = []
        options = {"seed": seed_list[0], "use_hive": True, "library": library, "agents": agents, "steps": steps,
                       "visualization_sink": frames.append}
        if include_hybrid:
            options.update(scenario="wind", environment="shear", aggregation="hybrid", spectral_window=8)
            expected = report["hybrid_scenarios"]["shear"]["runs"][0]["hybrid"]
        else:
            expected = simulation["runs"][0]["hive"]
        actual = asdict(simulate(**options))
        if actual != expected:
            raise RuntimeError("visualization recording changed simulation metrics")
        report["replay_schema_version"] = "1.0"
        report["replay_trace"] = {"format": "hivemorph-replay", "schema_version": "1.0",
                                  "sample_period_s": .04, "source": "hybrid" if include_hybrid else "robust",
                                  "frames": frames}
        validate_trace(report["replay_trace"])
        export_html(report["replay_trace"], output / "replay.html")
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
    lines.extend(["", (f"Telemetry: {quality['rows_read']} rows; {len(sessions)} independent sessions; "
                  f"{sum(item['invalid'] for item in replay.values())} invalid native updates."),
                  f"Train sessions: {', '.join(train_ids)}; holdout: {', '.join(holdout_ids)}.",
                  "No cross-session model training or holdout performance claim is made.", "",
                  "Attack rows score honest drones only; f denotes the configured sender count, not a proven breakdown point.",
                  "Paired regressions, packet counts, complete spectral columns and quarantine flags are in report.json.",
                  ("Recovery and failure use illustrative envelopes; see docs/integrated-pipeline.md. "
                  "No guarantee of safety or absence of negative transfer; native state is diagnostic.")])
    if include_hybrid:
        lines.extend(["", "## Experimental hybrid: partial scenarios", "",
                      "Gust is not a scout/follower column; no isolated-scout attack is simulated.", "",
                      "| Scenario | Mode | Trajectory RMSE (m) | Altitude RMSE (m) | Failure rate |",
                      "|---|---|---:|---:|---:|"])
        for scenario, result in report["hybrid_scenarios"].items():
            for mode in ("baseline", "solo", "hive", "hybrid"):
                row = result["summary"][mode]
                lines.append(f"| {scenario} | {mode} | {row['trajectory_rmse_m']:.6f} | "
                             f"{row['altitude_rmse_m']:.6f} | {row['failure_rate']:.1%} |")
        lines.extend(["", "Partial results; paired regressions and per-receiver suspicions are in report.json.",
                      "No guarantee of zero negative transfer or Byzantine safety."])
    (output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("build/mvp-demo"))
    parser.add_argument("--library", type=Path)
    parser.add_argument("--seeds", type=int, default=2)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--steps", type=int, default=300)
    parser.add_argument("--no-replay", action="store_true", help="skip experimental offline position replay")
    parser.add_argument("--hybrid", action="store_true", help="include the partial spatial-RBF scenario matrix")
    args = parser.parse_args()
    try:
        run(args.output, library=args.library, seeds=args.seeds, agents=args.agents, steps=args.steps,
            include_hybrid=args.hybrid, replay_enabled=not args.no_replay)
    except (ValueError, RuntimeError, OSError) as exc:
        parser.exit(1, f"demo failed: {exc}\n")
    print(f"Reports: {args.output / 'report.json'} and {args.output / 'report.md'}")


if __name__ == "__main__":
    main()
