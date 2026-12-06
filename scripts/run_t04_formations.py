"""Paired experimental gust column and isolated-scout attack (simulation only)."""
from __future__ import annotations

import argparse
import json
import math
import statistics
from dataclasses import asdict
from pathlib import Path

from hive.wind import HybridWindInbox
from sim.run_integrated import simulate


def run_one(seed, mode, formation, library, steps, horizon):
    frames = []
    attack = formation == 'isolated_scout'
    options = {'seed': seed, 'library': library, 'agents': 4, 'steps': steps, 'formation': formation,
                   'scenario': 'wind', 'environment': 'shear' if attack else 'gust',
                   'attack_count': int(attack), 'attack_type': 'extreme', 'spectral_window': 8,
                   'visualization_sink': frames.append}
    options['use_hive'] = mode in ('hive', 'hybrid')
    options['adaptive'] = mode != 'baseline'
    if mode == 'hybrid':
        options['aggregation'] = 'hybrid'
    original = HybridWindInbox.predict_future
    def horizon_override(self, position, velocity, tick, horizon=.2):
        return original(self, position, velocity, tick, requested_horizon)
    requested_horizon = horizon
    HybridWindInbox.predict_future = horizon_override
    try:
        result = asdict(simulate(**options))
    finally:
        HybridWindInbox.predict_future = original
    # These post-run scoring operations alone use visualization ground truth.
    peaks = [0.]*4
    sum_sq = [0.]*4
    n_scored = 0
    for frame in frames:
        if frame['time_s'] < 2.:
            continue
        n_scored += 1
        for i, pos in enumerate(frame['visualization_ground_truth']['positions_m']):
            target = frame['planned_targets_xy'][i]
            error = math.hypot(pos[0]-target[0], pos[1]-target[1])
            peaks[i] = max(peaks[i], error)
            sum_sq[i] += error*error
    result['per_agent_peak_horizontal_error_m'] = peaks
    result['per_agent_horizontal_rmse_m'] = [math.sqrt(x/n_scored) for x in sum_sq]
    if formation == 'translating_column':
        # Audit only, after the run: the controller never receives this center.
        from sim.wind_field import WindField
        center_x = WindField(kind='gust', seed=seed, advection_m_s=(0.,0.,0.)).center(0.)[0]
        crossings = [next((f['time_s'] for f in frames if f['time_s'] >= 2. and
                           f['visualization_ground_truth']['positions_m'][i][0] >= center_x), None)
                     for i in range(4)]
        result['center_crossing_s'] = crossings
        result['scout_anchor_between_crossings'] = bool(crossings[0] is not None and crossings[1] is not None and any(
            crossings[0] <= f['time_s'] < crossings[1] and
            any(d and crossings[0]+.04 <= d['processed_time_s'] < crossings[1] and
                d['anchors'] > 0 and d['gamma'][0] > 0 for d in f['hybrid_diagnostics'])
            for f in frames))
    # Only the measured graph diagnostics (not truth) are used for this audit.
    result['scout_cap_observed'] = any(
        d and d['pending_scout'][0] and 0 < d['gamma'][0] <= .35
        for frame in frames for d in frame['hybrid_diagnostics'])
    result['scout_cap_violation_observed'] = any(
        d and d['pending_scout'][0] and d['gamma'][0] > .35
        for frame in frames for d in frame['hybrid_diagnostics'])
    # Peer-reported synchronized positions, not plant truth. A positive core
    # degree shows a neighbor existed in that receiver's processed column.
    result['scout_suspicious_with_neighbor'] = [any(
        (d := frame['hybrid_diagnostics'][receiver]) and d['degree'][0] > 0 and d['suspicious'][0]
        for frame in frames) for receiver in (1,2,3)]
    return result


def run(library, seeds=5, steps=400, formations=('column', 'isolated_scout'), horizon=.2):
    all_results = {}
    for formation in formations:
        runs = []
        for seed in range(seeds):
            modes = {mode: run_one(seed, mode, formation, library, steps, horizon)
                     for mode in ('baseline','solo','hive','hybrid')}
            modes['hybrid_no_lookahead'] = run_one(seed, 'hybrid', formation, library, steps, 0.)
            runs.append({'seed': seed, **modes})
        all_results[formation] = {
            'runs': runs,
            'follower_peak_mean_m': {mode: statistics.mean(
                run[mode]['per_agent_peak_horizontal_error_m'][i] for run in runs for i in (1,2,3))
                for mode in ('baseline','solo','hive','hybrid','hybrid_no_lookahead')},
            'follower_rmse_mean_m': {mode: statistics.mean(
                run[mode]['per_agent_horizontal_rmse_m'][i] for run in runs for i in (1,2,3))
                for mode in ('baseline','solo','hive','hybrid','hybrid_no_lookahead')},
        }
    return {'warning': 'Simplified simulation, public keys; no flight or security guarantee.',
            'settings': {'seeds': list(range(seeds)), 'steps': steps, 'dt': .02, 'loss': .2,
                         'max_delay': 12, 'send_interval': 5, 'window': 8, 'horizon_s': horizon,
                         'comparison_horizon_s': 0.}, 'formations': all_results}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seeds',type=int,default=5)
    parser.add_argument('--steps',type=int,default=400)
    parser.add_argument('--formation', choices=('column', 'isolated_scout', 'translating_column'))
    parser.add_argument('--horizon', type=float, default=.2)
    args=parser.parse_args()
    if not 0. <= args.horizon <= 1.:
        parser.error('horizon must be between zero and one second')
    result=run(args.library,args.seeds,args.steps, (args.formation,) if args.formation else ('column', 'isolated_scout'), args.horizon)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8')


if __name__ == '__main__':
    main()
