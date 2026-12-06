"""Paired gust/no-column ablation with lookahead set to zero; research only.

For before/after comparisons run this exact script against each source checkout
and its matching native library. No controller, estimator or network sees truth.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from hive.wind import HybridWindInbox
from sim.run_integrated import evaluate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seeds', type=int, default=5)
    args = parser.parse_args()
    original = HybridWindInbox.predict_future
    def no_lookahead(self, position, velocity, tick, horizon=.2):
        return original(self, position, velocity, tick, 0.)
    HybridWindInbox.predict_future = no_lookahead
    try:
        report = evaluate(seeds=list(range(args.seeds)), library=args.library, agents=4, steps=300,
                          scenario='wind', environment='gust', include_hybrid=True, spectral_window=8)
    finally:
        HybridWindInbox.predict_future = original
    report['settings']['ablation_lookahead_horizon_s'] = 0.
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')


if __name__ == '__main__':
    main()
