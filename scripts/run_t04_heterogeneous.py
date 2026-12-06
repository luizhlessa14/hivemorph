"""Paired heterogeneous-rotor and shear-wind simulation (research only)."""
import argparse
import json
from pathlib import Path

from sim.run_integrated import evaluate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seeds', type=int, default=5)
    args = parser.parse_args()
    result = evaluate(seeds=list(range(args.seeds)), library=args.library, agents=4, steps=300,
                      scenario='heterogeneous', environment='shear', include_hybrid=True,
                      spectral_window=8)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n', encoding='utf-8')


if __name__ == '__main__':
    main()
