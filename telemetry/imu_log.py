"""Offline, read-only conversion of explicitly tagged IMU-style CSV logs.

Not a MAVLink parser, flight-stack adapter, or source of actuator commands.
See docs/telemetry.md for synchronization, frame and unit assumptions.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path

from core.binding import CoreModel
from sim.math3d import rotate

GRAVITY = 9.80665
MAX_ROWS = 100_000
MAX_ISSUES = 100
UNITS = {
    "time_unit": "s", "accel_unit": "m/s^2", "gyro_unit": "rad/s",
    "velocity_unit": "m/s", "motor_unit": "normalized_command",
    "body_frame": "FLU", "world_frame": "ENU", "quaternion_frame": "body_to_world_wxyz",
}
RAW_NUMERIC = ("timestamp_s", "accel_body_x", "accel_body_y", "accel_body_z",
               "gyro_body_x", "gyro_body_y", "gyro_body_z", "quat_w", "quat_x", "quat_y", "quat_z",
               "velocity_world_x", "velocity_world_y", "velocity_world_z",
               "motor_0", "motor_1", "motor_2", "motor_3")
RAW_FIELDS = ("session_id", *UNITS, *RAW_NUMERIC)
OUTPUT_FIELDS = ("session_id", "timestamp_s", "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
                 "velocity_x_m_s", "velocity_y_m_s", "velocity_z_m_s",
                 "gyro_body_x_rad_s", "gyro_body_y_rad_s", "gyro_body_z_rad_s",
                 "motor_cmd_0", "motor_cmd_1", "motor_cmd_2", "motor_cmd_3")
_SESSION = re.compile(r"[A-Za-z0-9._-]{1,64}\Z", re.ASCII)


@dataclass(frozen=True)
class ConvertedRow:
    session_id: str
    timestamp_s: float
    accel_world: tuple[float, float, float]
    velocity_world: tuple[float, float, float]
    gyro_body: tuple[float, float, float]
    commands: tuple[float, float, float, float]


class QualityError(ValueError):
    def __init__(self, report):
        self.report = report
        super().__init__(f"telemetry rejected: {report['error_count']} quality error(s)")


def convert(path: str | Path, *, max_gap_s: float = 1.0):
    """Validate all records, returning per-session converted records and quality.

    No interpolation, sorting, or unit guessing. On any error no data is returned;
    QualityError.report includes aggregate counts and a bounded list of details.
    """
    if not math.isfinite(max_gap_s) or not 0.0001 <= max_gap_s <= 1.0:
        raise ValueError("max_gap_s must be between 0.0001 and 1 second")
    sessions = {}
    previous = {}
    issues = []
    counts = {}
    total = 0
    def issue(kind, line, message):
        counts[kind] = counts.get(kind, 0) + 1
        if len(issues) < MAX_ISSUES:
            issues.append({"kind": kind, "line": line, "message": message})
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        header = reader.fieldnames
        if (header is None or len(header) > 64 or len(header) != len(set(header)) or
                any(name not in header for name in RAW_FIELDS)):
            issue("header", 1, "missing, duplicate or excessive CSV columns")
        else:
            for line in reader:
                total += 1
                if total > MAX_ROWS:
                    issue("row_limit", reader.line_num, "sample limit exceeded")
                    break
                if None in line or any(line[name] is None for name in RAW_FIELDS):
                    issue("columns", reader.line_num, "incorrect column count")
                    continue
                sid = line["session_id"]
                if not _SESSION.fullmatch(sid):
                    issue("session", reader.line_num, "invalid session_id")
                    continue
                if any(line[name] != expected for name, expected in UNITS.items()):
                    issue("units_or_frames", reader.line_num, "unsupported or missing units/frames")
                    continue
                try:
                    v = [float(line[name]) for name in RAW_NUMERIC]
                    if not all(math.isfinite(x) for x in v):
                        raise ValueError("non-finite value")
                    t, accel, gyro, q, velocity, motor = v[0], v[1:4], v[4:7], v[7:11], v[11:14], v[14:18]
                    if abs(t) > 1e12 or any(abs(x) > 1000 for x in (*accel, *gyro, *velocity)):
                        raise ValueError("numeric bound exceeded")
                    if any(not 0 <= x <= 1 for x in motor):
                        raise ValueError("actuator commands must be in [0,1]")
                    if abs(sum(x*x for x in q) - 1.0) > 1e-6:
                        raise ValueError("quaternion must be unit length")
                except (ValueError, TypeError, OverflowError) as exc:
                    issue("value", reader.line_num, str(exc))
                    continue
                if sid in previous:
                    dt = t - previous[sid]
                    if dt <= 0:
                        issue("timestamp_order", reader.line_num, f"session {sid}: timestamp must strictly increase")
                    elif dt < 0.0001 or dt > max_gap_s + 1e-12:
                        issue("gap", reader.line_num, f"session {sid}: interval {dt:.9g} s outside [0.0001, {max_gap_s:g}]")
                previous[sid] = t
                world = rotate(q, accel)
                row = ConvertedRow(sid, t, (world[0], world[1], world[2] - GRAVITY),
                                   tuple(velocity), tuple(gyro), tuple(motor))
                sessions.setdefault(sid, []).append(row)
    for sid, rows in sessions.items():
        if len(rows) < 2:
            issue("session_size", 0, f"session {sid} needs at least two samples")
    if total == 0 and not counts:
        issue("empty", 0, "no samples")
    details = {}
    for sid, rows in sorted(sessions.items()):
        intervals = [b.timestamp_s-a.timestamp_s for a, b in itertools.pairwise(rows)]
        details[sid] = {"samples": len(rows), "start_s": rows[0].timestamp_s, "end_s": rows[-1].timestamp_s,
                        "min_interval_s": min(intervals) if intervals else None,
                        "max_interval_s": max(intervals) if intervals else None}
    report = {"accepted": not counts, "rows_read": total, "sessions": {k: len(v) for k, v in sorted(sessions.items())},
              "session_details": details, "max_gap_s": max_gap_s, "error_count": sum(counts.values()), "errors_by_kind": counts,
              "issues": issues, "issues_truncated": sum(counts.values()) > len(issues)}
    if counts:
        raise QualityError(report)
    return sessions, report


def write_converted(path: str | Path, sessions):
    with Path(path).open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(OUTPUT_FIELDS)
        for rows in sessions.values():
            for row in rows:
                writer.writerow((row.session_id, row.timestamp_s, *row.accel_world, *row.velocity_world,
                                 *row.gyro_body, *row.commands))


def replay_core(sessions, *, library=None, train_ids, holdout_ids):
    """Replay each complete session into a fresh native model; no cross-session state.

    Labels partition sessions, not individual rows. This diagnostic replay trains
    no shared model and computes no holdout performance score.
    """
    train, holdout = set(train_ids), set(holdout_ids)
    if not train or not holdout or train & holdout or train | holdout != set(sessions):
        raise ValueError("train and holdout must be nonempty, disjoint and cover all sessions")
    results = {}
    for sid, rows in sessions.items():
        if len(rows) < 2:
            raise ValueError("session requires at least two rows")
        initialized = updated = invalid = 0
        with CoreModel(library) as model:
            for i, row in enumerate(rows):
                # The first timestamp has no preceding sample: use the next
                # interval only for native initialization, which computes no residual.
                dt = rows[1].timestamp_s - rows[0].timestamp_s if i == 0 else row.timestamp_s - rows[i-1].timestamp_s
                status = model.update(row.gyro_body, row.accel_world, row.commands, dt).status
                initialized += status == 0
                updated += status == 1
                invalid += status == -1
            latent, confidence = model.state()
        results[sid] = {"split": "train" if sid in train else "holdout", "samples": len(rows),
                        "initialized": initialized, "updated": updated, "invalid": invalid,
                        "final_local_latent": latent, "confidence": confidence}
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--quality", type=Path, required=True)
    parser.add_argument("--max-gap", type=float, default=1.0)
    args = parser.parse_args()
    if len({args.input.resolve(), args.output.resolve(), args.quality.resolve()}) != 3:
        parser.error("input, output and quality paths must be distinct")
    try:
        sessions, report = convert(args.input, max_gap_s=args.max_gap)
    except QualityError as exc:
        args.quality.write_text(json.dumps(exc.report, indent=2) + "\n", encoding="utf-8")
        parser.exit(1, f"{exc}\n")
    write_converted(args.output, sessions)
    args.quality.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
