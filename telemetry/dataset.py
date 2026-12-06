"""Bounded CSV ingestion for aligned, gravity-corrected vertical telemetry."""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path

MAX_SAMPLES = 100_000
FIELDS = ("timestamp_s", "accel_z_m_s2", "velocity_z_m_s", "motor_0", "motor_1", "motor_2", "motor_3")


@dataclass(frozen=True)
class TelemetryRow:
    timestamp_s: float
    accel_z_m_s2: float
    velocity_z_m_s: float
    motor_state: tuple[float, float, float, float]


def validate_row(row: TelemetryRow, *, previous_timestamp: float | None = None) -> None:
    """Validate values and temporal ordering; permits arbitrary clock origin."""
    values = (row.timestamp_s, row.accel_z_m_s2, row.velocity_z_m_s, *row.motor_state)
    if len(row.motor_state) != 4 or not all(math.isfinite(x) for x in values):
        raise ValueError("all values must be finite and exactly four motor states are required")
    if abs(row.timestamp_s) > 1e12:
        raise ValueError("timestamp magnitude exceeds supported range")
    if abs(row.accel_z_m_s2) > 1000 or abs(row.velocity_z_m_s) > 1000:
        raise ValueError("acceleration and velocity magnitudes must not exceed 1000")
    if any(not 0 <= m <= 1 for m in row.motor_state):
        raise ValueError("motor states must be in [0, 1]")
    if previous_timestamp is not None:
        dt = row.timestamp_s - previous_timestamp
        if not 0 < dt <= 1:
            raise ValueError("timestamps must increase strictly with gaps no greater than 1 s")


def load_csv(path: str | Path) -> list[TelemetryRow]:
    """Read at most MAX_SAMPLES; reject malformed, missing or duplicate columns."""
    rows: list[TelemetryRow] = []
    with Path(path).open("r", encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        header = reader.fieldnames
        if (header is None or len(header) > 64 or len(header) != len(set(header))
                or any(name not in header for name in FIELDS)):
            raise ValueError("CSV must have unique columns: " + ", ".join(FIELDS))
        for line in reader:
            if len(rows) >= MAX_SAMPLES:
                raise ValueError(f"CSV exceeds {MAX_SAMPLES} samples")
            try:
                if None in line or any(line[name] is None for name in FIELDS):
                    raise ValueError("invalid column count")
                vals = [float(line[name]) for name in FIELDS]
                row = TelemetryRow(vals[0], vals[1], vals[2], (vals[3], vals[4], vals[5], vals[6]))
                validate_row(row, previous_timestamp=rows[-1].timestamp_s if rows else None)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"CSV line {reader.line_num}: {exc}") from exc
            rows.append(row)
    if len(rows) < 3:
        raise ValueError("CSV must contain at least three samples")
    return rows
