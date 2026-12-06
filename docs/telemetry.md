# Offline vertical telemetry evaluation

This is an **offline research pipeline**, not live flight ingestion or a validated flight estimator. It never connects to hardware or issues control commands. It evaluates measured residual prediction, not aircraft stability or flight safety.

## CSV contract

UTF-8 CSV must have these unique column names (additional columns are ignored):

| Column | Meaning |
| --- | --- |
| `timestamp_s` | Monotonic sample time in seconds; arbitrary clock origin |
| `accel_z_m_s2` | Measured vertical **world-frame kinematic acceleration**, positive upward, gravity removed, in m/s² |
| `velocity_z_m_s` | Synchronized vertical world-frame velocity, positive upward, in m/s |
| `motor_0` … `motor_3` | Synchronized normalized actual motor/thrust states in [0, 1] under the assumed linear thrust model |

Raw IMU specific force is **not** this acceleration: obtaining world-frame kinematic acceleration requires correct orientation, gravity compensation, units, calibration and synchronization. Motor commands, RPM and PWM are not automatically equivalent to the required motor states. The IMU-style converter below requires an explicitly normalized CSV export and does not provide actual motor state; do not assume arbitrary logs meet this contract.

Values must be finite; acceleration and velocity magnitudes must not exceed 1000, timestamp magnitude must not exceed 10¹², and timestamps must strictly increase with gaps at most one second. These are input guardrails, not physical or safety limits. There must be 3–100,000 samples and no duplicate column names. Gap handling is rejection, not interpolation or recovery. Validate dataset origin, frame transformations, sensor delays and calibration independently.

## Reproducible synthetic example

```sh
python -m telemetry.from_sim sample.csv --fault-time 1 --noise 0
python -m telemetry.evaluate sample.csv --train-fraction 0.7
```

The export uses a single selected simulation mode, baseline by default. Each row's timestamp is the end of the simulated integration step. Its velocity is the pre-step value and motor states are the states used when the step's acceleration is calculated. This preserves the simulator's particular alignment, not a general real sensor timestamp guarantee. Exported telemetry is synthetic, not real data. See [the vertical model](vertical-model.md) for its limitations.

## Evaluation protocol

For each row, the nominal model computes `a_nominal = (Tmax * sum(motors) - mass * g - drag * velocity) / mass`. The observed residual is measured acceleration minus `a_nominal`, so it includes sensor error and model mismatch. CLI parameters specify the **assumed**, not necessarily true, vehicle parameters. A nominal zero-residual predictor is the baseline.

The first `floor(N * train_fraction)` rows form a chronological training prefix. The neural predictor starts with zero output and trains sequentially on this prefix; the first row is not used for an update because its preceding interval is unknown. Training targets are clipped to ±5 m/s² and gradient/parameter bounds apply. On the remaining suffix, weights are frozen: holdout labels are never used to update the model. The report contains sample counts, number of clipped training targets, holdout timestamps, and per-sample RMSE/MAE against **unclipped measured residuals** for both baseline and neural predictions.

The features use the motor state and velocity aligned to the same measured interval. This is a retrospective prediction evaluation, not proof of causal forecasting or a controller suitable for real time. A chronological split within one run can still share conditions and autocorrelation between training and holdout. The score may improve simply by learning a persistent sensor bias or a simulator artifact. It does not prove physical rotor identification or generalization to other flights, airframes or fault types. For credible assessment, predefine experiments and evaluate on separate sessions and vehicles, including no-fault, bias, mismatch and changing conditions.

## IMU-style 3D offline converter

The new `telemetry.imu_log` is a **CSV adapter for an explicitly documented IMU/MAVLink-style export**, not a MAVLink binary/ULog parser, autopilot adapter, or live subscriber. It reads files only and never emits actuator commands to a vehicle. A real log must first be decoded, synchronized and calibrated to the contract below by a separately validated tool. The converter does not guess, resample, calibrate, interpolate or convert units or frames other than the stated quaternion rotation and gravity compensation.

Required, unique CSV fields (extras are ignored):

- `session_id`: unique flight/session identifier matching `[A-Za-z0-9._-]{1,64}`. Samples may be interleaved between sessions; timestamps must strictly increase **within each session**. The source is responsible for assigning distinct IDs to distinct flights and not combining multiple vehicles under the same ID. An ID is not independently verified as a physical flight.
- The following exact per-row tags: `time_unit=s`, `accel_unit=m/s^2`, `gyro_unit=rad/s`, `velocity_unit=m/s`, `motor_unit=normalized_command`, `body_frame=FLU`, `world_frame=ENU`, `quaternion_frame=body_to_world_wxyz`. Unsupported or missing tags, including MAVLink's common FRD/NED conventions, are rejected rather than silently misinterpreted.
- `timestamp_s`; `accel_body_x/y/z` (specific force, m/s², body FLU); `gyro_body_x/y/z` (rad/s, body FLU); `quat_w/x/y/z` (unit quaternion, body FLU → world ENU); `velocity_world_x/y/z` (m/s ENU); `motor_0` … `motor_3` (normalized **commands**, not actual motor speeds).

The measured world-frame kinematic acceleration is `rotate(q_body_to_world, specific_force_body) - (0,0,9.80665)` m/s², with world +z upward. The output CSV names acceleration `accel_x_m_s2`, `accel_y_m_s2`, `accel_z_m_s2` and velocity `velocity_x_m_s`, `velocity_y_m_s`, `velocity_z_m_s`, plus body gyro and `motor_cmd_0` … `motor_cmd_3`. The vertical acceleration and velocity use the same convention as the original contract above. **Commands are not motor states:** the converter intentionally does not label them `motor_0` … `motor_3` in the output, and its output cannot be passed directly to the legacy `telemetry.evaluate`, which requires actual motor states under a different plant model. The C++ legacy model accepts commands as inputs, but is not physically calibrated.

Validation rejects malformed columns, non-finite or bounded-out values, non-unit attitude, commands outside [0,1], fewer than two samples per session, reversed/duplicate timestamps and intervals outside `[0.0001, max_gap]` s. Default `max_gap` is 1 s (the upper bound accepted by the native core). `--max-gap` can impose a tighter known cadence; no inferred cadence or hidden gap filling is used. Arbitrarily signed clock origins up to 10¹² s are accepted. Detection cannot verify that reported units, clock domain, axes, attitudes or sensor calibration are truthful. Maximum 100,000 rows; the quality report counts all detected errors and includes up to 100 details and per-session counts/time spans/interval extrema. On validation error no converted file is written; an existing output file is left untouched, so callers must check the exit code and quality report, not merely file existence.

```sh
python -m telemetry.synthetic_imu build/imu.csv --library build/libhivemorph_c_api.so --seeds 2
python -m telemetry.imu_log build/imu.csv build/world.csv --quality build/quality.json --max-gap 0.1
python -m scripts.run_mvp_demo --library build/libhivemorph_c_api.so --output build/mvp-demo --seeds 2
```

Synthetic rows come from agent 0 of each independent integrated 3D/hive simulation; the network and other agents remain active. They reflect this simulator's specific alignment: pre-step noisy orientation/velocity, noisy interval-specific force, post-step noisy gyro and the command used for that step, recorded at the end timestamp. They are not real data nor evidence of real-world synchronization. The demo splits entire simulation seeds into disjoint sessions, checks all are covered, and replays each separately into a **fresh** native core. The first row uses the following interval only to initialize the core; it generates no residual update. No shared model is trained and no holdout accuracy claim is made. A flight-level train/test split prevents reusing one declared session across partitions, but cannot prove independence of conditions or vehicles.
