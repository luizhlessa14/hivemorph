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

Raw IMU specific force is **not** this acceleration: obtaining world-frame kinematic acceleration requires correct orientation, gravity compensation, units, calibration and synchronization. Motor commands, RPM and PWM are not automatically equivalent to the required motor states. No converter for real-world logs is supplied; do not assume arbitrary logs meet this contract.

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
