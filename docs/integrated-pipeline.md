# Integrated simulation pipeline

**Simulation only. Not a flight controller, secure operational network, or safety validation.** This pipeline connects existing components without claiming that the legacy C++ estimator or the neural wind estimate is physically calibrated.

## Running

Build the C++ shared library first (CMake 3.22+ and a C++20 compiler):

```sh
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python -m pytest -q
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --agents 1 --scenario healthy
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --agents 1 --scenario rotor --fault-rotor 0 --fault-efficiency 0.6
```

The example path is for Linux. On other systems pass the generated shared-library path with `--library` or set `HIVEMORPH_CORE_LIBRARY`. The Python package does not bundle or compile the native library. The output is JSON with settings, per-seed results and paired summary. The Python tests build a temporary native library if no environment path is supplied. Native tests compare the C ABI to the C++ class directly; Python tests check status, boundaries and lifetime.

## Data flow per simulated tick

1. One or more independent 3D bodies step on a shared simulation clock using the existing rigid-body plant and attitude/altitude controller. The default `heterogeneous` scenario gives agents different rotor efficiencies and a common spatially uniform wind after tick 100. Alternatives are `healthy`, `rotor`, `wind` and `rotor_wind`; the latter two fault scenarios affect one configurable agent and rotor. The event occurs at `100 * dt` seconds. There is no collision interaction or real network.
2. Each agent receives simulated noisy and biased IMU values. Its gyroscope, gravity-corrected world acceleration and normalized commanded motors enter its own C++ `OnlineSelfModel` via the C ABI/ctypes. Invalid or initializing native samples do not authorize a broadcast. The C++ latent and confidence are local diagnostics only and do not drive the physical controller; the legacy model's simplified normalized dynamics are not calibrated for this plant. Passing its validity check is **not** a safety or physical-accuracy check.
3. The local 3D estimator uses the noisy IMU and synthetic noisy attitude, velocity and motor-speed observations to update a rotor-loss hypothesis and neural residuals. Its predicted world-frame environmental acceleration is smoothed into the agent's wind state. Its rotor-health estimate remains strictly local and is used only by its own mixer. Predictions can still contain rotor, model or sensor bias errors; semantics alone do not ensure they represent true wind.
4. In the default robust mode, only the three-dimensional wind state and validity masks are quantized and sent in the experimental HMAC envelope. The optional spectral mode instead sends raw modeled residuals, which may include fault-related information; see [spectral filter](spectral-filter.md). After validated delivery, sequence checking, per-axis masks, freshness and median/consistency checks, the recipient may blend it into its wind state, which supplies the next tick's altitude wind compensation. The neural model itself and rotor or C++ local latents are not transmitted or merged.

The old C++ `merge_hive_prior` method was removed: it blended all eight legacy dimensions, including local rotor proxies. This is an intentional C++ API break; there is no equivalent raw-latent merge in the ctypes interface.

## State and protocol contract

| State | Meaning | Scope |
| --- | --- | --- |
| `ROBUST_WIND_SCHEMA` (3) | Three values `(x,y,z)` world-frame environmental acceleration in m/s² plus three per-axis validity flags | Only shareable vector; masked axes use zero placeholders, not values |
| Local 3D estimator | Four per-rotor efficiencies, internal torque residual and neural model weights | Local only |
| C++ legacy eight-vector | Four heuristic residual terms and four rotor-related proxies; not a calibrated physical schema | Local diagnostics only |

`ResidualEstimator3D.latent()` returns an immutable snapshot with separate `environment` and `local` components; only the environmental component is passed to the wind node. Neural weights, sensor biases and the legacy C++ latent are not serialized. The estimator does not separately identify sensor bias; it can contaminate the wind hypothesis.

The integrated `RobustWindInbox` authenticates, checks schema, dimension and range before the existing sequence filter, then stores fresh per-peer observations for robust fusion. The older `WindInbox` remains for schema 2 compatibility. The generic codec remains available for other experiments; it cannot guarantee that an authenticated sender's values truly represent wind. Shared estimates can be biased or poisoned despite the schema separation. Logs include per-agent local diagnostics for analysis; those fields do not enter packets.

## Network and comparison

The comparison includes `baseline` (PD without adaptive corrections or sharing), `solo` (local adaptive estimation) and `hive` (local adaptive estimation plus sharing). The native C++ core receives every simulated sample in **all three** modes; its state is diagnostic and not used for physical control. With one agent, solo and hive have no peers and are identical. Runs use the same per-agent sensor-noise seeds, initial states, physical parameters and faults. Noise draws are paired, but trajectories and hence measured signals may differ after blending. Every `send_interval` ticks after native initialization, each sender creates one authenticated environmental frame and attempts delivery to each peer. Each recipient link independently loses packets with probability `loss`; otherwise a uniformly sampled integer delay in `[0, max_delay]` ticks can reorder frames. Frames arriving after the final tick remain in flight. Invalid, forged and wrong-schema frames are rejected and counted without aborting the run; replayed frames are counted as stale. The receiver drops duplicate or older sequence numbers; fusion only uses peer observations whose sender tick is at most 30 steps old. This age check assumes synchronized simulation ticks; it is not a real network timestamp protocol. Counts satisfy `sent = lost + delivered + in_flight` and `delivered = accepted + stale + invalid` for this simulation.

The keys are deterministic **public simulation-only keys**, not operational secrets. HMAC is exercised in memory, with no sockets, discovery, key management or durable replay protection. See [protocol](protocol.md) and [security](security.md).

Post-event errors are averaged across agents and time: wind RMSE is per-axis world acceleration versus the known simulated force divided by mass; altitude RMSE is versus 1 m; tilt RMSE uses the body z-axis relative to world vertical; health RMSE is across four local rotor efficiencies. Reports also include per-agent altitude/tilt RMSE, saturation and true health, so averages do not obscure a single failed vehicle. Saturation is the fraction of post-event actuator allocations requesting a value at or beyond a bound. The illustrative unsafe flag marks any agent whose altitude leaves (0,5) m, tilt exceeds 45°, or horizontal displacement exceeds 5 m at any time; it is not an approved safety envelope. Maximum horizontal drift is the largest final agent displacement, not the maximum over time. The model uses synthetic noisy horizontal position feedback and does not stop on ground contact. Per-seed local states and counts are reported so unfavorable outcomes remain visible. Improved wind RMSE does not imply improved control or physical separation of disturbances.


The CLI exposes rotor index and efficiency, injected wind force, IMU noise and bias. They are deterministic for a given seed. `configured_wind_force_n` reports the input argument, while `applied_event_wind_force_n` is zero in the healthy and rotor-only scenarios. The native legacy model still uses simplified heuristic dynamics, and its reported residuals must not be mistaken for a validated physical estimator.


## Historical paired stage 2 evaluation (before cascade/deadzone/robust fusion)

The table below is the historical pre-change snapshot, not the current result. Running the commands now uses the new controller; use commit `8c7361a` to reproduce these old numbers. Current before/after results are in [the bottleneck comparison](bottleneck-evaluation.md).

Linux, Release build, seeds **0–4**, four agents, 300 steps at 0.02 s, event at step 100. Healthy has no wind or rotor loss. Both heterogeneous scenarios use the same shared wind `(0.4,-0.2,-0.6)` N and rotor efficiencies `[1.0, 0.75, 0.85, 0.60]` with distinct affected rotors. Send interval is 5 steps. Normal network: 20% loss and 0–12 steps delay; degraded: 70% loss and 0–40 steps delay. Noise draws are paired across controller modes. Reproduce using:

```sh
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --scenario healthy --loss 0.2 --max-delay 12
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --scenario heterogeneous --loss 0.2 --max-delay 12
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --scenario heterogeneous --loss 0.7 --max-delay 40
```

| Scenario | Mode | 3D trajectory RMSE (m) | Tilt RMSE (°) | Recovery (s; recovered/total) | Failure rate |
| --- | --- | ---: | ---: | --- | ---: |
| Healthy | Baseline | 0.0201 | 0.0162 | 0.00; 20/20 | 0% |
| Healthy | Solo | 0.0247 | 0.0162 | 0.00; 20/20 | 0% |
| Healthy | Hive | 0.0246 | 0.0162 | 0.00; 20/20 | 0% |
| Heterogeneous | Baseline | 7.7813 | 13.9058 | —; 0/20 | 75% |
| Heterogeneous | Solo | 3.8734 | 5.3792 | —; 0/20 | 25% |
| Heterogeneous | Hive | 3.8258 | 5.3296 | —; 0/20 | 25% |
| Degraded network | Baseline | 7.7813 | 13.9058 | —; 0/20 | 75% |
| Degraded network | Solo | 3.8734 | 5.3792 | —; 0/20 | 25% |
| Degraded network | Hive | 3.8482 | 5.3527 | —; 0/20 | 25% |

Trajectory RMSE is Euclidean position error to `(0,0,1)` m, averaged over agents and post-event samples; tilt RMSE is the body z-axis angle to world vertical. Recovery is the time from the event to the start of a final continuous interval where both position error ≤0.5 m and tilt ≤5° through the end of the run, with at least 1 s of observations. A dash means no agents recovered, not zero seconds; reports include per-agent `null` for unrecovered and average time **only over recovered agents**. Failure rate is the fraction of agent-runs ever outside the illustrative envelope described above. It is not a real crash rate.

**Historical acceptance failure.** At the old revision, healthy adaptive altitude RMSE is 0.01434 m versus approximately zero baseline. In the heterogeneous normal network, altitude RMSE is 0.11339 m hive versus 0.09921 m solo; hive altitude RMSE is worse for 13/20 paired agent-runs. Degraded network: 0.10729 m hive, worse in 15/20. The summary records paired regression counts at run and agent level using a 1e-9 absolute numerical tolerance; these are observations, not statistical significance tests or proofs. Shared environmental estimates can carry fault-induced bias, and authenticated peers can transmit incorrectly labelled values. More evaluation and a validated trust/fallback method are required before asserting absence of negative transfer. The tests exercise rejection and loss/reordering behavior, not a guarantee of flight performance.
