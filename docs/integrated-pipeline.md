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
3. The local 3D estimator uses the IMU and ideal simulated attitude, velocity and motor state to update a rotor-loss hypothesis and neural residuals. Its predicted world-frame environmental acceleration is smoothed into the agent's wind state. Its rotor-health estimate remains strictly local and is used only by its own mixer. Predictions can still contain rotor, model or sensor bias errors; semantics alone do not ensure they represent true wind.
4. Only the three-dimensional wind state is quantized and sent in the experimental HMAC envelope. After validated delivery and sequence checking, the recipient blends it into its wind state, which supplies the next tick's altitude wind compensation. The neural model itself and rotor or C++ local latents are not transmitted or merged.

The old C++ `merge_hive_prior` method was removed: it blended all eight legacy dimensions, including local rotor proxies. This is an intentional C++ API break; there is no equivalent raw-latent merge in the ctypes interface.

## State and protocol contract

| State | Meaning | Scope |
| --- | --- | --- |
| `ENVIRONMENT_WIND_SCHEMA` (2) | Three values `(x,y,z)`, world-frame environmental acceleration in m/s²; each within ±5 | Only shareable vector |
| Local 3D estimator | Four per-rotor efficiencies and neural model weights | Local only |
| C++ legacy eight-vector | Four heuristic residual terms and four rotor-related proxies; not a calibrated physical schema | Local diagnostics only |

The dedicated `WindInbox` authenticates, checks schema, dimension and range before the existing sequence filter and blend. The generic codec remains available for other experiments; it cannot guarantee that an authenticated sender's values truly represent wind. Shared estimates can be biased or poisoned despite the schema separation. Logs include per-agent local diagnostics for analysis; those fields do not enter packets.

## Network and comparison

The comparison includes `baseline` (PD without adaptive corrections or sharing), `solo` (local adaptive estimation) and `hive` (local adaptive estimation plus sharing). The native C++ core receives every simulated sample in **all three** modes; its state is diagnostic and not used for physical control. With one agent, solo and hive have no peers and are identical. Runs use the same per-agent sensor-noise seeds, initial states, physical parameters and faults. Noise draws are paired, but trajectories and hence measured signals may differ after blending. Every `send_interval` ticks after native initialization, each sender creates one authenticated environmental frame and attempts delivery to each peer. Each recipient link independently loses packets with probability `loss`; otherwise a uniformly sampled integer delay in `[0, max_delay]` ticks can reorder frames. Frames arriving after the final tick remain in flight. The receiver drops duplicate or older sequence numbers, but does not enforce time-to-live: a delayed frame with a newer sequence can still be stale. Counts satisfy `sent = lost + delivered + in_flight` and `delivered = accepted + stale` for this simulation.

The keys are deterministic **public simulation-only keys**, not operational secrets. HMAC is exercised in memory, with no sockets, discovery, key management or durable replay protection. See [protocol](protocol.md) and [security](security.md).

Post-event errors are averaged across agents and time: wind RMSE is per-axis world acceleration versus the known simulated force divided by mass; altitude RMSE is versus 1 m; tilt RMSE uses the body z-axis relative to world vertical; health RMSE is across four local rotor efficiencies. Reports also include per-agent altitude/tilt RMSE, saturation and true health, so averages do not obscure a single failed vehicle. Saturation is the fraction of post-event actuator allocations requesting a value at or beyond a bound. The illustrative unsafe flag marks any agent whose altitude leaves (0,5) m, tilt exceeds 45°, or horizontal displacement exceeds 5 m at any time; it is not an approved safety envelope. Maximum horizontal drift is the largest final agent displacement, not the maximum over time. The model does not control horizontal position or stop on ground contact. Per-seed local states and counts are reported so unfavorable outcomes remain visible. Improved wind RMSE does not imply improved control or physical separation of disturbances.


The CLI exposes rotor index and efficiency, injected wind force, IMU noise and bias. They are deterministic for a given seed. `configured_wind_force_n` reports the input argument, while `applied_event_wind_force_n` is zero in the healthy and rotor-only scenarios. The native legacy model still uses simplified heuristic dynamics, and its reported residuals must not be mistaken for a validated physical estimator.
