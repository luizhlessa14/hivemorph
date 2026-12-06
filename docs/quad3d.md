# Experimental 3D quadrotor simulator

**Research simulation only. Do not use this controller, mixer or estimator on an aircraft.** This is an initial rigid-body model, not an independently validated simulator or a safety case. The neural and fault estimators rely on idealized information and cannot generally identify the cause of a residual uniquely.

## Frames and plant

World coordinates are right-handed with z upward. Body x points forward, y left and z upward. `q = (w,x,y,z)` rotates body vectors into the world frame; angular velocity is expressed in body coordinates. The plant has explicit mass, full symmetric positive-definite 3×3 body inertia, four 3D arm positions, spin directions, maximum per-rotor thrust and reaction torque, first-order motor time constant, linear world-frame velocity drag and gravity (`QuadParams`). Defaults are illustrative, not calibrated hardware parameters.

Each normalized motor speed `s_i` follows a first-order lag toward a clipped command in [0, 1]. Thrust and reaction torque follow `T_i = kT * eta_i * s_i²` and `Q_i = spin_i * kQ * eta_i * s_i²`. Rotor torque is `r_i × (0,0,T_i) + (0,0,Q_i)`. A rotor efficiency loss scales both thrust and reaction torque, producing the corresponding asymmetric moment. The plant uses

- `m * dv/dt = R(q) * (0,0,sum(T_i)) + wind_world - drag * v + (0,0,-m*g)`;
- `I * dω/dt = torque - ω × (I*ω)`.

Motor lag is integrated analytically; linear velocity, position and angular rate use semi-implicit Euler, and attitude uses a normalized quaternion exponential for the updated body rate. Forces use start-of-step attitude/rates and end-of-step motor speed. The step splits at the fixed event time (2 s). Tests cover analytic hover and free fall, rotor-moment signs, free-motion conservation trends and numerical convergence; these tests do not validate the physical model against hardware.

Assumptions include rigid body, instantaneous force propagation, identical quadratic rotor curves, constant inertia, linear drag and no ground contact, battery, aerodynamic coupling, propeller inflow or rotor gyroscopic dynamics. A horizontal position controller is included, but there is no collision or ground-contact model; drift can still occur.

## Controller, sensors and estimator

The baseline uses a horizontal position/velocity PD cascade, bounded tilt setpoints and altitude/attitude PD. The outer loop rotates the desired world acceleration by measured yaw; adaptive mode adds bounded horizontal wind feedforward. A 4×4 allocation matrix maps rotor speed squared to total thrust and body moments; its inverse is clipped independently to [0,1] before conversion to motor speed. This simple mixer does not optimize authority or redistribute a saturated demand. First-order motors then apply actuator lag. Saturation fraction is the post-event time fraction when any allocation request reaches or exceeds a bound.

IMU readings include independent Gaussian noise and constant body-frame gyro and accelerometer biases. Accelerometers measure body-frame specific force (`Rᵀ(a_world - gravity_world)`), while gyros measure body rates. Attitude, altitude, velocity and actual motor speeds are supplied without estimation error or latency; physical parameters are also exact. These ideal measurements make the task substantially easier than a real aircraft. Position is controlled using ideal measurements, not a realistic localization system.

The experimental adaptive mode is **hybrid**, not an end-to-end neural fault classifier. A filtered gyro-derivative torque residual is compared with four single-rotor loss hypotheses, with a threshold and first-order smoothing. Estimated rotor efficiencies adjust the mixer. Three online two-input tanh MLPs learn the remaining world-frame acceleration residual after that correction; the three neural predictions can feed the corresponding controller axes. Features are mean normalized motor speed and vertical velocity, and learning uses the preceding step's IMU measurements. The estimator never receives true wind or fault labels, but it does receive ideal attitude, velocity, motor state and model parameters. Torque evidence and translational residuals do not uniquely distinguish arbitrary wind, multiple faults, model error or bias. Neural residuals can include rotor/model errors, and a valid estimate is not guaranteed.

Both modes start at healthy level hover. At 2 s, `healthy` remains unchanged; `wind` applies a constant world-frame force; `rotor` reduces one rotor to 60% efficiency; `rotor_wind` combines both. Default wind is `(0.4, -0.2, -0.6)` N. `--rotor`, `--fault-efficiency`, `--wind`, and IMU noise/bias flags vary these assumptions. `--wind` overrides the event wind for every selected scenario, including `healthy`; setting fault efficiency to 1 removes the rotor loss in fault scenarios.

## Running and interpreting results

```sh
python -m sim.run_quad3d --seeds 5 > quad3d-results.json
python -m sim.run_quad3d --seeds 3 --scenarios rotor_wind --rotor 2 \
  --fault-efficiency 0.5 --wind 0.4 -0.2 -0.6 --gyro-noise 0.001
```

The benchmark records the full plant parameters, scenario and IMU settings and per-seed results. Baseline and adaptive runs use the same seed and measurement noise sequence. Post-event, time-weighted metrics include altitude and tilt RMSE, saturation fraction, rotor-health RMSE across four rotors, and wind-force RMSE across three axes. Baseline health is assumed to be all ones and baseline wind is assumed zero; these are not independent baseline fault estimators. Detection counts reflect **only the final estimate** (largest estimated loss, threshold 0.1); they are not time-to-detection or a classifier validation. Horizontal drift is final distance from the origin; peak tilt includes the full run.

`unsafe_envelope` is an illustrative simulation flag if at any point tilt exceeds 45°, altitude leaves (0,5) m or horizontal displacement exceeds 5 m. It is **not** a validated safety envelope. The simulator does not stop at this boundary or model ground impact. Historical results from before the horizontal controller exceeded this envelope in all wind and rotor-fault scenarios; do not use those old counts for the current controller. In the rotor-only scenario the neural residual also predicts nonzero wind despite true wind being zero. In a separate five-seed combined-fault stress case with rotor efficiency 0.3 and gyro noise 0.02 rad/s, both modes leave the illustrative envelope and saturate in more than 95% of the post-event interval; the simulator continues below ground because no contact model exists. These failures and bias sensitivity must not be overlooked when comparing altitude RMSE.

Further work includes validated horizontal control and disturbance rejection, sensor fusion and synchronization, variable sampling/delay, more realistic actuator/airframe models, independently collected data, 3D numerical and cross-simulator validation, representative fault populations, independent evaluation and safety supervision. The prototype must not be connected to actual actuators.
