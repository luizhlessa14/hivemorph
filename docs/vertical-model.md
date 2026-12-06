# Vertical rotor-fault experiment

This is a **one-dimensional research simulation**, not a drone flight simulator, validated aircraft model, autopilot, or safe flight controller. It does not use the C++ estimator or the Python hive implementation. It is a reproducible starting point for testing a physically dimensioned hypothesis, not evidence of real-world performance.

## Model

The state is vertical position `z` (m), vertical velocity `v` (m/s), and four normalized motor states `m_i` in [0, 1]. Positive z points upward. At each time step:

- `m_i` approaches the common command `u` with a first-order lag, using the exact exponential update with time constant `tau`.
- Thrust from rotor i is `Tmax * m_i * eta_i` in newtons, where `eta_i` is efficiency. All efficiencies start at 1; one changes instantaneously at the specified fault time.
- `a = (sum(Tmax * m_i * eta_i) - mass * g - drag * v) / mass`.
- Velocity and position are advanced with semi-implicit Euler: `v += a*dt`, then `z += v*dt`.

The integrator splits a step at the fault onset, so post-fault metrics include only fault-active intervals. Motors begin at the nominal healthy hover command and altitude begins at the target. Default vehicle parameters are illustrative, not identified from hardware. The model ignores rotation and torque, horizontal motion, ground contact, aerodynamic coupling, battery effects and thrust nonlinearities. In particular, a rotor fault on a real quadrotor also creates moments and may make level hover impossible; that effect is absent here.

## Controllers and measurements

All three variants use the same bounded proportional-integral altitude and velocity-feedback controller, with simple conditional anti-windup and the same plant. The baseline divides desired thrust by nominal maximum thrust. The adaptive variant also divides by a filtered estimate of **aggregate** effectiveness. It infers this from noisy vertical acceleration using exact mass, drag and motor states. Its first-order filter has a 0.5 s time constant and clips instantaneous estimates to [0.25, 1]. It does not identify individual rotor health. The neural variant uses a two-input, eight-hidden-unit tanh MLP to predict acceleration residual in m/s² from normalized mean motor state and vertical velocity. Its prediction, calculated before the current plant step, is subtracted from the desired acceleration. After the step, the model is trained on noisy acceleration minus the nominal-model acceleration, using actual simulated motor state and velocity (not the fault setting or ground-truth residual). Training uses bounded SGD, gradient/parameter clipping and a time-step-scaled learning rate. Initial prediction is zero; predictions and training targets are clipped to ±5 m/s². This is a local online learner, not a validated flight control network. Altitude and velocity are available without noise or delay; acceleration noise is independent Gaussian, controlled by the seed. There is no wind in this experiment, and the estimator assumes the plant parameters are perfectly known.

The three runs use identical plant parameters and seeded acceleration noise; the neural model uses a separate seeded random generator. This comparison favors the adaptive variant: it has direct access to measurements and model parameters that would be uncertain or unavailable in practice. Results may vary with settings and do not guarantee improvement. The output includes the post-fault time-weighted altitude RMSE, peak absolute post-fault error, post-fault time fraction at command saturation, the whole-run integral of the sum of squared normalized motor commands (a control-effort proxy, **not energy in joules**), final estimated aggregate effectiveness (adaptive mode only), and post-fault residual-prediction RMSE for the zero-prediction baseline and neural mode. Residual RMSE compares the prediction available before the command with the noiseless residual over that plant step; the adaptive mode does not produce a comparable residual prediction and reports null. Efficiency is null for the other modes. Optional CSV records end-of-step state and the command used over the interval.

## Usage

```sh
python -m sim.run_vertical --fault-time 3 --fault-rotor 0 --fault-efficiency 0.4 --seed 42 --csv trace.csv
python -m sim.run_vertical --mass 1.2 --rotor-thrust 6 --motor-tau 0.1 --drag 0.3 --dt 0.01
```

JSON metrics are printed to stdout. Use `--help` for all options. Each CSV row is labeled `baseline`, `adaptive` or `neural`. Blank estimates are not produced by that mode. To investigate numerical sensitivity, compare results with progressively smaller `--dt` values. For generalizable results, perform multiple seeds and fault settings and include cases where assumptions are violated. No hardware flight testing should be based on this model alone.


## Batch evaluation

```sh
python -m sim.evaluate --seeds 5 --efficiencies 0.4 0.7 1.0 > results.json
```

The batch tool records configuration, every per-seed metric, mean and population standard deviation by fault level, and how often each method had lower altitude RMSE than the paired baseline. The same seed is used for the three methods in each run. The healthy `1.0` case is important because adaptation can add error even in the absence of faults. These are descriptive summaries of this simulator, not statistical significance or a guarantee of performance on other vehicles.
