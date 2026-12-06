# Experimental swarm spectral filter

**Research only. This is not a secure consensus protocol, fault diagnosis certification, or flight controller.** In particular, the longer experiments below show false quarantines of honest damaged peers and failed detection under collusion. Do not use for aircraft.

## Computation and interface

The C++20 filter uses fixed `std::array` buffers, bounded to `N ≤ 32` and `T ≤ 128`, with no heap allocation in its update method; handles are allocated only at creation. A deterministic cyclic Jacobi eigensolver uses double precision, descending eigenvalue order, a 1e-10 absolute stopping tolerance and a 100-sweep limit. The C ABI and Python ctypes binding validate configuration, exact dimensions and finite inputs. Callers must close handles. The ABI reports three reconstructed winds, largest eigenvalues, critical values, dominant IPR/effective participation, per-node local-fault and anomaly scores, and quarantine flags. Failed samples are rejected. It is not thread-safe.

For each axis, `z[i,t] = residual[i,t]/sigma0[axis]`; it forms `M = Z Zᵀ / T` without centering, so DC is retained. For `sT = sqrt(T)` and `sN = sqrt(N)`, the implemented critical edge is `(sT+sN)^2/T + c_tw*(sT+sN)*(1/sT+1/sN)^(1/3)/T`. Defaults: `T=16`, `c_tw=2`, `alpha_col=0.5`, localized `N_eff ≤ 2`, `kappa=3` and MAD floor `1e-6`. These are experimental choices, not validated false-alarm quantiles. The original requested formula uses `sqrt(T),sqrt(N)` directly; it is not claimed to be an exact finite-sample null distribution.

For eigenvalues above the edge, participation is `IPR = Σ v_i⁴`, `N_eff=1/IPR`. The leading mode is collective when `N_eff ≥ alpha_col*N` and `N_eff > 2`; the localized condition has priority at equality. For a collective mode, orient the median eigenvector component positive, reject nonpositive and `kappa*MAD` outliers, remove peers previously quarantined by recurrent X/Y anomalies, normalize and calculate `sigma0 * eta * (ṽᵀ z_current)/||ṽ||₁`, where `eta=max(0,1-lambda_crit/lambda1)`. Bulk outputs are zero. Eigenvector sign is intrinsically arbitrary; majority/coherence assumptions can be subverted. The requested shrinkage is **biased**: even for a noiseless constant common value `w`, the output is `w*(1-lambda_crit/lambda1)`, not exactly `w`, unless the shrinkage tends to one. The unit tests check this exact formula rather than falsely claiming exact amplitude recovery.

Localized X/Y contributions or X/Y eigenvector incoherence feed an exponential anomaly score (`0.9 old + 0.1 event`). Once the *previous* score reaches 0.5 the contributor is excluded from reconstruction; the output reports this as quarantine. A localized Z mode with no strong X/Y evidence gives a local-fault score and does not itself increment anomaly. Recipients also suppress their own Z fusion when the local torque-based actuator detector indicates a fault, or when the spectral local-fault score exceeds 0.5. These are correlation heuristics, not a reliable way to distinguish local faults, Byzantine nodes and other model/sensor errors. No claims about Byzantine identities enter the algorithm.

## Integration and important assumptions

Run `python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --spectral` to include `spectral` alongside baseline, solo and `hive` (the previous robust aggregator). The optional attacker is injected **only in the simulation sender**; the detector receives no attacker identity or true wind/efficiency. Commands: `--attack-count 1 --attack-type extreme`, `--attack-type inverted` and `--attack-type oscillatory`. Extreme sends `(5,-5,5)` m/s²; inverted negates the sender's own observed residual or wind estimate, not true wind; oscillatory alternates `(4,-4,4)` and its inverse at each transmission. Adversaries have valid HMAC keys. Metrics exclude the configured attacking drones; simulated attribution is used only for offline scoring. Simulation seeds 0–4, four drones, 300 steps, 0.02 s, event step 100, 20% loss, 0–12 tick delay unless noted.

The spectral sender uses schema 4: **raw measured model residual**, not wind and not an actuator-health vector; it can contain fault signatures. A recipient accepts only authenticated, monotonic per-sender frames and forms a column only if it receives exactly one sample from every agent at the same tick. Missing, delayed/expired or rejected observations are not imputed. The local sample is also passed through the same quantization. Each receiver uses its own first-50-update residual standard deviations (floor 0.005 m/s²) as `sigma0`, for all peers. This is not a shared calibration: biases, rotor transients, quantization, time correlation, selective packet loss and nonidentical peer noise violate the independent, identically distributed noise assumptions underlying MP/TW. Strict complete-column sampling causes a selection bias and may prevent convergence under packet loss. Peer keys are public simulation keys; no real security or transport is provided. Previous robust mode and schema 3 remain available.

The plant sees the true wind and efficiencies; the control/estimator/filter do not. The sensor boundary constructs noisy simulated pose, velocity, attitude, motor speeds and IMU; the local estimator supplies calibrated residuals, and the filter sees only those, locally calibrated sigma and authenticated peer messages. Simulated fault/attack identities are used in injection and offline metrics only. The fixed local model parameters and simplified sensor assumptions still limit realism. The spectral outputs feed the active local wind node only upon a completed window; otherwise it falls back to local estimation. Consequently similarity to solo is not necessarily evidence of successful attack rejection.

## Results: 6-second paired runs

Values are mean per-seed RMS over honest drones, with illustrative envelope failure rate. `R` is the number of agent-runs recovered by the end. See [metric definitions](integrated-pipeline.md). All four modes use the same seeds and physical inputs; attacker cases exclude the simulated senders from every mode's aggregate.

| Scenario | Mode | Trajectory RMSE m | Altitude RMSE m | Tilt RMSE ° | Failure | R |
|---|---|---:|---:|---:|---:|---:|
| Healthy | baseline | 0.002146 | 0.000308 | 0.013206 | 0% | 20/20 |
| Healthy | solo | 0.002146 | 0.000308 | 0.013206 | 0% | 20/20 |
| Healthy | robust | 0.002146 | 0.000308 | 0.013206 | 0% | 20/20 |
| Healthy | spectral | 0.002146 | 0.000308 | 0.013206 | 0% | 20/20 |
| Fault + wind | baseline | 2.066195 | 0.598331 | 4.487907 | 25% | 5/20 |
| Fault + wind | solo | 0.540108 | 0.091092 | 5.720468 | 0% | 15/20 |
| Fault + wind | robust | 0.535383 | 0.091123 | 5.699142 | 0% | 15/20 |
| Fault + wind | spectral | 0.540108 | 0.091092 | 5.720457 | 0% | 15/20 |
| 70% loss | baseline | 2.066195 | 0.598331 | 4.487907 | 25% | 5/20 |
| 70% loss | solo | 0.540108 | 0.091092 | 5.720468 | 0% | 15/20 |
| 70% loss | robust | 0.538732 | 0.091092 | 5.708227 | 0% | 15/20 |
| 70% loss | spectral | 0.540108 | 0.091092 | 5.720468 | 0% | 15/20 |
| One extreme sender | baseline | 2.377318 | 0.677100 | 4.976261 | 33.3% | 0/15 |
| One extreme sender | solo | 0.621949 | 0.101278 | 6.424768 | 0% | 10/15 |
| One extreme sender | robust | 0.616500 | 0.101308 | 6.401980 | 0% | 10/15 |
| One extreme sender | spectral | 0.621942 | 0.101278 | 6.422128 | 0% | 10/15 |
| One inverted sender | baseline | 2.377318 | 0.677100 | 4.976261 | 33.3% | 0/15 |
| One inverted sender | solo | 0.621949 | 0.101278 | 6.424768 | 0% | 10/15 |
| One inverted sender | robust | 0.617202 | 0.101308 | 6.402220 | 0% | 10/15 |
| One inverted sender | spectral | 0.621949 | 0.101278 | 6.424744 | 0% | 10/15 |
| Two oscillating | baseline | 2.809126 | 0.719851 | 5.288430 | 50% | 0/10 |
| Two oscillating | solo | 0.710034 | 0.105615 | 7.178910 | 0% | 5/10 |
| Two oscillating | robust | 0.802397 | 0.105808 | 8.603845 | 0% | 0/10 |
| Two oscillating | spectral | 0.709899 | 0.105614 | 7.174529 | 0% | 5/10 |
| Three oscillating | baseline | 3.908649 | 0.927197 | 6.797230 | 100% | 0/5 |
| Three oscillating | solo | 0.974601 | 0.132123 | 9.541816 | 0% | 0/5 |
| Three oscillating | robust | 1.207620 | 0.131644 | 12.126369 | 0% | 0/5 |
| Three oscillating | spectral | 0.974370 | 0.132122 | 9.542572 | 0% | 0/5 |

Across all five normal-network seeds, each four-receiver run has 60–72 complete columns **total**, and only 4–12 ready updates total after warmup. There were no recorded honest-peer quarantines in these short runs; this is not evidence of a zero false-positive rate because most windows barely warmed up. Under 70% loss there were just 11 complete columns total across all seeds and **zero** ready updates: spectral results exactly equal solo because no spectral fusion occurred. In the fault + wind case mean altitude was 0.09109208 m spectral vs 0.09109212 m solo, but 2/20 honest agent-runs worsened above 1e-9; this is not a guarantee of zero negative transfer.

## Longer-run counterexample and quarantine

At 600 steps with the same seeds and network, 429 ready updates occur across receivers. **Without any attacker**, honest receivers quarantined an honest damaged peer at least once in 11 of 60 receiver–peer–seed combinations. With one extreme attacker, honest receivers quarantined the attacker in 15/15 combinations, but also quarantined honest damaged peers in 7/30 combinations. One inverted attacker gave 15/15 and 5/30 respectively. With two oscillating attackers, attacker quarantines were 0/20 while honest peer quarantines were 10/10: the apparent majority/median assumptions break down. With three oscillating attackers, attacker quarantines were 0/15. Counts are ever-per-pair across a run; thresholds are heuristic, not classifier error rates on independent field data. The nominal 1/4, 2/4 and 3/4 cases do not establish an exact mathematical breakdown point.

Long-run honest trajectory RMSE for solo / robust / spectral: no attack 0.34335 / 0.34034 / 0.34335 m; one extreme 0.39528 / 0.39181 / 0.39507 m; one inverted 0.39528 / 0.39226 / 0.39527 m; two oscillating 0.45084 / 0.53389 / 0.45452 m; three oscillating 0.61856 / 0.83205 / 0.62153 m. These are observational results under one attack design and do not prove future protection.

## Latency and tests

On the sandbox x86-64 GCC 12 Release build, the C++ test measures 1,000 complete updates with `N=8,T=64` on pre-generated dense Gaussian samples, including second-moment construction and three Jacobi solves, excluding sample generation/ctypes/network. Three runs were 25.87, 28.88 and 25.51 µs/update; not a worst-case bound or real-time guarantee. CTest exercises known eigenpairs, one seeded Gaussian bulk, the shrinkage formula, localized Z, sign inversion and timing. NumPy tests compare leading spectra, IPR, threshold and reconstruction to 1e-9, plus API validation and masked/no-delivery behavior. Deployment needs independent calibration, uncertainty-aware missing-data treatment, robust adversarial evaluation, long-window tests and a reviewed safe fallback.
