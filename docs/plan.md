# Development plan

This plan is ordered by dependency and risk. The project remains a research prototype; no milestone below implies permission to fly.

## Foundation — implemented in this iteration

- Restore the C++ public interface and compile the library; add CTest coverage.
- Reject malformed Python vectors and packets before mutating state; bound C++ peer inputs and reject invalid telemetry.
- Measure final state error against the synthetic ground truth, including agents before disturbance onset; expose a reproducible seed.
- Describe the actual implementation and run Python and C++ tests in CI.

## Next: strengthen correctness

- Implemented: C++ `update_checked` reports invalid, initialized and updated states; `reset` clears estimator state. Still needed: formal coordinate frames, parameter contracts, configurable time-step policy and explicit gap handling.
- Expand tests for limits, overflow, repeated/malformed messages, quantization error, behavior across seeds, and heterogeneous or changing disturbances. Test compilers and Python versions beyond the current CI configuration.
- Define the latent-vector schema, semantics, versioning, and compatibility between Python and C++; integrate only after their behavior is specified and tested.

## Research validation

- Implemented: a separate one-dimensional vertical dynamics experiment with motor lag, rotor efficiency loss, a baseline, an aggregate-effectiveness estimator and an online neural residual learner. Batch evaluation covers multiple seeds and fault levels. This does not model attitude or establish flight readiness. See [vertical model](vertical-model.md).

- Develop an identifiable, dimensionally consistent physical model with vehicle parameters and sensor assumptions; validate against known data and quantify uncertainty.
- Extend the vertical model toward a validated 3D simulation; compare baselines over multiple seeds, fault types and severities, including transient error, stability, control effort and failures.
- Separate vehicle-specific faults from shareable environmental information; evaluate negative transfer and reject incompatible peers.

## Communication and integration

- Implemented: a bounded versioned binary codec and in-memory sequence filtering, exercised by a simulated mesh with configurable loss, delay and ring/full topology. No authentication or network transport is provided; see [protocol limitations](protocol.md).

- Design a schema and session/restart semantics, then implement and test transport and peer discovery. Extend network simulation with variable delay, reordering, bandwidth limits and topology changes.
- Establish an authentication, authorization, replay prevention and key-management threat model before processing network data.
- Only after model and protocol validation, explore a PX4/ArduPilot SITL bridge with independent safety supervision and documented fallback. Hardware experiments require separate safety review and appropriate operational controls.
