# Development plan

This plan is ordered by dependency and risk. The project remains a research prototype; no milestone below implies permission to fly.

## Foundation — implemented in this iteration

- Restore the C++ public interface and compile the library; add CTest coverage.
- Reject malformed Python vectors and packets before mutating state; bound C++ peer inputs and reject invalid telemetry.
- Measure final state error against the synthetic ground truth, including agents before disturbance onset; expose a reproducible seed.
- Describe the actual implementation and run Python and C++ tests in CI.

## Next: strengthen correctness

- Give the C++ API an explicit invalid-sample status, documented initialization/reset semantics, units, coordinate frames, parameter constraints, and a configurable time-step policy.
- Expand tests for limits, overflow, repeated/malformed messages, quantization error, behavior across seeds, and heterogeneous or changing disturbances. Test compilers and Python versions beyond the current CI configuration.
- Define the latent-vector schema, semantics, versioning, and compatibility between Python and C++; integrate only after their behavior is specified and tested.

## Research validation

- Develop an identifiable, dimensionally consistent physical model with vehicle parameters and sensor assumptions; validate against known data and quantify uncertainty.
- Introduce a physics-based simulator and compare against a baseline over multiple seeds, fault types and severities. Measure transient error, stability, control effort, and failure rates, not just final vector RMSE.
- Separate vehicle-specific faults from shareable environmental information; evaluate negative transfer and reject incompatible peers.

## Communication and integration

- Design and test a bounded, versioned binary protocol, transport and peer discovery, with loss, delay, bandwidth and topology simulations.
- Establish an authentication, authorization, replay prevention and key-management threat model before processing network data.
- Only after model and protocol validation, explore a PX4/ArduPilot SITL bridge with independent safety supervision and documented fallback. Hardware experiments require separate safety review and appropriate operational controls.
