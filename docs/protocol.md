# Experimental latent frame v1

This format is for reproducible experiments, **not a secure flight network**. It encodes a `QuantizedPacket` without transporting it. The inner version 1 frame has no authentication, encryption, key management, fragmentation, acknowledgement, timestamp, or transport. CRC-32 detects accidental corruption; anyone can forge both a sender ID and the CRC. An optional experimental HMAC envelope is described below, but it is not a complete secure transport.

## Frame layout

All multi-byte values use network byte order (big-endian). A frame has exactly the following fields, with no trailing bytes:

| Field | Bytes | Meaning |
| --- | ---: | --- |
| magic | 4 | ASCII `HVMP` |
| version | 1 | `1` |
| schema | 2 | Nonzero unsigned latent-schema identifier |
| sequence | 8 | Unsigned per-sender increasing sequence number |
| sender length | 1 | 1–32 bytes |
| dimensions | 1 | 1–64 values |
| scale | 8 | IEEE 754 binary64, finite and positive |
| confidence | 8 | IEEE 754 binary64, finite, in [0, 1] |
| sender | 1–32 | ASCII letters, digits, `.`, `_`, `-` |
| payload | 1–64 | Signed int8 values, restricted to [-127, 127] |
| CRC-32 | 4 | CRC-32 over every preceding byte |

The maximum frame length is 133 bytes. Each reconstructed value (`payload * scale`) must be finite and within ±1,000,000; the scale also cannot exceed 1,000,000. These are numerical guardrails, not safety or trust guarantees.

Schema `4` is reserved for the experimental spectral aggregator's synchronous raw world-frame residual samples (m/s²), **not** calibrated wind or a rotor-health vector. These residuals can still contain faults and sensor error. Schema `1` is reserved for the synthetic vector experiment in `sim/run_benchmark.py`. Schema `2` is the original three-value world-frame wind experiment. The current integrated pipeline uses schema `3`: three world-frame wind-acceleration values in m/s² followed by three binary validity masks. A masked coordinate has a zero placeholder and must not be interpreted as a wind estimate. See [integrated pipeline](integrated-pipeline.md). None specifies the C++ latent, rotor health or real drone data. A matching dimension alone does not establish semantic compatibility.

## Receiver semantics and limitations

`PeerInbox` checks frame structure, CRC, schema, allowlist membership, dimensions, and per-sender strictly increasing sequence numbers before merging into `HiveNode`. Rejected or stale frames do not mutate the latent vector, and invalid merges do not consume a sequence number. With an optional `SelectivePolicy`, a structurally valid message rejected by the heuristic does consume its sequence; it cannot become acceptable later through replay. `receive` returns `False` for both stale and policy-rejected frames. At most 256 peers can be configured per receiver. Sequence state lives only in memory and is not thread-safe or persistent; there is no defined sender restart/session or rollover protocol. Allowlisting is only an ID filter, **not authentication**: an attacker can impersonate an allowed sender or send a high sequence to block subsequent frames. Do not use it as a security boundary.

## Optional HMAC envelope

`hive.auth` wraps a complete inner frame with the four-byte ASCII prefix `HMA1` and a 32-byte HMAC-SHA256 tag. The tag is computed over `b"HiveMorph authenticated frame v1\0"` followed by the prefix and entire inner frame, including CRC. The maximum envelope length is 169 bytes. Keys must be exactly 32 bytes and are supplied by the caller, indexed by sender ID. Key length alone does not guarantee entropy. The bounded inner frame is parsed to select a key, but model and replay state are changed only after a successful tag check; `hmac.compare_digest` is used for tag comparison. The parser and key lookup are not constant-time.

`AuthenticatedPeerInbox` verifies the envelope before passing the inner frame to the existing schema, dimension and in-memory sequence checks. For a secret and uncompromised configured key, this detects unauthorized changes and frames not made by a key holder. It does **not** provide confidentiality, durable replay protection, safe rejoining after restart, availability, protection from a malicious key holder, or secure key generation, storage, rotation or revocation. Every receiver knowing a symmetric sender key can also forge that sender; there is no signature or recipient binding. Keys and counters are kept in Python memory only. See [security considerations](security.md) before interpreting this as anything more than a research component.

## Simulation

`python -m sim.run_benchmark --topology ring --packet-loss 0.3 --delay-steps 2` sends these frames **in memory**. Topology is full mesh or bidirectional ring; loss is an independent per-link probability and delay is fixed in steps. Packets scheduled after the final step are not delivered. Sensor noise and link loss use separate deterministic pseudorandom generators derived from the seed. This does not emulate bandwidth, packet reordering, variable latency, radio interference, malicious traffic, or real sockets. No transport is implemented.

Add `--authenticated` to exercise the HMAC envelope in the same in-memory simulation. Its deterministic keys are public and deliberately insecure, suitable only for reproducible testing. It does not simulate key provisioning, compromise, confidentiality or cryptographic latency.

The optional selective policy is a semantic heuristic, not an authentication or safety mechanism; see [hive evaluation](hive-evaluation.md). It also applies after authentication when configured on `AuthenticatedPeerInbox`.
