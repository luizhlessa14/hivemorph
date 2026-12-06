# Experimental latent frame v1

This format is for reproducible experiments, **not a secure flight network**. It encodes a `QuantizedPacket` without transporting it. Version 1 has no authentication, encryption, key management, fragmentation, acknowledgement, timestamp, or transport. CRC-32 detects accidental corruption; anyone can forge both a sender ID and the CRC. All data is untrusted until a future authenticated transport and security design are implemented.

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

Schema `1` is reserved for the synthetic vector experiment in `sim/run_benchmark.py`. It is **not** a specification for the C++ latent vector, the vertical neural model, or real drone data. A matching dimension alone does not establish semantic compatibility.

## Receiver semantics and limitations

`PeerInbox` checks frame structure, CRC, schema, allowlist membership, dimensions, and per-sender strictly increasing sequence numbers before merging into `HiveNode`. Rejected or stale frames do not mutate the latent vector, and invalid merges do not consume a sequence number. At most 256 peers can be configured per receiver. Sequence state lives only in memory and is not thread-safe or persistent; there is no defined sender restart/session or rollover protocol. Allowlisting is only an ID filter, **not authentication**: an attacker can impersonate an allowed sender or send a high sequence to block subsequent frames. Do not use it as a security boundary.

## Simulation

`python -m sim.run_benchmark --topology ring --packet-loss 0.3 --delay-steps 2` sends these frames **in memory**. Topology is full mesh or bidirectional ring; loss is an independent per-link probability and delay is fixed in steps. Packets scheduled after the final step are not delivered. Sensor noise and link loss use separate deterministic pseudorandom generators derived from the seed. This does not emulate bandwidth, packet reordering, variable latency, radio interference, malicious traffic, or real sockets. No transport is implemented.
