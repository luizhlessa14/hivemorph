# Security considerations for the experimental hive

**Do not expose this prototype to untrusted networks or connect it to an aircraft.** This document records a limited threat analysis, not a security review or operational authorization.

## Assets and trust boundaries

Latent state influences a simulated adaptation algorithm, so corrupted, stale or incompatible data can degrade results or control. Sender identity, sequence state, model schema and key material all cross trust boundaries. The default `PeerInbox` accepts unauthenticated frames: an allowlist checks only a self-declared ID. Its CRC is not a security mechanism.

The opt-in `AuthenticatedPeerInbox` checks an HMAC-SHA256 tag against a caller-provided sender key before a frame can mutate node or sequence state. This relies on secret, unpredictable, independent keys and correct external provisioning. Anyone with a sender's symmetric key, including receivers, can forge its messages. The application should never interpret a valid tag as proof that a measurement or model is correct.

## Known gaps

- **Replay after restart:** Sequence numbers are tracked only in process memory. Old valid messages can be accepted after a receiver restart; sender restart and sequence rollover are unspecified. There are no authenticated sessions, timestamps or durable counters.
- **Compromised members and denial of service:** A valid key holder can inject harmful values, send a high sequence, exhaust resources, or withhold messages. Bound checks, confidence and a valid MAC do not prevent poisoning or availability attacks.
- **Key management:** There is no generation, enrollment, secure storage, identity verification, revocation, rotation or compromise recovery. A 32-byte length check cannot determine key quality. Simulation keys are publicly predictable and must never be reused.
- **Confidentiality and privacy:** Frames are not encrypted. A passive observer can inspect sender ID, sequence and payload. There is no recipient binding; a valid frame can be forwarded to other receivers holding the key.
- **Implementation and integration:** Parsing precedes key selection and is not constant-time; Python cannot guarantee key erasure. There is no network transport, cryptographic audit, authenticated discovery, reliable delivery or safety certification. The codec itself cannot defend against application-level misuse or vulnerabilities elsewhere.

## Before any real deployment

A separate system design and independent review must address authenticated sessions and durable replay resistance, authorization and least privilege, secure device identity and key lifecycle, bounded resource usage, handling of compromised peers, secure updates and operational monitoring. Validate data semantics and safety supervision independently of communication security. Model and controller validation, simulator-in-the-loop, hardware-in-the-loop and appropriate safety approvals remain separate prerequisites.
