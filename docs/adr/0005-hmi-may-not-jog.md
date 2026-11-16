# ADR-0005: The HMI may not jog

- Status: accepted
- Decision: the web HMI (P9) reads state and may *request* pre-validated jobs through the supervisor. No live jogging over Wi-Fi, no direct controller access, no LLM-generated motion commands ever.
- Rationale: Wi-Fi jitter is incompatible with a 4 ms loop; the smartPAD is the safety device; the supervisor is the single gate.
