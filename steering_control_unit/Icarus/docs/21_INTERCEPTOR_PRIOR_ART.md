# 21: Prior art: community torque-sensor interceptors

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: P4 gives a lateral-drift rate target that bears on Δmax and the FTTI.**

## 1. Findings

| # | Source | Finding | Compared with Icarus |
|---|---|---|---|
| P1 | comma.ai blog, *Safer control of steering* | A torque interceptor "can be done safely" but needs ASIL D hardware and software experience; comma declined to ship one. Named hazards: the EPS motor (~1 HP) can beat the driver; a bug leaves the driver unable to steer; **spoofing a low speed at highway speed** removes the EPS's speed-based torque limit and "can flip the car"; the steering-angle sensor isn't safety-rated. Rule: "if the microcontroller … would not be acceptable for use in an EPS module, it is not acceptable for use in a torque interceptor" | Icarus already uses safety MCUs (F280049C-Q1, TMS570 lockstep) and safety PMICs (rev 2.0). It never drives VSP, and docs/18 suggests a lost VSP stops assist. **Don't rely on the SAS for any safety limit** (Icarus only uses it as a plausibility input, SW-02) |
| P2 | MoreTorque, *Torque Interceptor 2* (Mazda, digital torque sensor) | AEC-rated parts, ASIL-B+ MCU, 32 ms hardware watchdog, MBIST at reset, CRC32-checked firmware, per-frame CRC and timing checks on the sensor protocol. On a fault the **OEM EPS** detects the mismatch and drops or reduces assist; no pass-through relay is described | Icarus's analog sensor has no CRC, so it needs its own readback and relays. Its NC-relay pass-through goes further than TI2 |
| P3 | MoreTorque, *Risks* page, about an earlier **ADC + DAC** interceptor (the Icarus-like design) | Failures named: driver torque not checked (the "most likely cause" of an incident with another interceptor); **all ADC channels can fail together**; a **DAC can stick at any voltage**; the same bug or peripheral fault on all MCUs at once; no output limits; no fail-safe; no watchdog; no ECC. Suggested fix: sanity checks that "switch a relay and ground the outputs" | Each item maps to an Icarus mechanism: SW-03 (driver torque), SM-08A/B readback on separate MCUs and ADCs, SM-05 resistor limit (a stuck DAC is bounded to ±0.18 V), diverse MCUs, relays to pass-through, watchdogs and ECC. **Grounding the outputs would be wrong for the Insight** (it would set DTC 11/15); Icarus reconnects the real sensor instead |
| P4 | MoreTorque, *TI2 torque limits* | Three limits: an absolute cap, a **dynamic limit that shrinks as driver torque rises**, and a **rate limit sized so the car can't leave a 3.7 m lane in under 1.7 s** when driving straight | A ready-made, testable drift criterion: no lane exit in < 1.7 s. Stricter than the ~0.9 s per metre openpilot figure in docs/17 F7. **Candidate SG5/FTTI check for docs/02; user review.** The dynamic limit (less overlay while the driver pushes) is not in Icarus's requirements yet |
| P5 | openpilot SAFETY.md (fork copy) | Torque command capped, may not exceed the measured EPS motor torque by more than a margin, and must take ≥ 1.5 s to ramp from zero to maximum | Rate-limit precedent. Icarus's RC slew (τ ≈ 10 ms, SM-07) is far faster; the firmware slew limit should follow the 1.5 s precedent, while the hardware RC still bounds a stuck fast path |

## 2. What this means

- Icarus's architecture already answers every failure the community write-ups list for ADC/DAC interceptors; P3 is a good checklist for the safety case.
- Two ideas are not in Icarus yet, both for the user to decide:
  1. **A drift-time criterion** (P4: no 3.7 m lane exit in under 1.7 s) next to the docs/17 ones, for docs/02 and the hands-off test.
  2. **A driver-torque-dependent limit** (P4): reduce Δ as driver torque rises, before the hard override (SW-03) trips. Smoother override, and it limits the fight between driver and overlay.
- Firmware slew limit: consider ≥ 1.5 s from zero to Δmax (P5), separate from the hardware RC.

## Sources

- comma.ai, [Safer control of steering](https://blog.comma.ai/safer-control-of-steering/)
- MoreTorque, [Torque Interceptor 2: achieving functional safety](https://moretorques-organization.gitbook.io/torque-interceptor-2/achieving-functional-safety), [torque limits](https://moretorques-organization.gitbook.io/torque-interceptor-2/achieving-functional-safety/torque-limits), [risks](https://moretorques-organization.gitbook.io/torque-interceptor-2/risks)
- openpilot safety model, fork copy: [SAFETY.md](https://github.onedrive11.workers.dev/edude03/openpilot/blob/devel/SAFETY.md) (check against upstream before relying on the numbers)
