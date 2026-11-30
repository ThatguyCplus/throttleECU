# 104: An event recorder for Icarus: what to capture around a trip, override or fault

Research, 2026-11-20 (research loop; queue empty). docs/12 stores **fault codes** with a CRC, and docs/61 plans **continuous logging** for V0. Neither keeps a short, high-rate **snapshot of what Icarus saw and did just before and after an event**, which is what's needed to understand a guard trip on a wet road (docs/103), a spurious override (docs/92) or a real incident. **Doesn't change Δmax or the FTTI**, but it's the evidence that would confirm them on the road. The design choices in §3 are for the user's review.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| R1 | 49 CFR 563 (Cornell LII; govinfo CFR 2011, 2023) | US event data recorders: an **event** is a crash or occurrence that meets a **trigger threshold**; data goes to **non-volatile** memory; a table of required elements with **recording interval and sample rate**; pre-crash time accuracy −0.1 to +1.0 s |
| R2 | NHTSA final rule, 89 FR 102810 (Dec 2024); 2025 proposal and 2026 rule (NHTSA-2025-0050) | Pre-crash recording goes from **5 s at 2 Hz to 20 s at 10 Hz**; compliance delayed and phased in (small-volume makers from 1 Sep 2032) |
| R3 | UN R160 (EDR), EU 2021/1215, EU 2021/389; GRVA EDR/DSSAD listings (2025–2026) | EDR data must survive power loss in non-volatile memory; a 03 series is being drafted, including **driving-mode transition information** |
| R4 | UN R157 (ALKS), TRL ADS regulatory summary | **DSSAD** (data storage for automated driving) records the **interactions between the system and the driver**: transitions, take-over requests, overrides, fallbacks; a wider event set than a crash EDR |

## 2. Why Icarus needs one

Icarus's events are **transitions**, not crashes: engage, ramp-out on override, disengage on a check, guard trip, relay proof-test failure. DSSAD's idea (R4) fits better than a crash EDR. The questions after an event are always the same: what were VT3/VT6 and the applied Δ, what did each check see, what did the driver do, how fast did the relays release.

## 3. Proposed design (for the user's review)

| Item | Proposal |
|---|---|
| Triggers | Any disengage that wasn't requested by the planner; override (fast or soft path); guard trip; SM-08 / SDIF mismatch; watchdog or self-test failure; EPS lamp on while engaged; NEP or VSP loss while engaged (docs/90, 95) |
| Window | **2 s before and 1 s after** the trigger: long enough to cover docs/70's 300 ms soft override and the ramp-out, short enough to keep in RAM |
| Rate and channels | **1 kHz** (the safety tick) for RAW3, RAW6, EPS3, EPS6, Δ commanded, Δ applied, the guard D3/D6/SDIF readbacks, each check's flag, relay coil states; **100 Hz** for SAS angle and rate, VSP, NEP, Vcc2, VBAT, the CAN command counter and attention bit (docs/79) |
| Size | About 10 fast channels × 16 bit × 3,000 samples ≈ 60 kB, plus slow channels. That's **more than half of the F280049C's ~100 KB RAM**, too much alongside the firmware. Cut it: 1 s pre / 0.5 s post, or 500 Hz on the slower-moving channels, brings it to ~15–20 kB. CH-B (TMS570LS0432, 32 KB RAM) keeps a much smaller copy of its own view |
| Storage | Frozen on trigger, then written to **non-volatile** memory (flash emulation, docs/12) or, more simply, sent to the logger's SD card over the diagnostic CAN frame (docs/12 `ICARUS_DIAG`) or the AUX link |
| Metadata | Firmware and calibration-block CRCs (docs/76), the EPS unit identity (docs/98), time since key-on, an event counter |
| Use | Every event file goes through the replay harness (docs/71), so an event on the road becomes a regression test |

Writing to flash must never delay the safety reaction: freeze first, write later, at low priority (docs/46).

## Sources

- US EDR: [49 CFR 563 (Cornell LII)](https://www.law.cornell.edu/cfr/text/49/part-563), [§ 563.7](https://www.law.cornell.edu/cfr/text/49/563.7), [CFR 2011 part 563](https://www.govinfo.gov/content/pkg/CFR-2011-title49-vol6/pdf/CFR-2011-title49-vol6-part563.pdf), [CFR 2023 part 563](https://www.govinfo.gov/content/pkg/CFR-2023-title49-vol6/pdf/CFR-2023-title49-vol6-part563.pdf), [final rule Dec 2024 (89 FR 102810)](https://www.govinfo.gov/content/pkg/FR-2024-12-18/html/2024-29862.htm), [2026 rule](https://www.govinfo.gov/content/pkg/FR-2026-05-18/html/2026-09849.htm), [2025 proposal](https://www.govinfo.gov/content/pkg/FR-2025-11-28/pdf/2025-21506.pdf), [2006 rule](https://www.govinfo.gov/content/pkg/FR-2006-08-28/html/06-7094.htm), [NHTSA EDR benchmarking](https://www.nhtsa.gov/document/nhtsa-crash-investigation-sampling-system-event-data-recorder-data-element-benchmarking)
- UN: [R160 documents (GlobalAutoRegs)](https://globalautoregs.com/rules/210/documents), [EU 2021/1215](https://eur-lex.europa.eu/eli/reg/2021/1215/oj/eng), [EU 2021/389](https://eur-lex.europa.eu/eli/reg/2021/389/oj/eng), [EU 2021/993](https://eur-lex.europa.eu/eli/reg/2021/993/oj/eng); TRL, [regulatory preparation for ADS approval](https://www.trl.co.uk/Uploads/TRL/Brochures/Regulatory%20preparation%20for%20ADS%20approval_Summary.pdf)
- Repo: docs/12, 46, 61, 70, 71, 76, 79, 90, 92, 95, 98, 103; `data_capture/AUX_LINK.md`
