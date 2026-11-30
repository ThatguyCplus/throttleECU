# 19: How the EPS checks VT3 and VT6, and how big a mismatch it tolerates

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: it bears on ε_diff (docs/14 R5, FSR-03) and on how Icarus can fail without latching DTC 11/15/16.**

## 1. Findings

| # | Source | Finding | Use for Icarus |
|---|---|---|---|
| T1 | Insight service manual, EPS section, pp. 12 and 19 | DTC 11 = VT3, DTC 15 = VT6, DTC 16 = "a problem with the **average** of voltage for torque sensor VT3 and VT6". The check procedure is "clear the DTC, start the engine, **wait at least 10 seconds**". No thresholds or set times are given | The EPS runs a per-channel check and a pair check. The manual gives no numbers, so ε_diff and the time budget must come from the bench (docs/14 phase 5) |
| T2 | Showa EP 1167939 A2 (filed 2001, priority JP 2000-199206, 30 June 2000): abnormal-state detection for an inductive torque sensor | Two coils with opposite inductance change feed four buffered sub-voltages; two differential amplifiers make **two main outputs M1 and M2 that both rise with right torque** (M1 drives the motor, M2 is for diagnosis). The ECU checks that **M1 − M2 stays within an allowed range**, otherwise it stops motor control. A further map check of the sub-voltages catches a single rectifier fault that M1 = M2 would miss. **No numeric thresholds or times are published**; the band is "narrow to a level that an erroneous detection is not generated" | Same maker, same era and the same structure as the Insight sensor: it explains why VT3 and VT6 measured in phase (docs/14). A two-output Showa ECU checks the **difference**, so an in-phase Icarus offset that keeps VT6 − VT3 unchanged is what the EPS expects. Icarus's own SDIF check mirrors the EPS's |
| T3 | JTEKT EP 1679246 (main/sub torque sensors) | A main/sub **difference above a preset threshold** marks the main sensor failed and prohibits assist; one variant learns the average |difference| at assembly and stores it in EEPROM to set the threshold | Thresholds are per-unit calibrated, so the Insight's tolerance may differ between cars: measure on the car Icarus will go in |
| T4 | Toyoda/JTEKT US 7559405 | Each output valid only between **0.5 and 4.5 V**; a fault is confirmed only if it persists for a **predetermined time** (not stated) | Icarus must keep both lines inside 0.5–4.5 V even in a fault; the bounded overlay (±0.18 V on a 1.2–3.8 V signal) does |
| T5 | Honda US 9194757 B2 (priority 2013, magnetostrictive sensor) | VT3 is the differential of VT1 and VT2; the ECU flags a malfunction when **VT1 + VT2 leaves a threshold range** | Explains Honda's "average" wording for DTC 16: on the later sensors the pair check is a sum of opposite-moving halves. The Insight's own pair (in phase) behaves like Showa's M1/M2, so its "average" check is most likely a difference or mutual-plausibility check. **Inference, to confirm on the bench** |

## 2. What this means

- **Confirmed by the literature, not just the bench:** Showa-era two-output sensors give two same-direction outputs, and the EPS checks they agree. Icarus rev 1.1 (same offset on both lines, SDIF check) is the right architecture.
- **Not found anywhere:** the mismatch size and the confirmation time that set DTC 11/15/16 on the Insight. JTEKT and Toyoda patents say "preset threshold" and "predetermined time" without numbers, and calibrate thresholds per unit. **These stay bench measurements** (docs/14 phase 5: offset one line by 10–160 mV, shorten from 1 s down to 5 ms).
- **Provisional ε_diff of 15 mV (docs/14 R5) has no support in the literature yet**, only the measured ±13 mV of the healthy pair. Keep it until phase 5.

## 3. Sources

- Honda, *2000–06 Insight Electrical Power Steering*, pp. 12, 19 (local copy `Desktop/Honda-Insight-2000-2006/electrical_power_steering.pdf`; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- Showa Corp., EP 1167939 A2, *Abnormal state detecting apparatus of torque sensor*: [EPO](https://data.epo.org/publication-server/rest/v1.2/patents/EP1167939NWA2/document.html)
- JTEKT, EP 1679246, *Electric power steering system*: [EPO](https://data.epo.org/gpi/EP1679246A2)
- US 7559405, *Controller for electric power steering device*: [USPTO](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7559405)
- Honda, US 9194757 B2, *Magnetostrictive torque sensor and electric power steering device*: [Google Patents](https://patents.google.com/patent/US9194757B2/en)
