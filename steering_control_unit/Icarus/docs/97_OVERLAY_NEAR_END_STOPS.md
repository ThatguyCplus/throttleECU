# 97: The overlay near the steering end stops

Research from the Insight EPS manual (local copy), patents and openpilot reports, 2026-11-20 (research loop; queue empty). The bench showed **end-stop plateaus at about 1.2 V and 3.8 V** on both lines (docs/14 §2.1) and rule **R6: the EPS side must stay inside 1.2–3.8 V**. No doc asks what the overlay does when the wheel is at or near a lock. **Two findings bear on R6 and on the override ramp-out timing: user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| E1 | Honda, *2000–06 Insight EPS* (local copy), DTC 42/45 and 43 | **DTC 42/45 "motor driven current"** and **DTC 43 "motor driven current excessively high"**: both reproduced by turning **lock to lock several times and waiting ≥ 10 s**; the manual's checks then go to wiring and the control unit. Not in the latching list (11, 15, 16, 17, 18, 67) |
| E2 | Delphi US 6408235 / EP 1216438 (end-of-travel impact management) | Production EPS **reduces assist near the end of travel** from position, rate and distance to the stop, to protect the gear |
| E3 | US 10011295 (Nissan-style electronic stopper), CN 103863385A, US 10144449, US 12227234, US 6796400 | Near the rack end: cut assist in the driver's direction, apply an **angle-dependent gain**, or **cap the current** after detecting the impact |
| E4 | docs/28 R4 (US 6548975) | A stalled motor pushing against a stop is protected by a duty-cycle current limit; thermal derating follows |
| E5 | sunnypilot issue 253 (2020 RAV4) | An LKA stack tripped an EPS **fault at full lock during U-turns** when the driver kept force on the wheel; letting it go slack before the lock avoided it |
| E6 | comma.ai, *safer control of steering* | Rate and authority limits belong close to the actuator, scaled with speed; an external angle sensor isn't a safety-grade input |

Whether the 2000–06 Insight EPS has any end-of-travel logic isn't documented.

## 2. What it means for Icarus

**(a) Exceeding the plateau during an override ramp-out (R6).** At a lock the driver's own torque already puts the line at the plateau (~1.2 or 3.8 V). Icarus disengages above T_on (docs/70), but the overlay then **ramps out**, within 200 ms (FSR-06). A fast turn into the stop reaches the plateau at up to **24 V/s** (docs/14 bench peak), so the line can reach 3.8 V while most of Δ is still applied. With Δ in the same direction, the EPS input goes **past the plateau**, to a value the real sensor never produces, which is a candidate for the **latching** range codes DTC 11/15/16 (docs/19).

**(b) Overlay into a stop.** With Δ toward a lock and the rack at the stop, the EPS drives a stalled motor: high current, heating and possibly DTC 43 (E1, E4). A production EPS might fade assist there (E2, E3); the Insight's may not.

**(c) Lane keeping never needs it.** Lane keeping at speed uses small wheel angles; near-lock angles happen only at parking speeds, which are outside the engage window.

## 3. Proposals (for the user's review)

1. **R6 clamp in firmware:** each tick, limit the commanded Δ so that RAW + Δ stays inside a margin of the **measured plateaus** (e.g. 1.3–3.7 V); when RAW approaches a plateau, Δ in that direction goes to zero **at once**, not at the normal slew. This makes the ramp-out direction-aware: Δ that adds to the driver's direction is cut first.
2. **Angle window:** disengage (or fade Δ to zero) when |SAS angle| exceeds a value lane keeping never needs (to be set from V0 data, e.g. well under one turn), and never command Δ toward a lock within that window. SAS isn't safety-grade (E6), so this is a functional limit, with the R6 clamp as the backstop.
3. **Optional hardware backstop:** a clamp on each OVL output at the plateau levels would make R6 hold without firmware. It interacts with the docs/43 accuracy budget and the docs/85 line-to-line DFA (a shared clamp reference would couple the lines), so evaluate it carefully at the next schematic revision.
4. **Bench:** after any overlay session near the stops, run the manual's lock-to-lock check and read codes (docs/67 decoder), as for DTC 67 (docs/96).

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, DTC 42/45 and 43 procedures (local copy; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- End-of-travel patents: [US 6408235](https://patents.google.com/patent/US6408235), [EP 1216438](https://patents.google.com/patent/EP1216438), [US 10011295](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10011295), [US 10144449](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10144449), [US 6796400](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6796400), [CN 103863385A](https://patents.google.com/patent/CN103863385A/en), [US 12227234](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12227234), [US 6073721](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6073721), [EP 0962377](https://data.epo.org/publication-server/rest/v1.2/patents/EP0962377NWB1/document.xml)
- openpilot: [sunnypilot issue 253](https://www.github.com/sunnypilot/sunnypilot/issues/253), [comma.ai, safer control of steering](https://blog.comma.ai/safer-control-of-steering/), [openpilot issue 474](https://github.com/commaai/openpilot/issues/474), [Subaru car controller](https://docs.comma.ai/_modules/selfdrive/car/subaru/carcontroller.html), [Torque Interceptor 2, torque limits](https://moretorques-organization.gitbook.io/torque-interceptor-2/achieving-functional-safety/torque-limits)
- Repo: docs/14 (§2.1 plateaus, R6, slew peak), 19, 28, 43, 67, 70 (FSR-06 ramp-out), 85, 96
