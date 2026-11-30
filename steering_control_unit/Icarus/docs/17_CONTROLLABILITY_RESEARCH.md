# 17: Controllability of a stuck overlay: what the literature says

Desk research, 2026-11-18. It answers the HANDOFF item "is a stuck Δmax controllable?" as far as published data can. It gives **targets in N·m and ms**; turning them into volts needs the bench volts-per-N·m from gate G1 (docs/14). Nothing here replaces the in-car C-tests in docs/02.

## 1. Why torque is the right unit

With the overlay stuck at Δ, the EPS sees "driver torque + Δ". A driver who holds the car straight cancels it by applying −Δ through the torsion bar. So the **hold torque at the wheel equals Δmax expressed in sensor N·m**, at any speed and whatever the EPS assist gain (docs/14 §3). The assist gain decides how fast the car moves *hands-off*; the hold torque decides whether a driver can stop it.

## 2. Findings

| # | Source | Finding | Use for Icarus |
|---|---|---|---|
| F1 | UN R79 (Rev. 3, Amend. 2), §5.1.6.2.8 and the ACSF Category C override clause | "The steering control effort necessary to override the directional control provided by the system shall not exceed **50 N**." | Absolute ceiling on override effort, measured at the rim. At an assumed ~0.18–0.19 m rim radius (**measure the Insight wheel**) that's about **9–9.5 N·m**. A regulatory pass mark for a working system, not a controllable *fault* level |
| F2 | UN R79, §5.6.4.4 (lane change, Category C) | System-induced lateral acceleration ≤ **1 m/s²** above curve demand; **lateral jerk ≤ 5 m/s³**, as a 0.5 s moving average | Benchmark for SG5 (overlay rate) and for a hands-off check of a stuck Δmax at speed |
| F3 | Benderius, Chalmers PhD thesis 2014, ch. 4 (VTI Sim IV, 16 drivers incl. 12-year-olds) | Unexpected **1 N·m and 3 N·m** fixed-torque steps, 1 s long. Drivers' stretch reflex fires **~50 ms** after onset; deliberate (cognitive) correction starts **~200 ms**; drivers "automatically and unknowingly tend to resist an applied torque", using about a fifth of maximum grip effort | A stuck torque in the low-N·m range is reflexively resisted, even by distracted drivers. Reaction-time anchors for the FTTI |
| F4 | Same thesis, summarising an earlier VTI study | A strong **9.9 N·m** intervention avoided a few collisions but **some drivers lost control** | Near the F1 ceiling, controllability breaks down. Keep well below it |
| F5 | Shared-steering LKA study, *Int. J. Industrial Ergonomics* 2021 | **3 N·m** felt highly disturbing; the model's preferred intervention was **2.32 N·m** | Upper bound for torque that a driver accepts as "normal"; above it, expect startle |
| F6 | arXiv 2204.06768 (attack study of openpilot) | openpilot is designed so a driver overrides it with **less than 3 N·m** of extra torque | Shipping open-source practice lands at the same ~3 N·m |
| F7 | openpilot `docs/SAFETY.md` | Lateral limits from ISO 11270 / ISO 15622 "translate to **0.9 s** of maximum actuation to achieve a **1 m** lateral deviation" | Hands-off check: a stuck Δmax at speed shouldn't move the car 1 m in under ~0.9 s |
| F8 | NHTSA DOT HS 812 575 (2018), generic EPS, SG 1 | "Prevent unintended self-steering… **ASIL D**", explicitly including "electrical steering stuck at a non-zero torque output" and "steering in the wrong direction (e.g., torque sensor)". Safe state "**100 ms** is considered by some manufacturers"; watchdog 300 ms; "for many serious malfunctions, these FTTIs are significantly less than one second" | Confirms Icarus's SG1 rating (ASIL D) and its ≤ 20 ms reaction target; 100 ms is an industry-typical FTTI placeholder |
| F9 | Switkes & Gerdes, IFAC 2007 (via secondary summary; full text paywalled) | In-car highway study, 18 drivers: responses to **slow ramps didn't depend on final amplitude**; responses to **steps were faster** than to ramps; no age effect | A slow-creeping fault is the sneakier one. Detection must not rely on the driver feeling a step |

## 3. What this means for Δmax and the FTTI

- **Target hold torque: Δmax ≤ about 3 N·m** (sensor-equivalent). F3, F5 and F6 agree: reflexively resisted, at the edge of "disturbing", the level a production-style driver aid uses. F4 and F1 put the loss-of-control region near 9–10 N·m, so 3 N·m keeps a ~3× margin.
- **Lower bound from the EPS itself:** docs/14 measured a flat assist band of ±0.2 V around 2.505 V. If the torsion bar spans roughly 8–10 N·m over 1.3 V (scale guess in docs/14, unmeasured), the dead band is ~1.2–1.5 N·m and full assist arrives at ~4–5 N·m. A 3 N·m limit (~0.4–0.5 V on that guess) clears the dead band and stays under saturation. **This only holds once G1 gives the real V/N·m.**
- **FTTI placeholder of 100 ms is consistent with the literature** (F8). Reflex resistance starts at ~50 ms and cognitive correction at ~200 ms (F3), so a 20 ms fault reaction ends the fault before the driver has consciously reacted.
- **Rate (SG5):** steps get the fastest driver response (F9), and slow ramps the weakest. Icarus's override detection (SW-03) and the guard checks must catch a ramping Δ as well as a step; don't count on the driver noticing.
- **Hands-off sanity check at speed:** with Δmax applied and no driver, the car should take longer than ~0.9 s to drift 1 m (F7) and stay under ~1 m/s² extra lateral acceleration and 5 m/s³ jerk (F2). That ties Δmax to the EPS assist curve at road speed and to the open question of what the EPS does with **VSP lost** (if it falls back to parking-level assist, run this check at that gain).

## 4. Measurements this adds to the bench plan

1. **Insight steering-wheel rim radius** (tape measure). Converts F1's 50 N into N·m.
2. **V per N·m** (already gate G1, docs/14 phase 1b). Converts the 3 N·m target into volts.
3. **Assist torque vs Δ at 0 mph, at road-speed VSP values, and with VSP removed.** Gives the hands-off response for the F2/F7 check.
4. **In-car C-test, later:** a driver holding against a bench-verified Δmax, at low speed first, with the kill switch.

## Sources

- UN Regulation No. 79, Rev. 3 Amend. 2: [consolidated text (MarkLines)](https://www.marklines.com/statics/unece/pdf_201901/R079r3am2e.pdf); amendment history at [globalautoregs.com](https://globalautoregs.com/rules/90/documents?year=2017)
- O. Benderius, *Modelling driver steering and neuromuscular behaviour*, PhD thesis, Chalmers 2014: [PDF](https://publications.lib.chalmers.se/records/fulltext/205699/205699.pdf)
- *Shared steering control: How strong and how prompt should the intervention be for a better driving experience?*, Int. J. Industrial Ergonomics 2021: [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0169814121001311)
- *Strategic Safety-Critical Attacks Against an Advanced Driver Assistance System*: [arXiv 2204.06768](https://arxiv.org/pdf/2204.06768)
- openpilot safety document: [docs/SAFETY.md](https://github.com/commaai/openpilot/blob/master/docs/SAFETY.md)
- NHTSA, *Functional Safety Assessment of a Generic Electric Power Steering System With Active Steering and Four-Wheel Steering Features*, DOT HS 812 575, 2018: [ROSA P PDF](https://rosap.ntl.bts.gov/view/dot/74681/dot_74681_DS1.pdf)
- Switkes, Gerdes et al., *Driver response to steering torque disturbances: a user study on assisted lanekeeping*, IFAC 2007: [ScienceDirect abstract](https://www.sciencedirect.com/science/article/pii/S1474667015319327); amplitudes not read (paywalled)
