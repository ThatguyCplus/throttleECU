# 78: Verifying controllability: the RESPONSE 3 "20 of 20" test and lane-support test scenarios

Desk research plus arithmetic, 2026-11-19 (research loop; queue empty). docs/02 and docs/17 **rate** controllability (C classes) from literature. This doc covers how the rating is normally **shown by test**, and what a scaled version could look like for Icarus. **The controllability evidence is what justifies Δmax and the FTTI, so the plan in §3 needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| R1 | ADAS Code of Practice (PReVENT RESPONSE 3, ACEA 2009), as cited by MDPI *Information* 12(10):410 and a German ISO 26262 analysis (Springer ch. 7) | Final proof of controllability with **naive subjects**: if **20 of 20 valid subjects** meet the pass criterion, infer **85 % controllability** in the population (95 % confidence). Proposed as the example for **C2**; statistical proof of C1 is considered too demanding |
| R2 | MDPI 12(10):410 (binomial analysis) | Criticises the rule: 20/20 gives a **lower** population level than 85 % under some assumptions, and **any failure** in the sample sharply raises the sample size needed |
| R3 | L3Pilot Code of Practice (D2.3), AustriaTech Code of Practice 2022, VDA/DIN steer-by-wire safety study | RESPONSE 3 is the predecessor of the automated-driving codes; steer-by-wire work defines **valid data records** and controllability tests for steering faults (details not visible in the free text) |
| R4 | Euro NCAP LSS protocols (v2.0, v3.0.2, v4.3), ESV 25-000289 (ELK test development), OxTS | Lane-support tests drive surveyed lanes (LKA at about **72 km/h**, per OxTS) and induce drifts at a **set of lateral velocities**; the measure is **distance to lane edge** (DTLE) at the tyre. ELK adds road-edge, oncoming and overtaking cases. The velocity tables weren't visible in the search snippets: read them from the v4.3 protocol before use |

**Arithmetic (R1):** if the true share of drivers who cope were 85 %, the chance that 20 of 20 pass by luck is 0.85²⁰ ≈ **3.9 %**, hence the 95 % confidence. With one failure in 20, you'd need about 30 subjects with no further failures to make the same claim (R2's point).

## 2. What this means for Icarus

- docs/02 rates the main hazards with controllability classes taken from literature (docs/17: stuck-torque studies, openpilot's < 3 N·m override). The **ASIL argument rests on those classes**. A one-person project can't run a 20-naive-driver study, so the rating stays a **literature argument**, and the safety case (docs/64) should say so plainly.
- That has a consequence: with no own C-class evidence, **Δmax should stay at or below the values the literature actually tested** (docs/17, docs/45 production LKA torque limits), and the FTTI shouldn't be stretched beyond the studied cases. Any proposal to raise Δmax would need new evidence.
- The lane-support test idea (R4) is still useful as **test design**: fixed lateral velocities and a DTLE measure give repeatable cases for the fault-injection drives.

## 3. Scaled verification plan (proposal, user's review)

1. **Closed area, single experienced driver first** (the user), following docs/36's stages: inject the fault cases from docs/58 (stuck Δmax each way, step, slow ramp, oscillation) via the bench-fault firmware hooks, at increasing speeds.
2. **Measure, don't judge:** lateral offset (DTLE-style, from video or GNSS), peak yaw rate and lateral acceleration, time to driver response (from the override detector, docs/70), and the ≤ 2 m/s² hands-off criterion from docs/22.
3. **Pass rule for each case:** the driver keeps the car within a lane-width budget (for example, the tyre stays ≥ 0.3 m inside the lane edge, to be set) with no unusual effort. Any failure stops the stage, and the case is analysed before going on.
4. **A few naive drivers** later (e.g. 3–5 friends, briefed only as passengers would be): not a statistical proof, but a check that the experienced driver isn't the only one who copes. Record it as **supporting evidence, not C-class proof**.
5. Run each case first in the replay harness (docs/71) and the vehicle-dynamics model (docs/22) to predict the offset, then compare with the drive; a result more than 30 % worse than predicted stops the stage (docs/14 rule).

## Sources

- MDPI, [*Information* 12(10):410](https://www.mdpi.com/2078-2489/12/10/410); Springer, [ISO 26262 controllability chapter (mirror)](https://springerlink.bibliotecabuap.elogim.com/chapter/10.1007/978-3-642-36455-6_7); [ACEA ADAS Code of Practice](https://n.gst.elementfx.com/dl/code-of-practice-for-the-design-and-evaluation-of-adas-acea)
- L3Pilot, [Code of Practice D2.3](https://www.L3Pilot.eu/fileadmin/user_upload/Downloads/Deliverables/Update_26072021/L3Pilot-SP2-D2.3-Code_of_Practice_for_the_Development_of_Automated_Driving_Functions-v1.1_for_website.pdf), [final-event presentation](https://www.L3Pilot.eu/fileadmin/user_upload/Downloads/Final_Event/13102021/L3Pilot_Final_Event_presentation_06_Yves_Page_20211013.pdf); AustriaTech, [Code of Practice 06/2022](https://www.austriatech.at/assets/Uploads/Fokusseiten/Kontaktstelle-Automatisierte-Mobilitaet/Dokumente/3690808093/Code-of-Practice_EN_062022.pdf); [TRL study for the EC](https://circabc.europa.eu/sd/a/a5dabfcc-4526-4068-aa70-6c56597e110a/TRL%20study%20assessment%20and%20certification%20of%20automated%20vehicles%20final.pdf); VDA, [steer-by-wire safety requirements](https://vda.de/dam/jcr:43ac4ea3-b85c-43a0-b7fa-aab8c704733d/Standardization-Project%20Safety%20requirements%20for%20Steer-by-Wire-Steering%20Systems.pdf)
- Euro NCAP: [LSS protocol v4.3](https://www.Euroncap.com/media/79865/euro-ncap-lss-test-protocol-v43.pdf), [v3.0.2](https://cdn.euroncap.com/media/64973/euro-ncap-lss-test-protocol-v302.pdf), [v2.0](https://cdn.euroncap.com/media/29410/euro-ncap-lss-test-protocol-v20.pdf), [ELK test development (ESV 25-000289)](https://cdn.euroncap.com/media/53194/25esv-000289.pdf); [OxTS](https://www.oxts.com/?p=15121)
- Repo: docs/02, 14, 17, 22, 36, 45, 58, 64, 70, 71
