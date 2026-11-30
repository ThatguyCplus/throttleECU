# 79: Driver attention monitoring (eyes, not just hands)

Desk research, 2026-11-19 (research loop; queue empty). Assumption A6 (docs/01) says the driver supervises at all times, and docs/25 notes that torque-based hands-on detection is weak and "can support the driver monitoring". No doc says what that monitoring is. **The HARA's controllability classes assume an attentive driver (docs/02, 17, 78). This doc doesn't change Δmax or the FTTI, but where the attention check lives and how reliable it is bears on those assumptions, so §3 is for the user's review.**

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| M1 | IIHS partial-automation safeguard ratings (2022 announcement; 2024 first results) | For a **good** rating a system must monitor **both gaze and hand position**, use **multiple, rapidly escalating alert types**, and **slow and stop the car** if the driver doesn't respond. Also: driver-confirmed lane changes, no use with seat belt unfastened or with AEB/lane-departure prevention off. Of **14 systems tested in 2024, only one rated acceptable**; none met all monitoring requirements; many reminders came **too late and too weak** |
| M2 | UN R171 (DCAS), EU 2024/2689; GRVA 02-series draft (GRVA/2026/4, for the June 2026 WP.29 vote; adoption not confirmed) | DCAS must monitor **hands-on and eyes-on**, escalate warnings, and bring the vehicle to a **safe stop** if the driver stays unavailable. Draft criteria: visual disengagement of **more than 2 s**; glances at the dashboard count for at most 3 s. The regulation notes that **cognitive** disengagement can't be measured directly |
| M3 | comma.ai safety docs; openpilot DM tests (qodo summary); an old v0.5-era openpilot page (unofficial) | openpilot runs camera-based DM with **attentive / distracted / invisible** states and **pre-warning → prompt → terminal** alerts; red (terminal) persists until disengagement. Old unofficial timings: beep after **~4 s** eyes off road, disengage after **~6 s**. comma asks forks not to disable or weaken DM |
| M4 | AAA driver-monitoring fact sheet (2022); USDOT *Using driver state detection in automated vehicles* | Camera (often infrared) gaze tracking outperforms torque-based hands-on as an attention measure; both have failure modes (sunglasses, a hand resting without attention) |

## 2. What this means for Icarus

- **Icarus can't see the driver's eyes.** It sees torque (docs/25, 70) only. Eye monitoring has to live in the **planner device** (a camera-equipped openpilot-style unit, or a separate DMS).
- That puts the attention check in a component outside Icarus's safety boundary, likely **QM**. So the **ASIL argument must not depend on it**: controllability in the HARA is argued from fault size (Δmax) and driver reaction to a **noticed** fault, with attention monitoring as supporting evidence only.
- Icarus also can't **slow the car** (no brake or throttle authority). The IIHS/R171 "slow to a stop" escalation isn't available. The realistic final step is: escalating alerts → ramp Δ to zero → stay disengaged until the driver re-arms (docs/35).

## 3. Proposal (for review)

1. **Planner side:** eye-and-hands monitoring with escalating alerts. Starting point: visual warning at ~2 s eyes off road (R171 draft), audible at ~4 s, **ramp-out and disengage at ~6 s** (old openpilot values). Not a safety function; tune with data.
2. **Attention bit in the command:** add a 1-bit "driver attentive" flag to the docs/44 frame. Icarus treats **flag false** like a planner-requested ramp-out: Δ → 0 at the U8 slew, then disengage. Icarus doesn't trust a **true** flag for anything (it can't verify it).
3. **Icarus's own hands-on check stays** (docs/25): a long run with torque stuck in the rest band (no driver micro-corrections) adds its own warning, independent of the planner. This covers a planner whose DMS has silently failed.
4. **Engage conditions (IIHS-style):** seat belt fastened if the signal is readable on the Insight; the driver re-arms after any attention disengagement; no engagement while the planner reports its DMS camera blocked or degraded.
5. **Safety case (docs/64):** record that attention monitoring is outside the safety element, list A6 as an operating rule, and keep the C-class argument independent of it (docs/78).

## Sources

- IIHS: [partial automation safeguards ratings](https://iihs.org/ratings/partial-automation-safeguards/), [rating announcement](https://www.iihs.org/news/detail/iihs-creates-safeguard-ratings-for-partial-automation); PropertyCasualty360, [first results (2024)](https://propertycasualty360.com/2024/03/13/most-partial-automation-driving-systems-lack-proper-safeguards-iihs-reports/?amp=1); [IIHS bibliography 2312](https://iihs.org/api/datastoredocument/bibliography/2312), [2344](https://www.iihs.org/api/datastoredocument/bibliography/2344)
- UN R171 / DCAS: [EU 2024/2689](https://eur-lex.europa.eu/eli/reg/2024/2689/oj), [CCAM blog, DCAS adopted](https://www.connectedautomateddriving.eu/blog/new-dcas-regulation-adopted-by-unece/), [GlobalAutoRegs R171 documents](https://globalautoregs.com/rules/269/documents?year=2024), [GRVA document 42636](https://globalautoregs.com/documents/42636), [42637](https://globalautoregs.com/documents/42637), [41343](https://globalautoregs.com/documents/41343); UL, [ADAS and compliance](https://www.ul.com/resources/how-adas-reshaping-vehicle-safety-compliance)
- openpilot: [comma.ai safety](https://docs.comma.ai/SAFETY/), [safety concepts](https://docs.comma.ai/concepts/safety/), [DM test summary (qodo)](https://tests.qodo.ai/repos/commaai/openpilot/test/4195), [old DM page (unofficial mirror)](https://trusting-allen-e2d51a.netlify.com/driving/driver-monitoring.html)
- AAA, [driver monitoring fact sheet](https://newsroom.aaa.com/wp-content/uploads/2022/01/Driver-Monitoring-Fact-Sheet-Automotive-Engineering-February-2022.pdf); USDOT, [driver state detection](https://rosap.ntl.bts.gov/view/dot/42273/dot_42273_DS1.pdf)
- Repo: docs/01 (A6), 02, 17, 25, 35, 44, 64, 70, 78
