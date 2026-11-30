# 95: IMA auto-stop and the EPS: what happens to Icarus when the engine stops while rolling

Research from the Insight service manuals plus web sources, 2026-11-20 (research loop; queue empty). No doc covered the Insight's **auto-stop**, although the EPS uses the engine-speed signal (NEP) and the motor relay closes only after the engine starts (docs/41 P1). **Finding: on the manual Insight the engine stops while the car is still rolling, and the EPS has a documented lamp rule for that case. This bears on the engage envelope (SW-02, FSR-08), not on Δmax or the FTTI; the envelope rule in §3 is for the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| A1 | Honda, *2000–06 Insight Electrical Power Steering*, general description (local copy) | "Even though the system is operating normally, the EPS indicator will come on" when **engine speed ≤ 280 rpm and vehicle speed ≥ 6.2 mph (10 km/h) for 3 s**, and when the car is (nearly) stopped with the engine ≥ 2,000 rpm for over 6 minutes. A fault with the lamp on turns **power assist off** |
| A2 | Same manual, DTC table | **DTC 23: engine speed signal** circuit problem (shares a troubleshooting page with DTC 22, VSS) |
| A3 | Honda, *2000–06 Insight IMA System*, auto-stop section (local copy) | The ECM stops the engine "when the vehicle comes to a stop" under listed conditions (warm engine, > 2 min after start, charge OK, no heavy electrical load, accelerator released, no MIL, …). It restarts on: shifting into gear with the clutch pressed (M/T), accelerator with clutch pressed, brake released, vehicle moving with light braking (CVT) |
| A4 | Insight owner's manual, *conditions for engine shutdown* (manualsdir, ManualsLib pp. 52–53) | On the **M/T**, idle stop typically triggers **below 19 mph (30 km/h) while decelerating** in a gear other than 1st, with the clutch disengaged or in neutral: **the engine stops while the car is still rolling** |
| A5 | Owner forums (EcoModder, electricvehicleforums, 99mpg FAS write-up) | Owners confirm auto-stop at up to ~19–20 mph with clutch in or in neutral; some modify it ("FAS") to stay off at higher speeds. Anecdotal; modified cars differ |
| A6 | USPTO 9043119 (idle-stop control device), 8082079 (vehicle control apparatus) | Other makers **turn EPS assist off when entering idle stop**, and let the EPS forbid idle stop when steering torque or motor speed is out of range. Generic, not the Insight |

## 2. What this means for Icarus

- On an M/T Insight, a coast-down from below 19 mph with the clutch in gives **NEP = 0 while VSP > 6.2 mph**. After 3 s the EPS lamp comes on (A1) and assist presumably stops, then returns when the engine restarts. **That's normal operation, not a fault.**
- **During auto-stop with Icarus engaged:** if assist stops, the overlay has nothing to act through (the steering just gets heavy). The risk is the **restart**: the IMA motor cranks (a 12 V dip, docs/23), the EPS re-arms, and assist comes back **with the overlay already applied**, a step in assisted torque the driver didn't ask for.
- The lamp-on also trips SW-02's "EPS lamp off" condition, so Icarus disengages, **but only after the 3 s rule fires**; before that, the EPS may be in an undefined state with the engine stopped.
- The VSP/NEP logger (docs/61) can show how often this happens on real drives.

## 3. Proposals (for the user's review)

1. **Engage envelope:** add **NEP present** (engine running, e.g. > 500 rpm) as an engage condition, and **disengage on NEP loss** within the speed-plausibility debounce (docs/30). Icarus then never holds an overlay through an auto-stop.
2. **Re-arm only after a settle time** following any engine restart (lamp off and RT+ on for N seconds, docs/41 U11), never automatically mid-restart.
3. **Or a minimum engage speed above 20 mph**, which keeps the overlay out of the auto-stop speed range on a stock car (but not on FAS-modified cars; rule 1 covers both).
4. **Bench:** the NEP channel on the bench Feather (docs/14) can reproduce "NEP stops while VSP runs" to see when the lamp comes on and what assist does, in pass-through only (docs/42 erase rules apply if a code sets).

## Sources

- Honda service information (local copies of the 2000–06 Insight manual): *Electrical Power Steering* (also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf)), *IMA System* (auto-stop section); [power steering section](https://downloads.laboratoryb.org/insight/power_steering.pdf)
- Insight owner's manual: [conditions for engine shutdown (manualsdir)](https://www.manualsdir.com/manuals/93585/honda-insight.html?page=53), [ManualsLib p. 52](https://www.manualslib.com/manual/69227/Honda-Insight.html?page=52), [p. 67](https://www.manualslib.com/manual/69227/Honda-Insight.html?page=67)
- Owner reports: [EcoModder, keeping the engine off](https://ecomodder.com/forum/showthread.php/anyway-keep-insights-engine-off-without-pushing-clutch-30391-print.html), [EcoModder post](https://ecomodder.com/forum/518978-post27.html), [electricvehicleforums, 5-speed auto stop](https://electricvehicleforums.com/forums/hch-i-specific-discussions-50/5-speed-auto-stop-14216), [99mpg FAS system](https://99mpg.com/mima/thefassystem/); [Wikipedia, Honda Insight](https://en.wikipedia.org/wiki/Honda_Insight); [The Drive, first-gen fine print](https://www.thedrive.com/article/9386/first-generation-honda-insight-the-fine-print)
- Patents: [USPTO 9043119](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9043119), [USPTO 8082079](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8082079)
- Repo: docs/03 (FSR-08), 04 (SW-02), 14, 23, 30, 41, 42, 61
