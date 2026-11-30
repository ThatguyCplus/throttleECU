# 77: A 20-year-old EPS: which assumptions ageing could break

Desk research, 2026-11-19 (research loop; queue empty; no doc looked at ageing). The Insight's EPS dates from 2000–06. Every number Icarus uses (centre 2.505 V, dead band ±0.2 V, cliff 0.6–0.7 V, in-phase VT3/VT6) was measured on **one bench unit** (docs/14). **§3 proposes a limit on the learned zero; it adds to Δ, so it bears on Δmax and needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| A1 | NHTSA recall 18V663 (Honda, defect notices 1854 and 5024) | A **shifted torque-sensor magnet** inside the gearbox made the steering **move left or right unexpectedly**. A production defect, not wear, but it shows the failure: a **sensor zero offset reads as a constant driver torque** and the EPS assists it. Fix: new gearbox, alignment, neutral learn |
| A2 | Honda SB-10039384 (NHTSA 2014); Vehicle Service Pros, *Honda EPS* | A torque-sensor fault can give **unequal effort left vs right, wander, or a pull**. The sensor is **temperature sensitive** (learn only above 20 °C on later models) |
| A3 | S2000 owner forum (s2ki: uneven effort, reset threads) | Uneven effort and pull on older cars; owners re-learn the neutral, re-grease the sensor ("a bit better but still not right"), and find that an **alignment done with an off-centre wheel** leaves the rack off the learned centre. Anecdotal |
| A4 | Civic Hybrid owner reports (diag.net 2008 HCH; 2007 HCH forum) | Hybrid Hondas of the era pulling to one side despite alignments, with the torque sensor suspected. Anecdotal |
| A5 | docs/42 K1 | The **1st-gen Insight has no neutral learn**: its EPS uses the sensor's raw centre. An aged offset can't be re-learned out on this car |
| A6 | (gap) | No Insight-specific reports on ageing of the EPS ECU (capacitors, solder) or the sensor coils were found |

## 2. What ageing could change, and what it does to Icarus

| # | Possible change | Effect on the stock car | Effect on Icarus |
|---|---|---|---|
| G1 | **Sensor centre shifted** (magnet/core moved, A1; or slow drift, docs/32) | Constant pull; no re-learn on this car (A5) | Icarus's key-on zero **absorbs** the shift, so override detection still reads relative torque. But the EPS sees **zero offset + Δ**: the operating point starts off centre, up the assist curve (docs/73 §2.1). A large offset also eats the R6 range (1.2–3.8 V, docs/14) |
| G2 | **Assist curve different** from the bench unit (another EPS ECU, other calibration, ageing) | Different effort | Δmax was argued on the **bench** curve. The car's own dead band, slope and cliff must be measured before engaging (docs/14 phase 5 and docs/73 §3 item 2) |
| G3 | VT3/VT6 **gain mismatch** grows (coil ageing) | Possibly a DTC 11/15 if the EPS checks it | The SDIF difference check (ε_diff) trips more often; availability, not safety. A slowly growing VT6 − VT3 is a useful **health trend** to log |
| G4 | Friction in the sensor or column (dry grease, A3) | Notchy feel, hysteresis | The hands-off rest level depends on which way the wheel last moved; a wider zero band → higher override threshold (docs/70) |
| G5 | Connector and harness oxidation (docs/33) | Intermittent DTCs | More chance of the sensor-side open wire (docs/69) |

## 3. Proposed checks (for review)

1. **Zero plausibility at key-on:** compare the fresh zero with a **stored nominal** (the car's own centre, measured once on the car, not the bench unit). If it's off by more than a limit (e.g. ±0.1 V, to be set from data), **don't engage** and log it. Without this, an aged or shifted sensor silently moves the starting point of every Δ. Because the offset adds to Δ at the EPS, this limit belongs in the **Δmax argument: user's review.**
2. **Characterise the car's EPS, not just the bench unit:** V0 logging (docs/61) of the car's hands-off centre, effort left vs right, and VT6 − VT3. A one-sided pull or a centre far from 2.5 V before Icarus is fitted is a reason to fix the car first.
3. **Health trends:** log the key-on zero, VT6 − VT3 and the rest-band width every drive; a trend gets flagged before it reaches a check's limit.
4. **Pre-fit inspection of the car:** alignment with the wheel centred, steering free and even, no EPS DTCs stored (docs/67), connector B clean. Add to the first-drive gates (docs/36).

## Sources

- NHTSA recall 18V663: [defect notice 1854](https://static.nhtsa.gov/odi/rcl/2018/RCRIT-18V663-1854.pdf), [defect notice 5024](https://static.nhtsa.gov/odi/rcl/2018/RCRIT-18V663-5024.pdf); [NHTSA SB-10039384](https://static.nhtsa.gov/odi/tsbs/2014/SB-10039384-3097.pdf); [NHTSA MC-10240772](https://static.nhtsa.gov/odi/tsbs/2023/MC-10240772-0001.pdf)
- Vehicle Service Pros, [Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28); Honda Insight manual, [torque sensor construction](https://www.manualsdir.com/manuals/93585/honda-insight.html?page=31); [2000–06 Insight EPS manual](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf)
- Owner reports: s2ki [uneven steering effort](https://www.s2ki.com/s2000/topic/1053697-fixed-eps-uneven-steering-effort/), [alignment and steering wheel](https://s2ki.com/forums/s2000-under-hood-22/alignment-steering-wheel-problems-1114561), [torque sensor reset](https://www.s2ki.com/forums/s2000-under-hood-22/how-reset-steering-torque-sensor-no-honda-pgm-tester-860277/page4/), [EPS reset](https://www.s2ki.com/forums/s2000-under-hood-22/eps-reset-tires-ground-air-1212978/), [EPS problems](https://www.s2ki.com/forums/s2000-under-hood-22/power-steering-eps-problems-1109030/); [2008 Civic Hybrid pulls left (diag.net)](https://diag.net/discussion/smxxeirghbtg0mnww8kywryiwy); [2007 HCH EPS issue](https://electricvehicleforums.com/forums/hch-ii-specific-discussions-51/2007-hch-eps-issue-31623/); The Drive, [first-generation Insight fine print](https://www.thedrive.com/article/9386/first-generation-honda-insight-the-fine-print)
- Repo: docs/14, 32, 33, 36, 42, 61, 67, 69, 70, 73
