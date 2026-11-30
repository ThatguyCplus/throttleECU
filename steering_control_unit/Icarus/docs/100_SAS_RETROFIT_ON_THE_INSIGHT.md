# 100: Fitting the Toyota SAS to the Insight: resolution, mounting, sign and zero

Research plus a repo check, 2026-11-20 (research loop; queue empty). The 1st-gen Insight has **no steering angle sensor**; Icarus and the planner use a **retrofitted Toyota SAS** (CAN 0x25, docs/31). Later docs lean on its angle: the kickback discriminator (docs/92), the end-stop angle window (docs/97), the zero-learning guard (docs/92, 77) and the planner. docs/31 covers its failure signatures; nothing covers **how it's fitted to the Insight column** or what that does to the numbers. **Doesn't change Δmax or the FTTI; the SAS stays a functional, non-safety input (docs/97 E6).** No design value changed.

## 1. What the repo and sources say

| # | Source | Finding |
|---|---|---|
| S1 | `data_capture/firmware/eps_bench_nep/eps_bench_nep.ino` | Decoding used on the bench: CAN **0x25** at 500 kbit/s; coarse angle = signed **12-bit × 1.5°**, plus a signed 4-bit **fraction × 0.1°**: **0.1° resolution**, coarse range **±3072°** (which is why docs/31's stuck failures read −3072°). A software zero gives `sas_zeroed_deg` |
| S2 | Strym tutorial (Vanderbilt), *cross-checking steering data*; opendbc README | Toyota's `STEER_ANGLE_SENSOR` carries **angle, fraction and rate** as separate signals; integrating the rate and comparing with the angle is a standard plausibility check. Scales live in the opendbc DBC files |
| S3 | openpilot Toyota wiki | Many Toyotas have a **poor angle sensor**; the community fix is the aftermarket **ZSS** (Zorrobyte steering sensor) |
| S4 | killinen/openpilot (retrofit write-up) | A retrofit gives an **absolute** angle (0° driving straight); the builder coupled it to the column with a **machined bushing** |
| S5 | Lukilink/openpilot fork; carbagepilot write-up | A sensor mounted **upside down reads with the opposite sign** (fixed in the Toyota carstate); buy the Corolla/RAV4 SAS **with its hair spring** |
| S6 | GRM forum (DIY steering and throttle sensors) | A printed gear-and-potentiometer approach works but needs its own calibration: a reminder that any gear or adapter adds **backlash** |
| S7 | HP Academy (reverse-engineering steering angle) | The scale factor needs **good calibration data** to trust |

## 2. What this means for Icarus

- **Resolution is fine** (0.1°) for every use in the docs; **backlash** in the adapter is the real limit. A few degrees of lash would blur the docs/92 kickback test ("angle moves with the torque?") and the zero-learning "straight and steady" test.
- **Sign:** mounting orientation decides the sign (S5). A wrong sign makes the docs/70 sign rule and the docs/97 "toward a lock" test act **backwards**. Check it at install: turn right, confirm the angle and the torque (VT3/VT6 above centre, docs/14) move as the firmware expects.
- **Zero:** the Toyota unit's absolute zero means nothing on the Insight column. Set the zero by **driving straight on a flat road** and storing the offset in the calibration block (docs/76), with the zero-learning guard (docs/92 §3) for later updates, and **re-do it after any alignment work** (docs/73 T7, docs/77).
- **Cross-check without a yaw sensor:** the 1st-gen Insight has no yaw-rate sensor to compare against. Use the SAS's own rate signal against its angle (S2), its range and rate limits (docs/31), and agreement with torque sign during turns.
- **Steering ratio:** the planner needs road-wheel angle, so measure the Insight's overall steering ratio once (wheel turns lock to lock, road-wheel angle at lock).

## 3. Installation checklist (proposal)

1. Rigid, **zero-backlash** coupling to the column (machined bushing or clamp, not a printed gear), sensor body anchored against rotation, clear of the clock spring and the column's tilt range.
2. Hair spring or equivalent fitted as the sensor was designed (S5).
3. Sign check at install (§2), recorded in the calibration block.
4. Straight-road zero, recorded with the block CRC (docs/76); repeat after alignment.
5. Measure lash: slow left-right reversal at the rim; the angle should follow within 0.5° or so. Record the figure for the docs/92 and 97 thresholds.
6. Measure the steering ratio once and store it.

## Sources

- Repo: `data_capture/firmware/eps_bench_nep/eps_bench_nep.ino` (0x25 decoding); docs/14, 31, 70, 73, 76, 77, 92, 97
- [Strym, cross-checking steering data](https://jmscslgroup.github.io/strym/Steering.html); [opendbc README](https://cdn.jsdelivr.net/gh/commaai/opendbc@master/README.md), [opendbc](https://github.com/commaai/opendbc?files=1); [openpilot Toyota/Lexus wiki](https://github.com/commaai/openpilot/wiki/Toyota-Lexus/8339029d22874b1556325a04a677125b5983dbfb); [comma Toyota package docs](https://docs.comma.ai/selfdrive.car.toyota.html); [Colorado State, 2010 Camry CAN](https://www.engr.colostate.edu/~jdaily/tucrrc/ToyotaCAN.html)
- Retrofits: [killinen/openpilot](https://github.com/killinen/openpilot), [Lukilink/openpilot (mirror)](https://github.stncp.dns-dynamic.net/Lukilink/openpilot), [carbagepilot part 1](https://siteproxy.ruqli.workers.dev:443/https/practicapp.com/carbagepilot-part1), [kram322/openpilot](https://github.com/kram322/openpilot); GRM forum, [DIY steering and throttle sensors](https://grassrootsmotorsports.com/forum/grm/grm-version-of-steering-and-throttle-data-sensors/198439/page1); HP Academy, [reverse-engineering steering angle](https://www.hpacademy.com/forum/canbus-communications-decoded/reply/workd-example-reverse-engineering-steering-angle); IEEE Spectrum, [fitting old cars with new robotech](https://spectrum.ieee.org/fitting-old-cars-with-new-robotech)
