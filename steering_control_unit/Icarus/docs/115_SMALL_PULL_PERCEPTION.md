# 115: Will the driver notice a small stuck offset? Steering-torque perception and "pull"

Research, 2026-11-21 (research loop; queue empty). Most docs size **large** faults (Δmax, the cliff). This one looks at the **small** end: an uncommanded Δ that's inside every check's tolerance (docs/86's few-mV zero error, a drifted reference, a partly failed resistor), held steady. Would the driver feel it, and would Icarus see the driver correcting it? **It bears on the override thresholds (docs/70) and the tolerance windows (docs/87, 113), and so on how Δmax and ε are argued: user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| J1 | Newberry, PhD thesis, Univ. of Southampton (2007) | Drivers needed about a **15 % change in steering-wheel force** to notice a difference, over **5.25–21 N** at the rim; a 20 % threshold for steering stiffness. Perceived force grows faster than actual force |
| J2 | Deborne, Khouri Silva, Kemeny, SAE 2014-01-0447 (18 subjects) | Measured **just-noticeable differences in steering-wheel torque at 1, 3 and 5 N·m**, both directions, steady state (numbers are in the paper, not the abstract) |
| J3 | USPTO 8370025 | Perceived torque magnitude has an inflection around **2–3 N·m** (weak evidence for a JND) |
| J4 | Fu et al., IEEE THMS (TU Delft) | Haptic JNDs are usually a **fraction of the reference level** (Weber-type), so the noticeable change is smallest when the reference is small |
| J5 | NHTSA TSBs (MC-10243708, MC-10232652, MC-10172141) | Service definitions: a **pull** is when the car changes lane in **under 7 s** hands-off; **drift** is a consistent movement to one side at constant speed on a flat straight road |
| J6 | Brake & Front End; Haynes; AA1Car | A **~3 psi** side-to-side tyre-pressure difference is enough to give a customer-noticeable pull, which shows how small a steady disturbance drivers do notice over time |

## 2. Translating to Icarus

- With the rim radius 0.163 m (docs/63), J1's 5.25–21 N is about **0.86–3.4 N·m**, so 15 % of that is about **0.13–0.5 N·m** of change. Starting from zero torque, a Weber-type rule (J4) says even a small absolute torque is noticeable; the J2 data at 1 N·m would pin it down.
- On the sensor scale (docs/20, 0.13–0.16 V per N·m), **0.13–0.5 N·m ≈ 17–80 mV**.
- But on a straight road at low driver torque, a Δ below the **±0.2 V dead band** (docs/14) produces **no assist at all**, so there's nothing to feel. The pull only appears where the driver already holds torque (curves, crown, crosswind), the docs/73 operating-point effect.
- If a small Δ does pull, the driver corrects it by holding the opposite torque. docs/70's soft override (0.06 V for 300 ms, against Δ) is about **0.4 N·m**: close to the low end of what's noticeable.

## 3. What it means (for review)

1. **Small stuck offsets self-reveal, in part.** Any offset large enough to make the driver hold a correcting torque above ~0.06 V for 300 ms triggers the soft override and ends the engagement. Below that, the driver probably doesn't feel it either, and the car's own dead band hides most of it on a straight road.
2. **The gap is "noticed by the driver but not by Icarus".** If the driver's corrective torque sits in 0.03–0.06 V, they may feel a pull without Icarus disengaging. Worth a log check in V0/V1 drives: driver torque held steady against Δ for long periods.
3. **A drift test belongs in the docs/78 verification plan:** a deliberately applied small Δ (e.g. 0.05, 0.1, 0.15 V) on a straight road. Does the driver report it, does the car meet J5's "no lane change in 7 s" hands-off, does SW-03 trip? That gives the small-offset end of the controllability argument real data.
4. **Read J2's numbers** (SAE paper) before setting final soft-override thresholds.

## Sources

- [SAE 2014-01-0447, steering wheel torque rendering: driver discrimination](https://saemobilus.sae.org/papers/steering-wheel-torque-rendering-measure-driver-discrimination-capabilities-2014-01-0447); [Newberry, Southampton thesis](https://eprints.soton.ac.uk/466382/) ([PDF](https://eprints.soton.ac.uk/466382/1/1125040.pdf)); TU Delft haptic JND papers ([1](https://repository.tudelft.nl/file/File_e26ea438-f1c9-4736-aed4-cac27e0c6c78), [2](https://repository.tudelft.nl/file/File_00f334d6-8d8b-4525-a953-4f650034aabe?preview=1)); [Springer, Exp. Brain Res. (haptic perception)](https://link.springer.com/article/10.1007%2Fs00221-013-3676-0); [USPTO 8370025](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8370025), [USPTO 7295908](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7295908)
- Pull and drift: NHTSA TSBs [MC-10243708](https://static.nhtsa.gov/odi/tsbs/2023/MC-10243708-0001.pdf), [MC-10232652](https://static.nhtsa.gov/odi/tsbs/2023/MC-10232652-0001.pdf), [MC-10172141](https://static.nhtsa.gov/odi/tsbs/2020/MC-10172141-0001.pdf), [MC-10144487](https://static.nhtsa.gov/odi/tsbs/2018/MC-10144487-9999.pdf); [Brake & Front End, resolving pull complaints](https://www.brakeandfrontend.com/?p=195822); [Haynes](https://us.haynes.com/blogs/tips-tutorials/car-pulls-to-one-side-causes-and-how-to-fix-it); [AA1Car](https://www.aa1car.com/library/steerpul.htm)
- Repo: docs/14, 20, 63, 70, 73, 78, 86, 87, 113
