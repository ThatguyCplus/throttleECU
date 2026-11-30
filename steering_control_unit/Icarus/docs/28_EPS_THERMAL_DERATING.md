# 28: EPS thermal derating and what it means for Icarus

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SG4 (unannounced loss of overlay) and on bench data quality. **Doesn't raise Δmax or shorten the FTTI**: derating only removes assist. The SG4 point in §2 is for the user's review.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| R1 | Insight service manual, EPS, p. 4 | Repeated hard steering, especially when stationary, heats the motor. The control unit **monitors motor current, reduces it gradually** and restricts assist. **The EPS lamp does not come on.** With no steering torque applied, or after key-off, assist comes back gradually, fully within **about 14 minutes** |
| R2 | Canadian patent 2593889 (EPS motor protection); SAE 2012-01-2057 | Typical scheme: estimate coil temperature from current and time, and lower the current limit as the estimate rises |
| R3 | Kasbarian et al. (US 2006/0103337) | The current is reduced **before** the thermal protection fully acts, so the driver isn't surprised by a sudden loss of assist |
| R4 | Chandy et al. (US 6548975, stall detection) | Current limit from a duty-cycle signal and motor speed protects a stalled motor, e.g. pushing against a steering stop |
| R5 | Vehicle Service Pros on Honda EPS | Honda EPS motor circuits use 60–70 A fuses; S2000 racers report assist fading late in races (anecdote) |

## 2. What this means for Icarus

- **A driver holding against a stuck overlay doesn't heat the motor.** The EPS then sees driver + Δ ≈ 0 and draws little current. Derating isn't a hazard there.
- **A stuck overlay with hands off does draw steady assist current** (docs/26: A(Δmax)), and at a large Δ that could heat the motor and trigger derating. Derating lowers assist, which moves the car back toward straight: the **safe** direction for SG1.
- **SG4 (silent loss of authority), for review:** during a long engaged curve, the EPS can derate with **no lamp and no DTC** (R1). The planner would then see its commands lose effect without any warning. Icarus can detect this indirectly: commanded Δ unchanged, steering angle (SAS) response falling. That needs a requirement and a threshold; none exists today. The 14-minute recovery means a derated EPS shouldn't be re-engaged for a while.
- **Bench data:** the assist curve measured right after end-stop pushes may already be derated. docs/14 §5.1 H8 covers this (pushes ≤ 3 s, 30 s apart, repeat a reference point). Keep it.

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, p. 4 (local copy `Desktop/Honda-Insight-2000-2006/electrical_power_steering.pdf`; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- [CIPO patent 2593889](https://brevets-patents.ic.gc.ca/opic-cipo/cpd/eng/patent/2593889/summary.html); [SAE 2012-01-2057](https://saemobilus.sae.org/papers/temperature-protection-control-strategy-electric-power-steering-motor-2012-01-2057)
- [US 2006/0103337](https://uspto.report/patent/app/20060103337); [US 6548975](https://patents.google.com/patent/US6548975); [US 10574173](https://patents.google.com/patent/US10574173)
- [Vehicle Service Pros, Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28)
