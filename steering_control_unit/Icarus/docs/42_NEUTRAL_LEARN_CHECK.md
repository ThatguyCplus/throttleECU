# 42: Does the Insight EPS store a torque-sensor neutral? (follow-up to docs/41)

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Lowers the risk raised in docs/41 §2 item 1**; the user should review the revised rule in §2. No design value changed.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| K1 | **2000–06 Insight EPS manual, full text search** | **No torque-sensor neutral learn procedure at all.** The only "learn" in the section is the ECM idle learn after battery work. "Memorize" refers only to DTCs in EEPROM |
| K2 | Same manual, p. 10, DTC erase | Erase: wheels straight, SCS shorted, ignition on; **within 4 s turn the wheel 45° left and hold** until the lamp responds. The EPS reads the **torque sensor** to see that gesture |
| K3 | 2012 Insight (2nd gen) and 2006–10 Civic Si service information | The neutral learn exists on **later** Honda EPS: HDS → EPS menu → Miscellaneous test → **Torque sensor learn**, ambient ≥ 20 °C. The 2012 Insight manual states the neutral "is not affected when erasing the DTC" |
| K4 | S2000 owner forum | Describes an SCS + 45° method and asks whether it works without the HDS; no answer, a different car |
| K5 | Vehicle Service Pros on Honda EPS | Torque-sensor learn is a scan-tool function; the sensor must be stabilised between about 48 and 88 °F first |

## 2. What this changes

- **The 1st-gen Insight EPS most likely has no stored neutral** (K1); the stored-neutral learn appears on later Honda EPS (K3), where erasing codes doesn't touch it anyway. So the "permanent steering bias" scenario in docs/41 §2 item 1 is **unlikely on this car**.
- **The erase procedure still needs the real sensor connected** (K2): the EPS has to see the driver's 45° turn as torque. With the bench DAC rig or an Icarus offset in place, the gesture wouldn't reach the EPS and the erase would fail (or read the injected value instead). So the practical rule stays, for a different reason: **erase codes only with the real sensor straight through to the EPS.**
- **Revised proposal for the user:** keep the rule in docs/14 §5 ("erase only in pass-through, rig disconnected"), but drop the "firmware must sense SCS" idea unless a later EPS unit with a stored neutral is ever used.

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, pp. 2–4, 10, 114–135 (local copy `Desktop/Honda-Insight-2000-2006/electrical_power_steering.pdf`; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- 2012 Insight service information: [EPS initial inspection](https://manuals.autorepairshq.com/Honda/2012/Insight%20L4-1.3L%20Hybrid/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Initial%20Inspection%20and%20Diagnostic%20Overview), [steering angle sensor](https://manuals.autorepairshq.com/Honda/2012/Insight%20L4-1.3L%20Hybrid/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Steering%20Angle%20Sensor/Testing%20and%20Inspection)
- Civic Si, [memorizing the torque sensor neutral position](https://manuals.autorepairshq.com/Honda/2008/Civic%20Si%20L4-2.0L/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Component%20Tests%20and%20General%20Diagnostics/Memorizing%20the%20Torque%20Sensor%20Neutral%20Position)
- S2Ki, [EPS power steering problems](https://s2ki.com/forums/s2000-under-hood-22/eps-power-steering-problems-58453)
- Vehicle Service Pros, [Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28)
