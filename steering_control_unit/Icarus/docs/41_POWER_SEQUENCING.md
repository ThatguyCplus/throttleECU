# 41: Power-up and power-down order between Icarus and the EPS

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SG3 (no Icarus-caused DTC or loss of assist), on the self-test windows W1/W2 (docs/12) and on the torque-sensor zero. **One finding (P3) can bias the EPS's stored neutral, which is a steering-offset risk, so the user should review §2.** No design value changed.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| P1 | Insight EPS manual, p. 3 | **Initial diagnosis** runs "right after the engine starts and until the EPS indicator goes off"; **regular diagnosis** from then until ignition off. The torque sensor is powered from IG ON (Vcc1, Vcc2), and the motor relay only closes after the engine starts (`EPS_PINOUT.md`) |
| P2 | S2000 EPS (same Honda era), owner reports | The EPS control unit's relay **clicks about 30 s after ignition off**: there's a post-run phase with the unit still alive |
| P3 | Honda service procedures (Civic Si "Memorizing the torque sensor neutral position"; S2000 forum) | Honda EPS units **store the torque-sensor neutral (zero) in EEPROM**. It must be relearned after replacing the gearbox or the control unit, via the HDS ("torque sensor learn") or the **SCS short + turn 45° left and back** procedure; Honda specifies an ambient of at least **20 °C** during learning (the sensor is temperature-sensitive). Toyota's equivalent refuses to calibrate below 9 V |

The Insight manual's SCS + 45° procedure is presented as DTC erasing; on the Civic/S2000 the same gesture family is used for the neutral learn. **Whether the Insight's erase procedure also relearns the neutral isn't stated**; treat it as possible.

## 2. What this means for Icarus

> **Update 2026-11-19 (docs/42):** the 2000–06 Insight EPS manual has no torque-sensor neutral learn, so item 1's permanent-bias risk is unlikely on this car. The rule to erase codes only in pass-through still holds, because the erase gesture needs the real sensor.

1. **Never run the SCS erase/learn procedure with Icarus anything but pure pass-through** (P3). If an offset, a mismatched path or the bench DAC rig is on the lines while the EPS learns its neutral, the EPS would store a **wrong zero in EEPROM**: a permanent steering bias that survives battery disconnection. This applies to the bench too (docs/14 §5.1 H6: erasing codes with the DAC rig fitted). **For the user's review: add this as an explicit rule in docs/14 §5 and in the firmware (refuse W1 tests and engagement while SCS is shorted, if SCS can be sensed).**
2. **Key-on order is already right:** Icarus is pass-through at power-up (NC relays), and the W1 test offset runs before the engine starts, while the EPS motor relay is open (P1). Open question carried from docs/12 S2: does the EPS's IG-ON logic read VT3/VT6 before the engine starts and dislike a test offset? Bench check.
3. **Don't engage during the EPS's initial diagnosis.** Add an engagement precondition: EPS lamp (WLP) off **and** RT+ on for a settle time, so the EPS has finished its initial checks.
4. **Post-run (P2):** the EPS may stay alive for ~30 s after key-off. docs/12 W2 already waits for Vcc2 < 0.5 V before testing, which covers it; keep that interlock and don't shorten it to a timer.
5. **Bench zero (docs/14 phase 2):** the DAC rig's centre (2.505 V) is the *assist-curve* centre, and the EPS's stored neutral may differ slightly per car. Measure the EPS's neutral on the car before trusting the bench value.

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, p. 3 (local copy `Desktop/Honda-Insight-2000-2006/electrical_power_steering.pdf`; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- Honda Civic Si, [Memorizing the torque sensor neutral position (2007)](https://manuals.autorepairshq.com/Honda/2007/Civic%20Si%20L4-2.0L/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Component%20Tests%20and%20General%20Diagnostics/Memorizing%20the%20Torque%20Sensor%20Neutral%20Position), [2008](https://manuals.autorepairshq.com/Honda/2008/Civic%20Si%20L4-2.0L/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Component%20Tests%20and%20General%20Diagnostics/Memorizing%20the%20Torque%20Sensor%20Neutral%20Position)
- S2000: [EPS components (ManualsLib)](https://www.manualslib.com/manual/466755/Honda-S2000.html?page=537), [S2Ki EPS help thread](https://s2ki.com/forums/s2000-under-hood-22/eps-help-resolved-834813/page2)
- Toyota, [torque sensor zero-point calibration (Matrix)](https://manuals.autorepairshq.com/Toyota/2009/Matrix%20FWD%20L4-1.8L%20%282ZR-FE%29/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Programming%20and%20Relearning)
- Vehicle Service Pros, [Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28)
