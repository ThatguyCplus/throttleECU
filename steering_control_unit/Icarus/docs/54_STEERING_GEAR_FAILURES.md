# 54: Steering-gear and sensor failures, and whether Icarus could mask them

Desk research plus a circuit review, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Contains one SG1-relevant finding (F5) that needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| S1 | Vehicle Service Pros, *Honda electric power steering* | The torque sensor sits on two shafts joined by a **torsion bar**; relative twist is a few degrees or less |
| S2 | Honda service bulletins (NHTSA SB-10039384; CR-V TSBs on carcomplaints) | Real torque-sensor faults: a **manufacturing short in the sensor** gives an unstable supply; DTC for the sensor supply circuit; result: lamp on, **assist cut** |
| S3 | Owner complaints (Accord Hybrid, Civic) | Typical EPS failure is loss of assist with heavy but usable steering |
| S4 | 2012 Insight service information | After start, a failure turns the lamp on and **assist off or restricted** |
| S5 | (gap) | No Insight-specific reports of torsion-bar fracture or intermediate-shaft play were found |

## 2. Failure by failure

| # | Failure | What the EPS sees without Icarus | With Icarus engaged |
|---|---|---|---|
| F1 | Torsion-bar fracture | Column and pinion decouple except through the bar's mechanical stopper; the sensor saturates → out-of-range or mismatch → **DTC, assist off** | Sensor side saturates → Icarus's override check sees full driver torque → **disengages**; the EPS then gets the raw sensor and sets its DTC. Not masked |
| F2 | One sensor coil or channel fails (out of range) | DTC 11 or 15 | Icarus passes RAW + Δ through rail-to-rail op-amps; an out-of-range raw value stays out of range at the EPS (within the op-amp's rail limits) and the VT6 − VT3 check trips. Not masked |
| F3 | Sensor supply short (S2) | DTC 17/18, assist off | Icarus monitors Vcc2 (SW-02) and disengages. Not masked |
| F4 | Intermediate-shaft play | Adds lash between wheel and pinion; torque sensor unaffected | No effect on the overlay; slightly worse hands-off feel. Not masked |
| **F5** | **A torque-sensor wire goes open (sensor side) while Icarus is engaged** | In pass-through the EPS sees the open line directly and its own input pull-down makes it go out of range → DTC 11/15, assist off | **Icarus's tap is 1 MΩ into a follower with 100 pF to ground. An open sensor wire leaves that follower input floating:** it decays slowly toward wherever leakage and bias current take it, possibly through **plausible values**. The summer then drives the EPS with a **made-up torque** at low impedance, and the EPS's own open-circuit detection never sees an open line. That could be read as driver torque: a steering pull, not just a loss of assist. **Masked, SG1-relevant** |

## 3. F5: why it matters and options (user's review)

> **Correction (docs/69):** option 1 below (a pull-down on the tap node after the 1 MΩ) would scale the torque signal by ~9 % and must not be used. docs/69 also finds a worse mechanism: with the 100 kΩ bypass R4, an open sensor wire forms a positive-feedback loop that sweeps the EPS input through the whole assist range. See docs/69 for the revised options.

- It only applies while engaged and only if the **sensor-side** wire breaks (harness, connector, the Y-splice). The VT6 − VT3 check catches it only if the two lines drift apart; a break of both lines, or a slow common drift, may not trip it.
- **Options:**
  1. **Defined open-input level:** a high-value pull-down (say 10–22 MΩ) on each tap node after the 1 MΩ, so an open sensor line drifts quickly to near 0 V: out of range at the EPS and at Icarus's own range check. Cost: a small, known gain error (1 MΩ against 10 MΩ = 9 %, fixed and calibratable) or use a higher value. Changes the tap design, so it's a design decision.
  2. **Range and rate checks on RAW** in both channels: RAW outside 1.0–4.0 V, or a rate a real sensor can't produce → disengage. Firmware only; catches a fast drift, not a slow one inside the range.
  3. **Frozen-signal check while engaged:** a real sensor always shows a few mV of noise (docs/14: 5–6 mV rms at rest); a floating, filtered node is unusually quiet. Disengage if RAW noise falls below a floor for, say, 200 ms.
- Recommendation for review: **1 + 2**, with 3 as a cheap extra. Add F5 to `docs/06` and the FMEDA model (the tap element's "open input" mode is currently treated as a readback fault, not a direct one).

## Sources

- Vehicle Service Pros, [Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28)
- Honda TSBs: [NHTSA SB-10039384](https://static.nhtsa.gov/odi/tsbs/2014/SB-10039384-3097.pdf), [CR-V Hybrid A22-011](https://www.carcomplaints.com/Honda/CR-V_Hybrid/2022/tsb/tsb-a22-011.shtml), [CR-V 21951](https://www.carcomplaints.com/Honda/CR-V/2022/tsb/tsb-honda-co-21951-2.shtml); [heavy steering codes 32-09 / 61-04](https://ricksfreeautorepairadvice.com/honda-steering-feels-heavy-32-09-61-04-code/)
- Complaints: [2013 Accord](https://m.carcomplaints.com/Honda/Accord/2013/steering/power_steering_fails_while_driving-2.shtml), [2015 Accord Hybrid](https://www.carcomplaints.com/Honda/Accord_Hybrid/2015/steering/electronic_power_steering_failure.shtml)
- 2012 Insight, [EPS initial inspection](https://manuals.autorepairshq.com/Honda/2012/Insight%20L4-1.3L%20Hybrid/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Initial%20Inspection%20and%20Diagnostic%20Overview)
- Circuit: `hardware/gen/design.py` rev 1.1 overlay sheet (1 MΩ tap, 100 pF, follower, summer)
