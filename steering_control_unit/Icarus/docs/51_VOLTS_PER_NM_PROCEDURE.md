# 51: Measuring volts per N·m (bench phase 1b), step by step

Research and a procedure, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). This is the measurement docs/50 §3 says unblocks most decisions. **Its result sets Δmax in volts, so the result itself needs the user's review; the procedure doesn't change any design value.**

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| Q1 | Kia, Mitsubishi, Hyundai, Ford service manuals (stationary steering-effort checks) | Pull the spring scale **tangentially to the rim**, in the direction the attachment point moves; warm the system first; don't hold against a stop for more than ~10 s; typical limits 33–35 N at the rim with a fluctuation limit of ~6 N, i.e. the method's own scatter is several newtons |
| Q2 | Insight manual, *Power Steering* p. 5 (docs/20) | Honda's version: engine idling, spring scale on the rim, read as the tyres start to turn: **≤ 29 N** |
| Q3 | Weinberger, Vena, Schramm (Springer 2017), static parking manoeuvre measurement | The standard static parking-effort procedure shows **high variability**; boundary conditions (tyre, friction, temperature) dominate; an optimised procedure is proposed (abstract only read) |

The repair-manual method measures **effort to move the car**, which mixes tyre scrub and friction. For volts per N·m we want the **torsion-bar torque with nothing moving**, which removes most of that variability (Q3).

## 2. Procedure (bench rack)

**Set-up**
1. EPS **unpowered or key-on with NEP off** (no assist): the motor must not help. Real sensor connected straight to the EPS; Feather logging VT3, VT6 and Vcc2 (key-on so Vcc1/Vcc2 power the sensor).
2. **Lock the rack:** push it to one end stop and clamp it there, or clamp both tie-rod ends to the bench. Torque then goes into the torsion bar, not into motion.
3. **Lever arm instead of the rim:** clamp a bar to the steering wheel or column with a hole at a measured **0.250 m** from the column axis. Hang known weights, or pull with a spring scale **at 90° to the bar** (check with a square). This avoids guessing the rim radius and the angle error of a rim pull.
4. Measure the real **rim radius** too (tape, centre of grip), for the docs/17 conversion later.

**Run**
5. Zero: no load, 10 s logged.
6. Load in steps of about **1 N·m** (4 N at 0.25 m) up to the point where VT stops rising (that's the **torsion-bar stop**: its torque is a second useful number), holding each step 5 s.
7. Unload in the same steps (the up/down gap is the **hysteresis**).
8. Repeat 6–7 three times, then the same in the other direction.
9. Log the air temperature; repeat once warm and once cool if docs/32's test is done the same day.

**Analysis**
10. Fit VT (mean of VT3 and VT6, minus the zero) against torque, loading and unloading separately; slope = **V per N·m**. Report the scatter and hysteresis.
11. Expected, from docs/20's estimate: **0.13–0.16 V per N·m**, stop at **8–10 N·m**. A result far outside that range means checking the set-up before believing it.
12. Convert: Δmax target 3 N·m (docs/17) → volts; dead band ±0.2 V → N·m; hands-on threshold 0.5 N·m → mV.

## 3. Safety notes

- Assist off (NEP off or EPS unpowered): with assist on, the motor would fight the clamp.
- Keep fingers clear of the rack and the lever's swing; hang weights from a strap, not a hand.
- Don't exceed the torsion-bar stop by much: the bar's stopper takes it, but a heavy overload can bend the lever or the clamp.

## Sources

- Stationary steering-effort procedures: [Kia Rio 2002](https://manuals.autorepairshq.com/Kia/2002/Rio%20L4-1.5L/Repair%20and%20Diagnosis/Maintenance/Fluids/Power%20Steering%20Fluid/Testing%20and%20Inspection/Steering%20Wheel%20Effort%20-%20Power), [Kia Rio 2012](https://manuals.autorepairshq.com/Kia/2012/Rio%20L4-1.6L/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Checking%20Stationary%20Steering%20Effort), [Mitsubishi Eclipse 2012](https://manuals.autorepairshq.com/Mitsubishi/2012/Eclipse%20L4-2.4L%20%284G69%29/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Component%20Tests%20and%20General%20Diagnostics/Stationary%20Steering%20Effort%20Check), [Hyundai Tiburon 1999](https://manuals.autorepairshq.com/Hyundai/1999/Tiburon%20L4-2.0L/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Stationary%20Steering%20Effort%20Check), [Ford E-350 1997](https://manuals.autorepairshq.com/Ford%20Truck/1997/E%20350%201%20Ton%20Van%20V8-5.4L%20CNG%20VIN%20M/Repair%20and%20Diagnosis/Steering%20and%20Suspension/Steering/Testing%20and%20Inspection/Component%20Tests%20and%20General%20Diagnostics/Steering%20Effort%20Check)
- Weinberger, Vena, Schramm, [static parking manoeuvre measurement (Springer 2017)](https://link.springer.com/chapter/10.1007/978-3-658-16988-6_71)
- Honda Insight *Power Steering* p. 5 (local copy, docs/20); estimates from docs/20; targets from docs/17, 25
