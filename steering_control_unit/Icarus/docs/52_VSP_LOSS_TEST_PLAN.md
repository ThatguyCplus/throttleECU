# 52: A low-risk test of what the EPS does when VSP is lost

Research and a test plan, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Turns docs/18's open question into a bench procedure. **The result bears on Δmax at speed and on the speed-stage decision (docs/11, docs/40), so the result needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| L1 | `EPS_PINOUT.md`; Insight *Fuel & Emissions* p. 95 | VSP (B4) is an **open-collector** pulse train from the differential-driven VSS, with its own 5 V pull-up; the EPS input has a pull-down |
| L2 | All About Circuits and HP Academy forums | A **3-wire Hall** sensor gives a square wave between 0 V and the pull-up; the simulator must be a **frequency-controlled square wave**, not PWM at a fixed frequency (a cheap PWM generator was read as stuck high or low) |
| L3 | ANSED HU31035 sensor simulator (Vehicle Service Pros); Jaltest SST | Commercial simulators sweep square-wave frequency and the result is checked on a scan tool: the same approach a Feather can take |
| L4 | docs/18 | DTC 22 sets on an "excessive change" of VSS; any fault **stops assist**; 22 clears itself when the signal is normal |

## 2. Bench test plan (no car, no road)

**Hardware:** a second XY-MOS (or small NPN) on a free Feather pin, open-collector into **B4** with a **4.7 kΩ pull-up to 5 V** (the bench EPS's own pull-up isn't on the bench because the VSS isn't there). Hantek on B4, B13 (lamp) and the motor-current clamp (docs/49) if fitted. The DAC rig in place with its resistor bound (docs/14 §5.3), fixed Δ = +0.2 V in phase.

**Firmware:** a `VSP` channel like NEP: `v<mph>` sets the frequency (use the docs/30 scale once the GPS run settles it; until then 1.24 Hz per mph), with a hardware timer, not `tone()` rounding (docs/14 §7: `tone()` truncates to whole hertz, which matters at low speed).

**Runs** (NEP at 880 rpm throughout; never send VSP without NEP, docs/14 §5.6):
1. Ramp VSP 0 → 60 mph over 10 s, hold 20 s: record the assist (current) at a fixed Δ; this is also phase 3's first point.
2. **Instant cut** from 60 mph to 0: does the lamp come on, and when? Does assist stop or rise?
3. Re-establish 60 mph; let DTC 22 self-clear (L4). Then **ramp down** 60 → 0 over 1 s, 5 s and 30 s: the slowest ramp that **doesn't** set DTC 22, and the assist at 0 mph after it.
4. **Single-pulse dropouts** at 60 mph: 1, 2, 5 missing pulses. Does one glitch set DTC 22?
5. Read codes with the SCS blink method after each run (manual pp. 7–8) and erase with the real sensor connected (docs/42).

**Stop rules:** lamp on outside the planned runs; assist current above the Δ = 0.2 V reference by more than 30 %; any unexplained wheel motion. Kill switch tested first (docs/14 §5.4).

## 3. What the result decides

- **Assist stops on loss (expected, docs/18):** the hands-off check (docs/26) needs no "VSP-lost" case, and the speed stage can stay cut if phase 3 also behaves.
- **Assist rises to the parking level without a code** (for some ramp or dropout pattern): Icarus must detect VSP loss itself and disengage within its reaction budget (docs/30 SW-02, ≤ 100 ms), and the speed stage or a speed-scheduled Δmax comes back.

## Sources

- All About Circuits, [simulating a speed sensor signal](https://forum.allaboutcircuits.com/threads/guidance-needed-attempting-to-simulate-generate-an-engine-speed-sensor-signal.167449/post-1481454) ([2](https://forum.allaboutcircuits.com/threads/guidance-needed-attempting-to-simulate-generate-an-engine-speed-sensor-signal.167449/post-1481478), [3](https://forum.allaboutcircuits.com/threads/guidance-needed-attempting-to-simulate-generate-an-engine-speed-sensor-signal.167449/post-1482096)); HP Academy, [3-wire speed sensors](https://www.hpacademy.com/forum/efi-wiring-fundamentals/show/subaru-3-wire-speed-sensors-and-haltech/)
- Vehicle Service Pros, [ANSED HU31035 sensor simulator review](https://www.vehicleservicepros.com/service-repair/the-garage/tool-reviews/article/53068676/tool-review-ansed-hu31035-sensor-simulator); [Jaltest SST](https://www.jaltest.com/en/diagnostic-tools/jaltest-sst)
- SAE 2024-01-2889, [simulation of vehicle speed sensor data](https://saemobilus.sae.org/papers/simulation-vehicle-speed-sensor-data-use-heavy-vehicle-event-data-recorder-testing-2024-01-2889)
- Repo: `data_capture/EPS_PINOUT.md`, docs/14, 18, 26, 30, 42, 49
