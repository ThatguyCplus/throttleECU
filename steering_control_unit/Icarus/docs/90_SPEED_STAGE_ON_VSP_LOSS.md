# 90: The hardware speed stage (SM-23) fails toward full authority on VSP loss

Schematic review plus research, 2026-11-20 (research loop; queue empty). docs/18 and 52 cover what the **EPS** does when VSP is lost. This doc looks at what **Icarus's own hardware speed stage** does. **Finding: losing VSP at speed makes the stage read 0 mph and restore full authority. That's the unsafe direction for a speed-dependent limit, and it bears on Δmax at speed: user's review.** The stage's future is already open (docs/11 §4.1 proposed cutting it; docs/18 and 40 kept the question open until phase 3). *Analysis on the rev 1.1 schematic.* No design value changed.

## 1. The circuit (`design.py` rev 1.1, guard sheet)

VSP → own 100 k / 150 k divider → LM2901 squarer (1.0 V) → **SN74LVC1G123 retriggerable one-shot, 2.2 ms per pulse** → 100 k / 1 µF average: **V ≈ 3.3 V · 2.2 ms · f_VSP** (≈ 0.36 V at 40 mph, 1.24 Hz per mph, TBD-DATA) → comparator against 0.36 V with ~±3 mph hysteresis → **SPEED_HI_N low = half authority**. Above about 370 mph the one-shot would saturate high, which also reads as fast (safe).

## 2. What the sources say

| # | Source | Finding |
|---|---|---|
| V1 | GM instrument-cluster service text; repair guides (Edmunds P0500, FS1, Gears Magazine) | A lost speed signal usually reads as **0 mph**; detection of the loss in production modules can take **seconds** (one example: P0500 after 5 s) |
| V2 | GM/transmission patents (US 7107134, 7120531, 7286917) | Speed-dependent controllers **don't trust zero**: they substitute a speed from other sources (transmission input speed × ratio) and detect sensor failure by plausibility |
| V3 | USPTO 4345209, 4311962, 4142159 (missing-pulse detectors), 4233599 and 4969695 (speed-sensor malfunction detection) | A **retriggerable one-shot set a little longer than the signal period** detects a missing pulse train; for variable frequency, the timeout must exceed the longest expected period |
| V4 | TI E2E, *SN74LVC1G123 as a missing-pulse detector* | Set the one-shot width between one and two signal periods; too short gives false alarms, too long misses single pulses |

## 3. What the stage does on VSP loss

| VSP condition at highway speed | One-shot | VSPF | Stage says | Authority |
|---|---|---|---|---|
| Normal | Pulses | ≈ 0.6 V at 65 mph | Fast | **Half** |
| Wire open, connector off, sensor dead, stuck high or low | No pulses | → 0 V within ~0.1–0.3 s (τ = 100 ms) | **Slow** | **Full** |

So the stage **fails toward full authority**, the opposite of what a hardware limit should do (V1, V2). The FMEDA (E22) books only the stage's **own** "stuck FULL" mode, as latent, covered by both MCUs comparing SPDHI with their own speed (SW-04L). The **input** failure, VSP lost, isn't in E22. Today it's caught only in **software**: SW-02 requires VSP and CAN speed to agree within ±10 % and disengages otherwise. That's the same pattern as docs/87: the hardware stage adds nothing for the case where software fails.

## 4. Options (for the user's review)

| # | Option | Effect | Cost |
|---|---|---|---|
| S1 | **Default to half authority when VSP is absent:** add a missing-pulse detector (a second retriggerable one-shot, e.g. the other half of a 74LVC2G123-Q100, or a TPUL-class part) that holds SPEED_HI_N low whenever no pulse has arrived for longer than the period at the **minimum engage speed** (e.g. at 20 mph, 25 Hz → 40 ms period → ~100 ms timeout) | VSP loss at any speed → half authority; standstill → half authority too, which costs nothing because SW-02 doesn't engage at standstill | ~4 parts; replaces the non-automotive one-shot with an AEC-Q100 dual at the same time (docs/08) |
| S2 | **Add the input failure to the FMEDA** (E22: "VSP input lost or stuck → stage reads slow → full authority", direct, covered by SW-02 only) | Honest bookkeeping | Analysis only |
| S3 | **Cut the stage** as docs/11 proposed, and size Δmax for the worst speed (docs/11 C2) | Removes the issue; Δmax then has to be safe at the highest speed | Depends on phase 3 data (docs/40) |

Suggested: decide **S3 vs keep** after phase 3. If the stage stays, **S1 + S2**.

## Sources

- Missing-pulse detection: [USPTO 4345209](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4345209), [4311962](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4311962), [4142159](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4142159), [4233599](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4233599), [4969695](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4969695); TI E2E, [SN74LVC1G123 as a missing-pulse detector](https://e2e.ti.com/support/logic-group/logic/f/logic-forum/997988/sn74lvc1g123-using-as-missing-pulse-detector); [industrial missing-pulse detector note](https://industrialmonitordirect.com/blogs/knowledgebase/missing-pulse-detector-for-industrial-proximity-sensors)
- Speed-signal loss: Google Patents [US 7107134](https://patents.google.com/patent/US7107134), [US 7120531](https://patents.google.com/patent/US7120531), [US 7286917](https://patents.google.com/patent/US7286917); [Edmunds P0500](https://www.edmunds.com/obd-dtc/p0500.html); [Gears Magazine](https://gearsmagazine.com/magazine/do-you-know-how-fast-you-were-going/); [FS1](https://www.fs1inc.com/blog/?p=518143); [GM speedometer description](https://manuals.autorepairshq.com/Chevy%20Truck/2001/Express%201%20Ton%20Van%20V8-6.5L%20DSL%20Turbo%20VIN%20F/Repair%20and%20Diagnosis/Instrument%20Panel%2C%20Gauges%20and%20Warning%20Indicators/Description%20and%20Operation/Instrument%20%20Cluster/Speedometer); [Land Rover VSS note](https://landroverforums.com/forum/attachments/general-tech-help-8/mr-79220/vss-30001d1462876985)
- Repo: `hardware/gen/design.py` rev 1.1 (speed stage); `safety/element_model.py` E22; docs/03 FSR-08/17, 04 SM-23, 08, 11 §4.1, 18, 30, 40, 52, 87
