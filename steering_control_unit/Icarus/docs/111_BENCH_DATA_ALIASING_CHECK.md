# 111: Is the 2026-11-15 bench data clean? An aliasing check on the Hantek captures

Offline analysis of the four bench sessions plus research on scope acquisition modes, 2026-11-20 (research loop; queue empty). The captures were made with a **Hantek 1008B in roll mode at 800 Sa/s per channel** (`bench_data/2026-11-15/README.md`). docs/81 notes the EPS motor PWM is around **20 kHz**. A slow scope **without an anti-alias filter** doesn't just miss that ripple; it can **fold it into the recorded band**. Several design numbers come from this data: the 5–6 mV rest noise (docs/14, 43), the dead band, and the override thresholds (docs/70). **Doesn't change Δmax or the FTTI; it qualifies the data they rest on.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| A1 | Tektronix, *sample processing in a digital oscilloscope*; Tek acquisition-mode FAQ | **Sample mode** keeps one ADC point per interval and **discards the rest**, so content above half the sample rate **aliases** at slow time bases |
| A2 | Electronic Design, *why you should care about oscilloscope acquisition modes*; element14 Workbench Wednesdays 54; Rigol MSO4000 manual | **High-resolution (averaging) mode** averages all ADC points in each interval: it **acts as an anti-alias filter** and adds about half a bit per halving of the rate. **Peak detect** keeps min/max (catches glitches, distorts shape) |
| A3 | (gap) | The Hantek 1008B's roll-mode decimation method isn't stated in what was found; treat it as sample mode (worst case) |

## 2. What the data shows (still-wheel segments)

Spectra of VT3 and VT6, Hann window, mean removed:

| Session, window | VT3 rms | VT6 rms | Strongest tones | Power in the top 10 bins |
|---|---|---|---|---|
| 221920, 4–10 s (between turns) | 6.1 mV | 5.9 mV | **196.3 Hz** (0.7–1.1 mV), 392.7 Hz | 3–4 % |
| 224602, quietest 5 s | 5.8 mV | 5.7 mV | **196.2–196.4 Hz** (0.7–1.1 mV), ~392.6 Hz | 4–5 % |

- **The rest noise is broadband**: 95 % or more of the power is spread across the band, not in tones. So the 5–6 mV figure behind docs/43 and 70 is **real broadband noise** (scope plus sensor), not a hidden alias. It stands.
- **One narrow tone at ≈ 196 Hz, with its harmonic at ≈ 393 Hz**, appears on **both** lines in **both** sessions, at about **1 mV**. It isn't on the sync channel. 196 Hz is not a mechanical frequency. It fits an **alias** of something near **25 × 800 ± 196 ≈ 19.8 or 20.2 kHz**, in the range of the EPS motor PWM (docs/81).
- **It doesn't grow with assist**: in 224602, 1024-sample blocks at rest or light torque show a median 0.98 mV (max 1.66 mV), and blocks above 0.6 V of driver torque show 0.95 mV (only two blocks, weak evidence). Motor-current ripple would scale with current, so the source may be a **constant-frequency carrier** (an idling PWM, the EPS ECU's own oscillator, or the scope's USB/clock) rather than load ripple.

## 3. What it means

- The bench findings (in-phase lines, dead band, cliff, plateaus, rest noise) are **not distorted** by aliasing at the millivolt level that matters.
- But the captures **can't measure** what docs/81 needs: the true 20 kHz ripple at full assist. In sample mode an alias shows up at about its true amplitude, so ~1 mV at the line is plausible at rest, but the full-assist figure is unknown.
- A constant tone near 20 kHz on the torque lines would alias in Icarus's own **1 kHz** ADC too (docs/81: 20 kHz vs 20 × 1 kHz) into a slow wander. That supports docs/81's oversample-and-accumulate proposal.

## 4. Proposals (for the user's review)

1. **Next capture:** set the Hantek to its **highest rate for a short window** (or any scope ≥ 200 kSa/s) on VT3/VT6 at rest and at full assist, to see the real ripple and identify the ~20 kHz source. For long roll recordings, use a **Hi-Res/averaging** mode if the software offers one (A2).
2. Add an **anti-alias RC** (e.g. 10 kΩ / 100 nF, ~160 Hz) at the scope probes on the bench, or note "sample mode, no AA" in every capture's README, so later readers know.
3. Keep the 5–6 mV broadband figure in docs/43 and 70; add the ~1 mV, ~196 Hz alias as a known artefact of these captures.

## Sources

- Acquisition modes: Tektronix, [sample processing](https://www.tek.com.cn/blog/sample-processing-digital-oscilloscope), [acquisition modes FAQ](https://www.tek.com.cn/support/faqs/what-acquisition-modes-are-available-most-tektronix-oscilloscopes), [systems and controls primer](https://www.tek.com.cn/documents/primer/oscilloscope-systems-and-controls), [functions poster](https://www.tek.com.cn/oscilloscope-functions-poster); Electronic Design, [why you should care about acquisition modes](https://www.electronicdesign.com/technologies/test-measurement/article/21801317/why-you-should-care-about-oscilloscope-acquisition-modes); element14, [how oscilloscope acquisition modes work](https://community.element14.com/challenges-projects/element14-presents/workbenchwednesdays/w/documents/27598/how-oscilloscope-acquisition-modes-work---workbench-wednesdays-54); [Rigol MSO4000 manual p. 82](https://www.manualslib.com/manual/1244138/Rigol-Mso4000.html?page=82)
- Data: `data_capture/bench_data/2026-11-15/*/merged.csv`, README (Hantek 1008B, roll mode, 800 Sa/s); docs/14, 43, 70, 81
