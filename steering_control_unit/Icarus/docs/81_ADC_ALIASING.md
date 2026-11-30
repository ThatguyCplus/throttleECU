# 81: ADC aliasing of the EPS motor's 20 kHz PWM

Desk research plus arithmetic on the rev 1.1 schematic, 2026-11-20 (research loop; queue empty; no doc covered sampling and aliasing). docs/27 notes the torque lines run next to a ~20 kHz motor bridge. This doc asks what the MCUs' **1 kHz** safety sampling makes of that ripple. **It bears on the readback tolerances ε (docs/43) and adds up to ~1 ms to the detection chain (docs/46), so §3 needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| L1 | Imperix PN258 (sampling techniques for power electronics) | Content above half the sample rate **folds back** to \|f_signal − k·f_sample\|. A PWM line sampled near a multiple of its frequency becomes a **slow beat or a DC offset**. Analog anti-alias filtering is the remedy when sampling can't be synchronised to the PWM |
| L2 | USPTO 12656403, 9632121 (power-converter current sensing) | Sampling **synchronous** with the switching puts the alias at 0 Hz on purpose; sampling at an unlucky rate (example: 4.8 kHz) gave **low-frequency undulation of the average** |
| L3 | Zamiri et al., IJEPES 2021 | Low alias frequencies from PWM sampling caused **steady-state fluctuation** of the measured output |
| L4 | USPTO 7650220 (engine-controller anti-alias acquisition) | An automotive ECU example: a fast acquisition loop with filtering feeding a slower control loop to avoid aliasing |
| L5 | TI SPRAD55 (C2000 ADC oversampling) | Burst-mode SOCs with a trigger repeater take several conversions per trigger; **accumulate, don't average early** (keeps the low bits). The oversampled rate must still be above Nyquist for what's on the input |
| L6 | (gap) | The Insight EPS's actual PWM frequency and ripple amplitude on VT3/VT6 aren't published; docs/27 E4 gives ~20 kHz as typical for EPS motors |

## 2. The arithmetic on rev 1.1

- Each MCU tap is **1 MΩ + 100 pF** before the follower (`design.py`, overlay and guard sheets): a first-order corner at **≈ 1.6 kHz**. At 20 kHz that attenuates by about **12.5× (−22 dB)**. The 10 k / 20 k ADC dividers after the followers have no capacitor (rev 1.0 note).
- So **any 20 kHz ripple on the line reaches the ADC at about 8 %** of its size. Sampled once per 1 kHz tick, it doesn't average out. Because the EPS's PWM clock isn't tied to the MCU's, 20 kHz against 1 kHz × 20 aliases to **|f_PWM − 20 kHz|**: a few hertz if the EPS clock is off by 0.01 %, i.e. a **slowly wandering offset**, exactly the kind of error L2 and L3 describe.
- Scale: if the motor induces 50 mV peak-to-peak on a line at full assist (unmeasured; docs/27 asks for this measurement), the ADC sees **≈ ±2 mV** of slow wander. The whole docs/43 accuracy budget is **8.5 mV worst case**. That one term could take a quarter of it, and it could make the SM-08 readback or the SDIF check trip spuriously at high assist, or hide a small real error.
- The **guard (CH-C)** is analog with the same 1 MΩ / 100 pF buffers; a comparator has no sampling, so it sees the attenuated ripple directly as ±2 mV of noise on a 0.25 V / 0.10 V threshold: harmless.

## 3. Options (for the user's review)

| # | Option | Effect | Cost |
|---|---|---|---|
| A1 | **Oversample and accumulate:** per 1 ms tick, take e.g. 64 conversions spread evenly over the tick (64 kSa/s per channel, above 2 × 20 kHz), accumulate, then use the sum (L5) | A 1 ms boxcar spread over the period suppresses the 20 kHz content and its alias strongly; also cuts white noise by ~8× | ADC load is small on the F280049C and TMS570 (MSa/s ADCs); adds a **1 ms average delay**, about 0.5 ms of group delay, to docs/46's budget |
| A2 | Add a capacitor at each ADC divider (second pole) | Steeper analog filter | A hardware change; slows the readback a little |
| A3 | Measure first: scope VT3/VT6 at the EPS connector and at the tap output **at full assist** (motor current flowing) with a scope fast enough for 20 kHz (the Hantek at 800 Sa/s can't; docs/27) | Gives the real ripple, decides whether A1 alone is enough | Bench time only |

Suggested: **A3, then A1 in firmware** (it costs nothing in hardware and fits the oversampling the F28004x ADC is built for). Keep A2 as the fallback if A3 shows large ripple. Note the 1 ms averaging in docs/46's timing table and docs/43's budget.

## Sources

- Imperix, [sampling techniques for power electronics (PN258)](https://imperix.com/doc/PN258), [synchronous averaging](https://imperix.com/doc/help/synchronous-averaging)
- Patents: [USPTO 12656403](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12656403), [9632121](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9632121), [7650220](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7650220), [9106505](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9106505)
- Zamiri et al., [IJEPES 2021 (PWM sampling aliasing in HIL)](https://repositorio.uam.es/bitstream/10486/700735/1/analysis_zamiri_int_j_electr_power_energy_sist_2021.pdf); Plexim forum, [PWM harmonic spectrum](https://forum.plexim.com/t/pwm-harmonic-spectrum-analog-and-digital-controllers-compared/2948); [Electro-Tech-Online, H-bridge PWM sampling and aliasing](https://www.electro-tech-online.com/threads/h-bridge-pwm-frequency-sampling-time-and-aliasing.89799/)
- TI, [SPRAD55 ADC oversampling](https://ti.com/document-viewer/lit/html/sprad55)
- Repo: `hardware/gen/design.py` rev 1.1 (1 MΩ + 100 pF taps, 10 k/20 k dividers, guard buffers); docs/14, 27, 43, 46
