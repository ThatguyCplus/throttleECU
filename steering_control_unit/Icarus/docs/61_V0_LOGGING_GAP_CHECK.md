# 61: Logging for vehicle stage V0: what `eps_logger` already does, and the gaps

Repo review plus a parts check, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Stage V0 (docs/14 §5.6) is logger-only in the car, and it is where docs/59 asks to confirm the in-phase VT3/VT6 on the car itself. **Doesn't change Δmax or the FTTI.**

## 1. What `data_capture/firmware/eps_logger` already records

| Item | Status in the repo |
|---|---|
| VT3, VT6 | **Sampled at the same instant** (ADC0 + ADC1), 12-bit, 1 kHz, through 1 MΩ + 1.8 MΩ dividers and buffers (5 V → 3.21 V): about **1.25 mV per count at the sensor**, 8× finer than the Hantek's 10 mV |
| Vcc2, +B | Yes, 1 kHz |
| Motor current | Yes: a **YHDC HSTS016L ±50 A split-core Hall clamp** on the GRN (M−) wire, zeroed automatically while the motor relay is open |
| VSP, NEP | Edge counts and last-edge timestamps per record |
| IG1, WLP (lamp), RT+ | Digital state bits per record |
| Lead diagnostics | Open, out-of-range and plausibility flags against the Honda manual's values |
| Record | 32 bytes at 1 kHz = **about 115 MB per hour** on SD |
| Status | **Never compiled on hardware** (README: "not yet verified on hardware") |

## 2. Gaps for V0

| # | Gap | Fix |
|---|---|---|
| G1 | **No steering angle**: the logger doesn't read the SAS on CAN | Add the 0x25 decoder from `eps_bench_nep` (same Feather M4 CAN) as a second record type, or run the bench Feather alongside and merge by time |
| G2 | **Never compiled or tested** | Compile, then run it on the bench next to the Hantek for one session and compare VT3/VT6, current and NEP |
| G3 | HSTS016L specs vary by listing (bandwidth "DC" to "DC–25 kHz", zero offset ≤ ±15 mV, 1 % class quoted for some variants; no official datasheet found) | Get the YHDC datasheet for the exact variant bought; the logger's own zero-at-relay-open handles offset |
| G4 | Lateral acceleration for docs/26 (aligning gradient) | Not on the logger; a phone's accelerometer, time-synced by a sync pulse, is enough for V0 |

**docs/49 follow-up:** the repo had already chosen a cheap clamp (HSTS016L, about the price of a meal) for the logger. For the bench, that sensor on a spare Hantek channel (via the same 10 k / 47 k divider) is a cheaper start than a $590 scope probe.

## 3. V0 run sheet (proposed)

Key on (engine off) → logger `c` install check → engine on, `c` again → one minute of slow lock-to-lock with the car still → a short drive on private ground at walking pace → key off. Confirm VT3/VT6 in phase on the car (docs/59), the rest level and noise, the motor-current zero, and that no lead diagnostic fires.

## Sources

- Repo: `data_capture/firmware/eps_logger/README.md`, `config.h`, `log_format.h`; `data_capture/BOM.md` (HSTS016L line)
- HSTS016L listings (no official datasheet found): [Zbotic 50 A](https://zbotic.in/product/yhdc-hall-split-core-current-sensor-hsts016l-50a-2-5v%c2%b10-625v/), [Zbotic 100 A, 1 %](https://test.zbotic.in/?p=231629), [datasheets.com entry](https://www.datasheets.com/beijing-yaohuadechang-electronic-co-ltd-yhdc/hsts016l), [Cirkit Designer](https://docs.cirkitdesigner.com/component/df4fc018-f325-4590-9ca7-d01ff2b844f8/yhdc-current-sensor-hsts016l-200a), [Made-in-China listing](https://www.madeinchina.com/mall/show-Yhdc-Input-10A-200A-Ouput-2-5plusmn-0-625V-1-65Vplusmn-0-625V-AC-DC-Hall-Effect-Split-Core-Current-Sensor-Hsts016L_1047912.html)
- docs/14, 26, 49, 59
