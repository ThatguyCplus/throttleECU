# 67: Reading the EPS lamp's blink codes from the scope or logger

Research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Lets the bench read stored DTCs automatically from the WLP line (B13) instead of counting by eye, which phase 5 and every erase step (docs/42) need. **Doesn't change Δmax or the FTTI.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| B1 | Insight EPS manual, pp. 6–8 and Fig. 5 | With **SCS shorted to ground before IG on**, wheels straight, engine off, the lamp shows each DTC as **long blinks (tens) then short blinks (units)**: DTC 23 = 2 long + 3 short. Codes repeat until IG off. No durations are given in the figure |
| B2 | Honda ABS flash-code procedure (Jazz service manual) | A comparable Honda module uses about **1.3 s** pulses, sub-second gaps inside a code and multi-second pauses between codes: a guide to the order of magnitude only, not the EPS timing |
| B3 | Honda PGM-FI and SRS blink descriptions (Civic, S2000 manuals; Honda-Tech) | Same long = tens, short = units scheme across Honda modules of the era; multiple codes shown lowest to highest with a pause between them |
| B4 | `EPS_PINOUT.md` | WLP (B13) is an **open-collector low-side** output: **0 V = lamp ON**, battery voltage = lamp OFF. The logger already records it as a state bit (docs/61) |

## 2. Decoder (proposed, firmware or Python)

1. Sample WLP at ≥ 100 Hz (the logger's 1 kHz is plenty; a Hantek channel at 800 Sa/s works too).
2. Find ON pulses (WLP low). **Learn the timing from the data** rather than hard-coding it: cluster pulse widths into two groups (long vs short); gaps similarly into "inside a code" vs "between codes".
3. Within each code, count long pulses (tens) and short pulses (units); collect codes until the sequence repeats.
4. Map to the manual's DTC list (`EPS_PINOUT.md`), and flag the latching ones (11, 15, 16, 17, 18, 67).
5. First run: record one known code (for example the DTC 23 the bench can produce by stopping NEP with the motor relay closed, if safe) to calibrate the long/short widths, then store them.

## 3. Use on the bench

- After each phase 5 run (docs/14) and after every erase: read codes automatically and log them with the run.
- The same channel catches an unexpected lamp during any test: a stop condition (docs/14 §5.4).

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, pp. 6–8, Fig. 5 (local copy `Desktop/Honda-Insight-2000-2006/electrical_power_steering.pdf`; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- Honda Jazz, [How to troubleshoot the ABS](https://hondziarze.duckdns.org/jazz/A00/HTML/06/SAA2E06K70100000000BBAT00.HTML), [How to troubleshoot the SRS](https://hondziarze.duckdns.org/jazz/A00/HTML/00/SAA2E00K79100000000BBAT00.HTML)
- Honda S2000 manual, [DTC blink display (ManualsLib p. 655)](https://www.manualslib.com/manual/466755/Honda-S2000.html?page=655); Civic, [service check signal method](https://www.manualslib.com/manual/813630/Honda-Civic.html?page=512); [Honda-Tech SRS code thread](https://honda-tech.com/forums/tech-misc-15/troubleshooting-srs-constantly-illuminates-during-code-checks-2106381-printthread); Vehicle Service Pros, [Honda service check signal function](https://www.vehicleservicepros.com/tsbs/article/53092742/honda-service-check-signal-function-2019-07-15)
- Repo: `data_capture/EPS_PINOUT.md`, docs/42, 61
