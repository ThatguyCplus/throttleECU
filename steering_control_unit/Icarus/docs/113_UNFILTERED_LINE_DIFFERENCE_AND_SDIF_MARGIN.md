# 113: The unfiltered VT6 − VT3 difference, and the guard's SDIF margin

Offline analysis of the four bench sessions plus a scope check, 2026-11-20 (research loop; queue empty). docs/14 found VT6 − VT3 within **±13 mV after a 20 Hz low-pass**. The CH-C guard's **SDIF** window is **±0.10 V** (docs/87) and sees the lines through the taps' **1 MΩ / 100 pF (~1.6 kHz)** only, with no debounce (docs/103). So the relevant number is the **unfiltered** difference. **Doesn't change Δmax or the FTTI; it bears on guard false trips (availability) and on ε_diff (docs/14 R5). The thresholds are the user's.** No design value changed.

## 1. Measurement conditions

Hantek 1008B, roll mode, 800 Sa/s per channel (docs/111). Sources disagree on its resolution (a retailer says 12-bit, a listing says 8-bit). The data shows **10 mV steps** on these ranges, and bandwidth is quoted around **100 kHz**. The difference below uses VT6 − 1.003 · VT3 (the docs/14 gain), median removed.

## 2. Results

| Session | p99 \|Δ\| | p99.99 \|Δ\| | Max \|Δ\| | Max line slew |
|---|---|---|---|---|
| 221920 (gentle) | 20 mV | 40 mV | 40 mV | 14 V/s |
| 222842 (steps) | 20 mV | 35 mV | 50 mV | 14 V/s |
| 224026 (free, fast, end stop) | 20 mV | 60 mV | **110 mV** | 36 V/s |
| 224602 (lock to lock, end stops) | 30 mV | 80 mV | **110 mV** | 56 V/s |

- **Not a lag between the lines:** the difference doesn't track slew rate (correlation 0.04), and the best time shift of VT6 against VT3 is zero samples. The lines really are in phase sample for sample (consistent with docs/59).
- **The large values are isolated single samples**, alternating in sign, with neighbours near zero, so they're one-channel glitches, not a coherent offset. In 224602 they **cluster at the left end stop** (SAS ≈ −590°), where motor current is highest. That points to **motor-current pick-up or scope artefacts**, not sensor behaviour.
- Samples at or above 80 mV: 1–2 per 60 s session.

## 3. What it means for the guard

- Against a ±0.10 V SDIF window, the **ordinary** difference (p99.99 ≤ 80 mV) has some margin; the **isolated spikes reach the window**.
- If those spikes are **real** on the lines (EMI at high motor current), the guard, with no debounce and a latch to key-off (docs/88), would **trip at end stops**: a safe but irritating availability loss, especially during parking.
- If they're **scope artefacts**, the guard is fine. This data can't tell the two apart (800 Sa/s, 10 mV steps).

## 4. Proposals (for the user's review)

1. **Measure properly:** a faster scope (≥ 100 kSa/s, ≥ 12-bit) or a differential probe directly on VT6 − VT3 during lock-to-lock with full assist. That decides whether the spikes are real. It's the same capture docs/81 and 111 ask for.
2. **Guard qualification time** (docs/103 §3 item 2: about 100–200 µs on the trip input) would also reject single short spikes, if they're real.
3. **SM-08 / SDIF firmware checks** already debounce over 5 ms (docs/46), so they're unaffected; size ε_diff on the p99.99 figure (≤ 80 mV) plus margin, not on the filtered ±13 mV.
4. **Twist and route** the torque lines as in docs/103 to reduce motor-current pick-up at end stops.

## Sources

- Data: `data_capture/bench_data/2026-11-15/*/merged.csv`; docs/14 §2.1, 46, 59, 87, 88, 103, 111
- Hantek 1008B: [The Debug Store listing](https://thedebugstore.com/products/hantek-1008b-automotive-oscilloscope), [Hantek 1008 manual (ManualsLib p. 83)](https://www.manualslib.com/manual/1308051/Hantek-1008.html?page=83), [Hantek1008 manual (gotronik)](https://gotronik.pl/images/Hantek1008_Manual.pdf), [element14 forum](https://community.element14.com/technologies/test-and-measurement/f/forum/39679/anyone-familiar-with-the-hantek-1008/148963), [OpenTraceLab, Hantek 1008C](https://opentracelab.github.io/website/hardware/mixed-signal-devices/hantek-1008c), [Newegg listing](https://www.newegg.com/hantek1008b-diagnostic-digital-oscilloscope/p/2A7-0144-00049)
