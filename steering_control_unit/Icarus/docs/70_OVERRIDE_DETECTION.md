# 70: Driver-override detection (SW-03): algorithm and a first offline test

Research plus an offline test on the 2026-11-15 bench captures (research loop, item 1 of `RESEARCH_QUEUE.md`). **The override threshold sits between the zero uncertainty and Δmax (docs/14 R4), so the numbers here need the user's review.** No design value changed; thresholds are in volts until gate G1 gives V per N·m.

## 1. What production systems do

| # | Source | Finding |
|---|---|---|
| D1 | Hyundai-assigned LKA patents (USPTO 12233867, US 2022/0234582) | **Two thresholds with hysteresis** (activate above B, cancel below a lower value) so override doesn't chatter when torque hovers near the line. Example numbers: reference threshold **2.0 N·m**, reduced by 0.5 N·m in some modes; a phased scheme lowers **3 → 2 N·m** and the **dwell time 500 → 300 ms** |
| D2 | GM, USPTO 8965633 (speed-adaptive override detection) | The threshold adapts to the **steady-state torque the road demands** (curvature, vehicle parameters, disturbances), so holding a curve isn't read as override |
| D3 | USPTO 12428058, 10589785, 12005933 | Alternatives: compare the **expected** steering torque or angle with the measured one; a large difference means the driver is acting |

## 2. Proposed algorithm (both channels, 1 kHz)

1. Driver torque `T = mean(VT3_raw, VT6_raw) − zero`, ratiometric to Vcc2, read against the T/S GND tap (docs/14 R3). The zero comes from key-on and straight-running updates (docs/32), never while engaged.
2. Low-pass at about **10 Hz** (98 % of the signal is below 5 Hz, docs/14; this rejects the 5–6 mV noise and road chatter).
3. **Hysteresis + dwell (D1):** override when |T| > T_on for ≥ 20 ms (fast, for SG2) **or** |T| > T_soft for ≥ 300 ms (deliberate, gentle takeover); clear only below T_off for ≥ 500 ms.
4. **Sign check:** torque **against** the commanded Δ direction overrides at the lower threshold; torque **with** Δ is the driver helping and uses the higher one.
5. Before the hard override, **scale Δ down as |T| rises** (docs/21, docs/55), so the hand-over is smooth.
6. Later (D2): raise T_on by the expected steady-state torque in a curve, once the planner provides curvature.

## 3. Offline test on the bench captures (thresholds in volts, 20 ms dwell)

Flags raised per session; "turning" = |steering rate| > 20 °/s, "still" = rate < 1 °/s (note that "still" includes **holding against an end stop**, which is real driver torque):

| Session | T_on = 0.05 V | 0.10 V | 0.15 V | 0.20 V |
|---|---|---|---|---|
| 221920 (gentle) | still 0.8 % / turning 91 % | 0.5 / 85 % | 0.3 / 77 % | 0.1 / 69 % |
| 222842 (guided steps) | 3.2 / 95 % | 1.4 / 91 % | 0.4 / 76 % | 0.0 / 60 % |
| 224026 (free, end-stop holds) | 21.7 / 93 % | 8.7 / 88 % | 6.7 / 83 % | 4.7 / 66 % |
| 224602 (lock to lock, held at stops) | 8.6 / 91 % | 8.4 / 87 % | 8.0 / 83 % | 7.8 / 74 % |

- In the two sessions without end-stop holds, **0.10 V** catches about 85–90 % of turning samples with ≤ 1.4 % flags at rest; the "still" flags in the other two are mostly genuine torque against the stops.
- On the docs/20 estimate (0.13–0.16 V per N·m), 0.10 V is about **0.6–0.8 N·m**, well under the Hyundai 2 N·m example and under the likely Δmax (~3 N·m ≈ 0.4–0.5 V), which leaves room for the hysteresis band (docs/14 R4).
- Bench caveat: a free rack has no aligning torque, so real-car turning torque is higher, which helps detection; road noise is higher too. Repeat on V0 car data.

## 4. For the user's review

T_on ≈ 0.10 V (≈ 0.7 N·m, after G1), T_soft ≈ 0.06 V for 300 ms, T_off ≈ 0.04 V for 500 ms, sign-dependent as in step 4. All to be confirmed after G1, the drift test (docs/32) and V0 data.

## Sources

- Patents: [USPTO 12233867](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12233867), [US 2022/0234582](https://uspto.report/patent/app/20220234582), [USPTO 8965633](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8965633), [USPTO 12428058](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12428058), [USPTO 10589785](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10589785), [USPTO 12005933](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12005933), [USPTO 10155515](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10155515)
- Bench data: `data_capture/bench_data/2026-11-15/*/merged.csv`; docs/14, 20, 21, 25, 32, 55
