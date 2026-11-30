# 74: Overlay bandwidth and EPS loop stability (SG5)

Desk research, 2026-11-19 (research loop; queue empty). SG5 (no oscillating or too-fast overlay, HE9) relies on SM-07, an RC slew limit with τ "TBD-DATA, about 10 ms". This doc looks at what frequencies the EPS amplifies, and so how much bandwidth Δ should have. **The hardware τ is still TBD-DATA, and the firmware slew is user decision U8 in docs/50 (1.0 or 1.5 s from zero to full). A slower filter on Δ also slows how fast a stuck Δ can build, so it relates to the FTTI argument: user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| B1 | USPTO 12195107 / 12280842 / 12377909 (EPS control device family) | The **torsion bar's elasticity** makes a resonance where the loop gain rises sharply. **Higher assist gain moves it to a higher frequency**; a stabilisation compensator is needed to keep the wheel from oscillating |
| B2 | USPTO 11370477, 11034382, 8140222 | Steering inputs that matter are **≤ 5 Hz**; EPS units apply **phase-lead compensation** to the torque-sensor signal there (one example: lead zero 1.0 Hz, pole 1.3 Hz), sometimes second-order and **scheduled with assist gain**. A disturbance observer at ~5 Hz, up to ~10 Hz |
| B3 | IFAC 2008 (Skogestad proceedings 1035, 3283); Grenoble HAL 01597586; IFAC 2020 0037 | The compensator trades agility against stability and robustness; gain-scheduled phase keeps the loop stable at every assist level |
| B4 | SAE 2019-01-1516; JSAE 2025 | **High assist gain and a nonlinear assist map** cause oscillation and instability, worst at **low speed** where the gain is highest |
| B5 | USPTO 6725965, 9254862, 8267220, 8626394, 8335611 | Steering-wheel vibration (shimmy, brake judder) sits at **about 10–20 Hz**; EPS units filter the torque signal and some **add motor torque near that band** to damp it |

## 2. What this means for Icarus

- Δ enters at the **same point as driver torque**: whatever the EPS does to the torque signal, it does to Δ. The phase-lead and vibration-damping paths (B2, B5) **amplify** fast changes in that signal.
- The bench data shows the driver's own signal is **98 % below 5 Hz** (docs/14). A planner command has no reason to contain more.
- **SM-07 at τ ≈ 10 ms is a 16 Hz corner**: it passes the 10–20 Hz band where the EPS is sensitive (B5), and only gently (first order). A step in Δ still has energy there.
- The worst place is **low speed** (B4) and **on the steep part of the assist curve** (docs/73 §2.1), where the local gain is highest.

## 3. Options (user's review; hardware τ and U8)

U8's slew (full Δ in 1.0–1.5 s) already bounds the **amplitude rate** of slow moves, but a slew limit alone allows a small, fast oscillation below that rate, which is why W1 and W4 are listed separately.

| # | Option | Effect | Trade-off |
|---|---|---|---|
| W1 | Keep τ ≈ 10 ms in hardware and band-limit Δ **in firmware** to ~3–5 Hz (second-order, e.g. critically damped) | Removes the 10–20 Hz content; hardware stays the fault backstop | Needs both channels to agree on the filter (SW-04 recomputes the envelope) |
| W2 | Raise the hardware τ to ~30–50 ms (3–5 Hz corner) | Same band limit, now independent of firmware; also slows any stuck-Δ build-up | The planner's fastest correction gets slower; check against docs/45's production LKA rates |
| W3 | Firmware **rate limit** on Δ (V/s), i.e. the U8 slew, matched to production LKA torque-rate limits (docs/45) | Bounds jerk at the wheel independently of frequency | Doesn't stop a slow oscillation below the limit |
| W4 | **Oscillation monitor:** count Δ sign reversals or band-pass energy at 5–20 Hz in Δ or VT_EPS; disengage over a threshold | Directly detects HE9 whatever its cause (planner loop, EPS interaction) | Threshold from bench data; may need V0 data |

Suggested: **W1 + W3 + W4**, with W2 decided together with the FTTI review, since a slower hardware τ helps the stuck-Δ case.

## 4. Bench test (adds to docs/14 phase 4/5, DAC rig, inside the 2.20–2.80 V bound)

Sweep a small Δ (±0.05 V, inside the dead band, then just outside it) through 0.5–25 Hz with the rack free and hands off, record NEP, VT3/VT6 and motor current (docs/49), and find where the EPS response peaks. That gives the real resonance for this EPS and sets W1's corner. Stop on any lamp or audible shake (docs/14 §5.4).

## Sources

- Patents: [USPTO 12195107](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12195107), [12280842](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12280842), [12377909](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12377909), [11370477](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11370477), [11034382](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11034382), [8140222](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8140222), [6725965](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6725965), [9254862](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9254862), [8267220](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8267220), [8626394](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8626394), [8335611](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8335611)
- Papers: [IFAC 2008 paper 1035](https://skoge.folk.ntnu.no/prost/proceedings/ifac2008/data/papers/1035.pdf), [IFAC 2008 paper 3283](https://skoge.folk.ntnu.no/prost/proceedings/ifac2008/data/papers/3283.pdf), [HAL 01597586](https://hal.univ-grenoble-alpes.fr/hal-01597586v1/document), [IFAC 2020 paper 0037](https://ifatwww.et.uni-magdeburg.de/ifac2020/media/pdfs/0037.pdf), [SAE 2019-01-1516](https://saemobilus.sae.org/papers/a-control-strategy-reduce-torque-oscillation-electric-power-steering-system-2019-01-1516), [JSAE 2025](https://www.jstage.jst.go.jp/article/jsaeronbun/56/1/56_20254028/_article/-char/en)
- Repo: docs/02 (HE9, SG5), 04 (SM-07), 14, 45, 49, 50 (U8), 64, 73
