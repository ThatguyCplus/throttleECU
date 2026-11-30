# 49: Measuring EPS motor current on the bench

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Needed for docs/14 phase 0 and the assist-against-Δ curve that docs/26 turns into a hands-off a_y. **Doesn't change Δmax or the FTTI**; the purchase is the user's call (no order placed).

## 1. Constraints from the repo

- `EPS_PINOUT.md`: motor wires M+ / M− / PG (A3 / A1 / A4) are 40 A-class, switched on both sides, **"never electrically, clamp only"**. So no shunt in the motor wire: non-contact only.
- The EPS PWM is about 20 kHz (docs/27); the motor's inductance averages it, so what matters for assist torque is the **average current** up to a few tens of hertz. The Hantek at 800 Sa/s sees exactly that.
- Up to ~14 % supply sag at the stops (docs/14) suggests tens of amps peak; a 50–100 A range covers it.

## 2. Options found

| # | Product (source) | Range | Bandwidth | Output | Price seen |
|---|---|---|---|---|---|
| M1 | UNI-T UT-P41 (TestEquity) | 50 mA–100 A | DC–100 kHz | BNC, 100 mV/A and 10 mV/A | ~$595 |
| M2 | BK Precision CP62 | 50 mA–100 A peak | DC–300 kHz | BNC | ~$588 |
| M3 | Tektronix A622 | up to 100 A | DC–100 kHz | BNC | ~$1,220 |
| M4 | Micsig CP503B (Batronix) | 30 A rms / 50 A peak | DC–50 MHz | BNC | more bandwidth than needed |
| M5 | Hioki 3273-50 | — | — | needs probe power or the optional supply | — |

## 3. Recommendation (for the user)

> **Update (docs/61):** the repo's logger already specifies a **YHDC HSTS016L ±50 A split-core Hall clamp** (12.5 mV/A, DC–25 kHz per some listings) with a 10 k / 47 k divider. That's the cheap option this doc couldn't verify; it can go on a spare Hantek channel too.

- **Any DC Hall clamp with ≥ 50 A range, DC to ≥ 10 kHz and a BNC output** does the job: M1 or M2 at about $590 are the cheapest scope-grade ones found. Check whether it needs external probe power (M5's case): the Hantek 1008B gives none, so pick a battery-powered clamp.
- **Set it to 10 mV/A** on the Hantek's ±1 V range for up to 100 A, or 100 mV/A for finer resolution below 10 A; log it on a spare channel (CH5) next to VT3/VT6.
- **Cheaper alternative (unverified, check before buying):** a split-core DC Hall current transducer with a 0–5 V output, read by the Hantek or the logger. Accuracy is lower but enough for the shape of the assist curve.
- **Zero it with the EPS key-on and the engine off** (motor relay open), before every session; Hall clamps drift with temperature.
- Until a clamp is bought, the NEP supply-sag proxy (docs/14 §2.2, `bench_design_numbers.py`) keeps working as a relative measure.

## Sources

- [UNI-T UT-P41 (TestEquity)](https://www.testequity.com/product/20005234-UT-P41)
- [BK Precision CP62](https://www.bkprecision.com/products/accessories/CP62)
- [Tektronix current probes and clamps overview](https://docs.ampnuts.ru/eevblog.docs/Tektronix/Probes/Oscilloscope%20Current%20Probes%20%26%20Clamps%20_%20Tektronix.pdf)
- [Micsig CP503B (Batronix)](https://www.batronix.com/shop/measurement/probes/Micsig-CP503B.html)
- [Hioki 3273-50 (TestEquity)](https://www.testequity.com/brand/Hioki/category/All/20729-1-3273-50)
- [Instek GCP-530](https://www.tequipment.net/InstekGCP-530.html?b=y), [LeCroy T3CP50-50](https://www.tequipment.net/LeCroy/T3CP50-50/Oscilloscope-Current-Probes/)
- Repo: `data_capture/EPS_PINOUT.md` (clamp only), docs/14, docs/26, docs/27
