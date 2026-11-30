# 63: Insight steering-wheel rim radius, and the conversions that depend on it

Desk research, 2026-11-19 (research loop; queue item 3, taken first because docs/17 and docs/20 depend on it). **Needs the user's review: it shifts the N·m figures used for Δmax and the override effort.** Still to be confirmed with a tape measure.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| W1 | Cararac and AutoPadre steering-wheel cover size tables | 2000 Honda Insight: **14 in (356 mm) outer diameter**, grip **3¾ in (95 mm) circumference** |
| W2 | Same, later model | The 2010–13 Insight is 14.5 in (368 mm): a different car; that's where a 365–370 mm figure would come from |
| W3 | Caveat | Cover-size tables are aftermarket references, not Honda data |

## 2. Derived radius

- Grip diameter = 95 mm / π ≈ **30 mm**.
- Radius to the centre of the grip = (356 − 30) / 2 ≈ **163 mm** (0.163 m).
- docs/17 assumed 0.18–0.19 m and docs/20 assumed 0.18 m: both about **10–15 % too large**.

## 3. Conversions with 0.163 m (for review)

| Quantity | With 0.18 m (earlier docs) | With 0.163 m |
|---|---|---|
| UN R79 override limit 50 N at the rim (docs/17 F1) | ~9 N·m | **8.2 N·m** |
| Insight parking check ≤ 29 N (docs/20) | ≤ 5.2 N·m | **≤ 4.7 N·m** |
| docs/17 hold-torque target 3 N·m, as a rim force | 16.7 N | **18.4 N (≈ 1.9 kgf)** |
| The bench end-stop torque if the stop is at 8–10 N·m | — | 49–61 N at the rim |

- The 3 N·m target still sits at about **37 % of UN R79's 50 N limit**, and the parking-assist check (4.7 N·m) still lands just below the bench assist-curve saturation (about 4.4–5.4 N·m on the docs/20 scale): conclusions unchanged, numbers slightly lower.
- docs/51's lever method doesn't need the rim radius (it uses a 0.250 m bar); only converting to and from rim forces does.

## 4. Action

Measure the car's wheel (outer diameter and grip thickness) and replace 0.163 m if it differs. Then update docs/17 F1 and docs/20 §1 (not edited here).

## Sources

- [Cararac: Honda Insight steering wheel size](https://cararac.com/steering-wheel-size/honda/insight.html)
- [AutoPadre: Honda Insight steering wheel size](https://www.autopadre.com/steering-wheel-size/honda-insight)
- [Autofiles 2000 Insight](https://autofiles.com/honda/insight/2000/); [vehiclesizes.com interior image](https://www.vehiclesizes.com/cars/honda/insight/insight-coupe-2000/images/37702-steering-wheel-manual-gear-dashboard-interior-2000)
- docs/17, 20, 51
