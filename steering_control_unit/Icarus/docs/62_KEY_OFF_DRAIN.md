# 62: Icarus key-off battery drain (rev 2.0)

Datasheet check plus a budget, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Doesn't change Δmax or the FTTI.** It quantifies docs/13 D6 (a hung MCU holding the board on) and suggests one small design change, for the user's review.

## 1. Inputs

| # | Source | Value |
|---|---|---|
| D1 | TI SLVSDJ1A (TPS65381A-Q1), electrical characteristics (local extract from the docs/13 work) | **Standby current ≤ 75 µA** with all regulators off, IGN and CANWU low, 5.8–20 V, T_J < 85 °C |
| D2 | TI E2E threads on TPS65381A-Q1 standby | The industry target cited there: a car should survive about **three months** parked; the allowed draw depends on battery size |
| D3 | Repair-industry guidance (Motor magazine, Snap-on) | A car's total key-off draw should be **under about 50 mA** after modules sleep (10–30 min); OEM figures override this rule of thumb. No per-module budget was found |
| D4 | Battery listings (AutoPadre and others) | The 2000–06 Insight uses a **Group 51 / 51R**-class 12 V battery (B19 also listed); no OEM Ah figure found. Group 51 batteries are typically about 40–45 Ah (**not verified for the Insight's OEM part**) |
| D5 | `hardware/gen/design.py` (rev 1.1, carried into rev 2.0 per docs/11) | Each channel's VBAT monitor divider is **100 kΩ + 10 kΩ from VBAT_P**, always connected |

## 2. Budget (rev 2.0, key off, PMICs in standby)

| Load | Current |
|---|---|
| 2 × TPS65381A-Q1 standby (D1, maximum) | ≤ 0.15 mA |
| 2 × VBAT dividers, 110 kΩ each at 12.6 V (D5) | **0.23 mA** |
| TVS, PTC and capacitor leakage, CAN transceivers unpowered | ~0.01 mA |
| **Total** | **≈ 0.4 mA** |

At 0.4 mA a 40 Ah battery loses about **1 % in 40 days** and about 2 % in three months: well inside D2 and under 1 % of D3's 50 mA car total. Normal key-off drain is not a problem.

## 3. The real drain risk: staying awake (docs/13 D6)

- With the board awake (PMIC on, both MCUs running, relays off) the draw is roughly **150–250 mA** (estimate). If a hung MCU never clears IGN_PWRL (docs/13 D6, docs/12 S1), the board stays on: a 40 Ah battery would be flat in about **7–11 days**. On the Insight that also risks the IMA system, which dislikes a weak 12 V battery (docs/23).
- **Mitigations already planned:** firmware clears IGN_PWRL at every boot with IGN low; the Q&A watchdog resets a hung MCU. **Still open:** whether IGN_PWRL survives that reset (D6). The bench check is cheap: hang the MCU in post-run, measure the board's 12 V current for 10 minutes.

## 4. Small design change (for the user's review)

The two VBAT dividers are the largest key-off load (60 % of the total). Options: raise them to 1 MΩ + 100 kΩ (0.02 mA total; ADC source impedance then needs a buffer or a longer sample time), or read VBAT through the PMIC's DIAG_OUT analog mux, which the design already wires to each MCU (docs/13 D4). Either takes the key-off total to about 0.17 mA.

## Sources

- TI, TPS65381A-Q1 datasheet SLVSDJ1A ([product page](https://www.ti.com/product/TPS65381A-Q1), [datasheet](https://ti.com/lit/gpn/TPS65381A-Q1)); TI E2E: [TPS65381A-Q1 quiescent current](https://e2e.ti.com/support/power-management-group/power-management/f/power-management-forum/650326/tps65381a-q1-quiescent-current), [max current when the vehicle is off](https://e2e.ti.com/support/power-management-group/power-management/f/power-management-forum/820494/tps65381a-q1-max-required-current-consumption-when-a-vehicle-is-off---is-it-ruled)
- Parasitic draw: [Motor magazine, Eye on electronics (2016)](https://www.motor.com/wp-content/uploads/2016/03/5_EYE-ON-ELECTRONICS_0316.pdf), [Snap-on parasitic draw diagnosis](https://www.snapon.com/EN/UK/Diagnostics/News-Centre/technical-focus/Parasitic-Draw-Diagnosis), [Bumper.ca](https://www.bumper.ca/car-advice/ownership/parasitic-battery-drain/)
- Battery size: [AutoPadre Insight battery size](https://www.autopadre.com/battery-size/honda-insight), [CARiD 2000 Insight batteries](https://www.carid.com/2000-honda-insight-car-batteries/), [AHG Auto Service](https://ahgautoservice.com/how-big-is-the-battery-in-a-honda-insight)
- Repo: `hardware/gen/design.py` (VBAT dividers), docs/11, 12, 13, 23
