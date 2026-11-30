# 108: How CH-B's shutdown signals reach the coil, and a hardware fast-discharge for them

Schematic trace plus research, 2026-11-20 (research loop; follows docs/89 and 107). docs/107 left one estimate open: whether a **CH-B watchdog, supply or ESM fault** turns the coils off quickly, or only through the 10 ms gate decay. This doc traces it and refines the fix. **It changes reaction-time estimates in the FTTI chain: user's review.** No design value changed.

## 1. What the schematic does (`design.py` rev 1.1)

- CH-B's SM-03 gate is an **SN74LVC1G11-Q1 three-input AND**: **PWM_EN_B AND ESM nERROR AND SUP_OK_B** (SUP_OK_B = TPS3850 watchdog output wired-AND with the TPS3702 window). Its output is **PUMP_B**, the **input of the charge pump**.
- So every CH-B shutdown cause (firmware stops the PWM, the watchdog fires, the supply leaves its window, the ESM flags an error) **only stops the pumping**. The gate (100 nF) then decays through the 100 kΩ bleed: **6–17 ms** (docs/89) before the low-side BSS138s release.
- CH-A's equivalent gate drives the **enable of the TPS1H100 high side** directly: µs.

## 2. What the sources say

| # | Source | Finding |
|---|---|---|
| D1 | USPTO 9112494 (charge-pump-driven switch with rapid turn-off) | A charge-pump drive **falls only slowly** when the pump stops, because its capacitances must discharge; the patent adds a **dedicated rapid turn-off path** |
| D2 | TI TPS1200-Q1 data sheet | Gate drivers give a **separate pull-down output** for fast gate discharge, tied straight to the gate, independent of the pull-up (charge pump) path |
| D3 | USPTO 10917081 (soft shutdown) | Fast turn-off can cause spikes in power stages, so some drivers slow it on purpose; for a **12 mA relay coil with a Zener clamp** (SM-12) that concern doesn't apply |
| D4 | USPTO 9774322 / 10511303 (watchdog-enabled hold-off pumps) | A **PWM watchdog** that detects missing edges and actively **forces the switch off** rather than waiting for decay |

## 3. Correction to docs/107

- **CH-B hang (P5):** CH-A, still alive, sees the **link timeout in 3 ms** (docs/106) and drops its high side in µs, so the relays release about **9 ms** after the hang. CH-B's own 11 ms watchdog plus 6–17 ms decay is the slower, second path. docs/107's 23–34 ms for this case was the slower path only; the effective figure is about **9–12 ms** while CH-A is healthy.
- **CH-A faulty but running (P2)** stays the long one: CH-A won't drop its high side, so only CH-B's slow decay ends it (18–29 ms).

## 4. Refined fix (for the user's review)

docs/89 offered a 10 nF gate (E1) or a GPIO-driven discharge FET (E2). Better, from D1, D2, D4:

| Option | How | Effect |
|---|---|---|
| **E2'** | A small NMOS from GATE_B to ground, driven by **NOT (nERROR AND SUP_OK_B)**: the **non-PWM** part of the SM-03 AND, inverted (one gate, e.g. a 74LVC1G00-Q1 NAND on +3V3_B with a pull-up so loss of +3V3_B also turns it on) | Watchdog, supply and ESM faults turn the coil off in **µs**, in hardware, without firmware |
| E1 | 10 nF gate instead of 100 nF (τ 1 ms) | Covers the remaining case (firmware stops PWM, or the pin sticks) in about 1–2 ms |
| Both | E2' + E1 | Every CH-B cause: µs (hardware faults) or ~2 ms (PWM stop). docs/107 P2 drops to about **13 ms** |

Design notes: the discharge FET must not be able to **turn the coil on** (it only pulls the gate down), so it can't create an unsafe failure; its own stuck-on fault means "CH-B can't enable", which is safe and caught by the key-on relay proof test (SM-09). Its stuck-off fault is latent; the docs/89 E3 key-on timing test (assert the watchdog test input, time the LSN readback) covers it.

## Sources

- [USPTO 9112494 (charge-pump switch, rapid turn-off)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9112494), [USPTO 9774322](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9774322), [USPTO 10511303](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10511303), [USPTO 10917081 (soft shutdown)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10917081), [USPTO 10079596](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10079596); TI [TPS1200-Q1 data sheet](https://www.ti.com/document-viewer/lit/html/SLUSEZ3A/GUID-0B5B2D20-BF38-4C57-9FF0-98119A444366)
- Repo: `hardware/gen/design.py` rev 1.1 (SN74LVC1G11-Q1 SM-03 gates, PUMP_B, GATE_B, BSS138 low sides); docs/04 (SM-03, SM-04, SM-09, SM-12), 89, 106, 107
