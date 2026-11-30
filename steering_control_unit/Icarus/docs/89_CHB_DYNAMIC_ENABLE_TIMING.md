# 89: How fast CH-B's dynamic enable actually turns the coils off

Schematic review plus research, 2026-11-20 (research loop; queue empty). docs/04 §4 budgets **"enable removal (GPIO → AND gate / charge-pump collapse) ≤ 1 ms"**, and docs/46 adds it up to about 13 ms in total. The CH-B low side is a charge-pumped gate (SM-04) whose **gate RC is 10 ms**. This doc works out the real turn-off time. **It changes the fault-reaction budget used in the FTTI argument: user's review.** *Arithmetic on the rev 1.1 schematic; measure on the board.* No design value changed.

## 1. The circuit (`design.py` rev 1.1)

- PWM on PUMP_B → 100 nF → PUMPX_B, clamped to ground by a BAT54 and peak-detected by a second BAT54 into **GATE_B, 100 nF to ground, 100 kΩ bleed** (τ = **10 ms**). GATE_B drives the **BSS138Q** low-side FETs of both coils (COIL1_LO, COIL2_LO) in series with the guard FET.
- Gate voltage while pumping: about 3.3 V − 2 × V_F(BAT54) ≈ **2.8 V**.
- Relays are now **Omron G6K-2F-Y 12 VDC** (not the P2/TX2 parts docs/24 timed).

## 2. What the sources say

| # | Source | Finding |
|---|---|---|
| E1 | Diodes BSS138 / BSS138Q data sheet (DS30144) | V_GS(th) **0.5 V min, 1.2 V typ, 1.5 V max** at 250 µA. (Some distributor pages list 1.2 V as the maximum; the data sheet says 1.5 V.) Threshold falls as temperature rises |
| E2 | Omron G6K data sheets (CERN copy, distributor copies) | G6K-2F-Y release time **≤ 3 ms** (typ ~1.3 ms); must-operate ≤ 80 % of rated. The must-release percentage wasn't visible in the copies found |
| E3 | USPTO 6462606, 6373333 (vital AND gate), 10480811 (gas-valve relay driver), EP 3029836 | The **dynamic enable** pattern: a charge pump gives drive only while a square wave runs; stuck-high, stuck-low or shorted parts give no drive. None of them gives a turn-off time requirement; that's set by the application |

## 3. Turn-off time

When CH-B stops the PWM (or its pin sticks), GATE_B decays through 100 kΩ from ~2.8 V. The coil current stops when V_GS falls to about V_th (at 12 mA coil current the FET is already in its linear region near threshold). So t_off ≈ τ · ln(2.8 V / V_th):

| BSS138 V_th | t_off |
|---|---|
| 1.5 V (max) | ≈ 6 ms |
| 1.2 V (typ) | ≈ 8.5 ms |
| 0.5 V (min) | ≈ **17 ms** |
| hot, below the 0.5 V min | > 17 ms |

Add the relay release (≤ 3 ms) and the 5 ms debounce:

| Path | Today's budget (docs/04, 46) | Estimated |
|---|---|---|
| CH-A drops its high side (TPS1H100 EN) | ≤ 1 ms + release | ≈ µs + ≤ 3 ms ✔ |
| Guard trip → guard FET (1 k / 100 k gate) | < 1 ms + release | ✔ (but see docs/87: the guard can't see Δ ≤ Δmax) |
| **CH-B alone (CH-A is the faulty channel)** | ≤ 1 ms + release | **≈ 6–17 ms + ≤ 3 ms** |
| **Total, CH-B-only case** | ≈ 13 ms | **≈ 14–25 ms** (worst case beyond the 20 ms target) |

The CH-B-only case is the important one: when CH-A is the faulty channel and keeps its high side on, CH-B's monitor is the software path that ends a stuck Δmax (docs/87). It's still far inside a 100 ms FTTI, but the budget table is wrong, and the slow, linear turn-off also means the coil current fades rather than switching off.

## 4. Options (for the user's review)

| # | Option | Effect | Cost |
|---|---|---|---|
| E1 | **Shrink the gate RC:** 10 nF gate cap with the 100 k bleed (τ = 1 ms), keeping the 100 nF pump cap. Gate ripple at 100 kHz PWM ≈ 28 µA · 10 µs / 10 nF ≈ 28 mV: fine | t_off ≈ 0.6–1.7 ms; matches the ≤ 1 ms budget closely | Two part values; check that the gate holds up at the chosen PWM frequency and duty |
| E2 | **Active discharge:** a small NMOS from GATE_B to ground driven by a second CH-B GPIO ("off" pin) | Firmware-commanded off in µs; a stuck "off" pin falls back to the bleed | One FET, one pin |
| E3 | **Measure it:** at key-on (W1), stop the PWM and time how long the LSN1_B/LSN2_B coil readbacks take to rise; store the time; fail the self-test if it's above a limit | Each board's real number goes into the safety case | Firmware only (the readbacks already exist) |
| E4 | **Correct docs/04 §4 and docs/46** to show the three paths separately, with the CH-B-only path at its real value | Honest budget | Text |

Suggested: **E1 + E3 + E4** (and E2 if a pin is free).

## Sources

- Diodes, BSS138 data sheet: [diodes.com](https://diodes.com/datasheet/download/BSS138%28Z%29.pdf), [dtsheet copy](https://dtsheet.com/doc/2500501/diodes-bss138-7-f-n-channel-enhancement-mode-mosfet-datas...), [Farnell copy](https://www.farnell.com/datasheets/2814349.pdf), [chipdip copy](https://static.chipdip.ru/lib/152/DOC015152831.pdf); [BSS138Q-7-F (Farnell)](https://uk.farnell.com/diodes-inc/bss138q-7-f/mosfet-aec-q101-n-ch-50v-0-2a/dp/3127245), [Future Electronics](https://futureelectronics.com/p/1042006)
- Omron G6K: [data sheet (CERN copy)](https://sy-dep-epc-lpc.web.cern.ch/components/datasheets/epc-lpc%20(converters)/G6K%20-%20SMD%20Relay%20-%20OMRON.pdf), [100y copy](https://www.100y.com.tw/pdf_file/G6K.pdf), [G6K-2F-Y (dtsheet)](https://dtsheet.com/model/1742785), [Conrad copy](https://asset.conrad.com/media10/add/160267/c1/-/en/000503884DS01/tehnicni-podatki-503884-omron-g6k-2f-y-5dc-smd-rele-5-vdc-1-a-2-menjalo-1-kos.pdf)
- Dynamic enable: [USPTO 6462606](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6462606), [6373333](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6373333), [10480811](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10480811), [EP 3029836](https://data.epo.org/gpi/EP3029836A1); Renesas, [backup safety power switch](https://www.renesas.cn/zh/document/apn/cm-350-using-slg59h1120v-backup-safety-power-switch-consumer-applications?r=1595536)
- Repo: `hardware/gen/design.py` rev 1.1 (dynamic enable B, coil low sides, G6K-2F-Y, LSN readbacks); docs/04 §4, 24, 46, 87
