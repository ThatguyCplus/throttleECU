# 91: A time-limited pulse fixture for the EPS short-fault tests

Research plus a fixture concept, 2026-11-20 (research loop; queue empty). docs/82 (rail collapse), 83 (lost ground) and 84 (fast cut-off) all hinge on one unknown: **how the Insight EPS reacts to a few-millisecond in-phase dip or rise on both torque lines**. The DAC rig can't produce that **by design** (its resistors keep the lines inside 2.20–2.80 V, the eps-bench safety rule). This doc sketches a separate fixture whose **pulse length and amplitude are bounded in hardware**. **It's a test outside the rig's safety bound, so building or using it is the user's decision; its results feed the FTTI argument.** No design value changed. Includes one **BOM correction** (§4).

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| F1 | TI TIDT293 (load-step test reference design) | A bench pulser whose **pulse-width range is set by jumpers and a potentiometer** (about 11 µs to 13 ms): the maximum on-time is a property of the hardware, not of the controlling software. The switching FET's SOA must cover width and repetition |
| F2 | Tektronix SourceMeter application notes | Bench instruments themselves **cap pulse width** by range (e.g. 1 ms at 50 A / 10 V, 0.3 ms at 40 V): the same idea, a hard limit inside the source |
| F3 | TI TPUL1G313-Q1 data sheet (SLVSLA2, 2026) and product page | AEC-Q100 retriggerable one-shot, **RC-programmable from 10 ms to 880 s** (t ≈ K · 1024 · R · C), 1 % typ / 10 % max; for **pulses under 10 ms TI points to the TPUL1G123-Q1**. Data-sheet status (advance information vs production) to confirm |
| F4 | docs/58 J1–J3 (fault-insertion units) | Fault insertion between tester and ECU, one switch per line, with defined fault buses |

## 2. Fixture concept (for the user's decision)

**Goal:** apply a known in-phase step on **both** EPS torque inputs (B10, B8) for **1, 2, 3, 5 and 7 ms**, at a few amplitudes, and record the EPS's motor current (clamp, docs/49), rack motion (SAS), lamp (WLP) and any code.

| Block | Purpose | Hardware bound |
|---|---|---|
| Amplitude | A resistor divider from the 5 V bench rail sets the test level (e.g. 1.9 V and 3.1 V, i.e. ±0.6 V about centre, then ±0.8, ±1.2 V) through a **series resistor** into each line | The divider can't produce anything outside its two fixed levels; the series R limits current into the EPS input |
| Switch | One PhotoMOS per line (docs/84), LEDs in series so both lines switch together (in phase) | Opens if its drive stops |
| **Width limiter** | The Feather only **requests** a pulse; a hardware one-shot (TPUL1G123-Q1 or 74LVC1G123-Q100, fixed RC per range, jumper-selected) sets the width, and a **second one-shot** with a fixed **10 ms ceiling** ANDed into the LED drive cuts any pulse that runs long | No firmware fault can apply the level for more than 10 ms |
| **Repeat lockout** | A third timer (≥ 2 s) blocks a new pulse until the EPS has settled | Limits energy and stops a stuck trigger from making a pulse train |
| Kill switch, rack | The existing bench kill switch (docs/60) cuts the fixture's 5 V; rack free or against a stop as in docs/14 phase 4b | Same as the bench rules |

**Order of tests:** shortest and smallest first (1 ms, ±0.6 V), going up only while there is no lamp and no motor response beyond prediction (the docs/14 "stop on surprise" rule). Latching codes are possible, so it belongs **after** phase 5's DTC work and only with the erase procedure ready (docs/67, docs/41).

**What it answers:** the EPS's effective filter on a short in-phase step (docs/82 §2, the 1 Hz vs 10 Hz question), whether it flags out-of-range before it assists, and so whether the ~7 ms relay exposure (docs/82, 83) matters or the PhotoMOS (docs/84) is needed.

## 3. Risk notes

- The point of the eps-bench-rig safety rule (2.20–2.80 V) is that the assist cliff is 0.6–0.7 V from centre. This fixture deliberately steps **past** it, briefly; the hardware width limit and lockout are what make it acceptable, and only the user can approve that.
- Keep the fixture physically separate from the DAC rig so the rig's resistor bound stays intact for everyday tests.

## 4. BOM correction (no design value changed)

docs/08 and the `design.py` note suggest **TPUL1G313-Q1** as the automotive replacement for the SN74LVC1G123 in the speed stage (2.2 ms pulses). Its range **starts at 10 ms** (F3), so it can't make 2.2 ms. The fitting TI part is **TPUL1G123-Q1** (for pulses under 10 ms), or Nexperia **74LVC1G123DP-Q100H** as already listed. Fix the note when the stage's future is decided (docs/90).

## Sources

- TI: [TIDT293 load-step reference (pulse range)](https://www.ti.com/document-viewer/lit/html/TIDT293/GUID-ED5F6451-AFD7-4783-A49C-C0D36304AA0A), [TIDT293 SOA note](https://ti.com/document-viewer/lit/html/TIDT293/GUID-A417D14C-B9F4-449A-8358-69A185977CBA), [SLLA631 gate-driver minimum pulse](https://ti.com/lit/pdf/slla631); [TPUL1G313-Q1 product page](https://www.ti.com/product/TPUL1G313-Q1), [TPUL1G313-Q1 data sheet (SLVSLA2)](https://www.ti.com/document-viewer/TPUL1G313-Q1/datasheet), [TPUL1G113-Q1](https://www.ti.com/lit/gpn/TPUL1G113-Q1)
- Tektronix, [power MOSFET I-V characterisation (pulse limits)](https://www.tektronix.com/en/documents/application-note/power-mosfet-device-i-v-characterization-using-kickstart-software), [double-pulse testing](https://www.tek.com.cn/documents/application-note/double-pulse-test-tektronix-afg31000-arbitrary-function-generator-new)
- Repo: docs/08, 14 (phases 4–5, stop rules), 41, 49, 58, 60, 67, 82, 83, 84, 90; `hardware/gen/design.py` (speed-stage one-shot note)
