# 82: Losing the overlay op-amp rail (+5V0_A) while engaged

Circuit analysis plus research, 2026-11-20 (research loop; queue empty). The FMEDA (`safety/element_model.py`, E02) rates "supply chain A output lost or low" as **safe: enable drops, pass-through**. That holds for a slow sag. This doc looks at a **fast collapse while engaged**, where the shared rail is a single point that could move **both** lines the same way before the relays release. **This bears on R1 / SG1, the relay reaction time and the FTTI argument: user's review before the rev 1.1 schematic is frozen.** *Analysis on the schematic, not a measurement.* No design value changed.

## 1. Facts

| # | Source | Finding |
|---|---|---|
| P1 | `design.py` rev 1.1, docs/04 §2 | **+5V0_A** (LMR38020-Q1 buck, then the LM66100 ORing with the LiPo backup) feeds the TLV9064-Q1 quads of **both** torque lines (tap buffer, summer, EPS-side buffer per line). Local bulk 22 µF. Summer outputs reach the EPS through 100 Ω and the closed NO contacts of K1 and K2 |
| P2 | TPS3702-Q1 data sheet (SBVS261/SBVS251) | SENSE high-to-low propagation delay **≈ 19 µs typ** (2.5 % overdrive); no fixed deglitch, faster with larger overdrive; optional 1–10 nF SENSE cap slows it |
| P3 | docs/24 G1/G2, SM-12 | Relay release **≤ 4 ms** with the diode + Zener clamp, plus up to 3 ms bounce on the NC side closing: **≤ ~7 ms** before the sensor is back on the EPS |
| P4 | TI SBOA367 (op-amp shutdown behaviour); E2E thread on unpowered TLV9064 inputs | When an op-amp loses its supply the output **decays to ground through its internal paths and feedback network**, a fast RC; with no supply, the input impedance **drops sharply** (the ESD structures conduct). TI doesn't publish the TLV9064's unpowered output schematic |
| P5 | docs/14, docs/24 G3 | EPS assist cliff at 0.6–0.7 V from centre; EPS torque filtering is digital, roughly 1–10 Hz in the patents; out-of-range below ~1.2 V (docs/14 R6) |

## 2. Two cases

**Slow sag** (buck drifting low, overload): the RRIO summer keeps working until the rail falls to about the highest line voltage (RAW up to 3.8 V + Δ). The TPS3702 UV window trips near 4.75 V, long before that. **Safe, as the FMEDA says.**

**Fast collapse while engaged** (a short on +5V0_A after the ORing diode, a cracked bulk cap shorting, a ground-plane or supply-pin open on the quads):

1. The summers' outputs fall toward 0 V within microseconds (P4). **Both lines, same direction**: the EPS sees a large in-phase step from ~2.5 V toward ~0 V.
2. The UV detection is fast (≈ 20 µs, P2), but the relays still take up to ~7 ms to give the sensor back (P3).
3. What the EPS does with a ~7 ms, ~2 V in-phase step depends on its filter and range check, both unknown. A rough feel: through a 10 Hz first-order filter (τ ≈ 16 ms), a 7 ms step of 1.9 V reaches about **0.67 V**: **at the assist cliff**. Through a 1 Hz filter, only about 0.08 V. If the EPS checks the raw range first (below 1.2 V → fault), it may cut assist instead. **One direction is not knowable without a test.**

So the shared rail is a candidate **R1 violation** (one fault, both lines, same way, possibly more than Δmax for a few milliseconds), which the FMEDA currently books as safe.

## 3. Options (for the user's review)

| # | Option | Effect | Cost |
|---|---|---|---|
| R1a | **Split the FMEDA mode:** "slow sag → safe" vs "fast collapse while engaged → direct, both lines", with SM-16 + relay release as the mechanism and the ~7 ms exposure in the FTTI | Honest bookkeeping; may move the SPFM | Analysis only |
| R1b | **Hold the outputs up during the release:** enough local bulk on each quad's supply, behind its own small series diode or resistor, so a collapse upstream leaves the quads powered for > 10 ms (ΔV = I·t / C: at ~3 mA per quad, 47 µF droops about 0.6 V in 10 ms; 22 µF would droop about 1.4 V) | Turns a fast collapse into a slow one, which the UV window catches first | A few parts; doesn't help a short on the quad's own pin |
| R1c | **Separate rails per line** (one LDO per line quad from +5V0_A) | A short on one quad's rail moves only that line: SDIF and the EPS's VT3/VT6 plausibility see it, and R1 holds | Two LDOs; a buck short is still common to both, so combine with R1b |
| R1d | **Measure the EPS's response** to a short in-phase dip | Tells whether the 7 ms exposure matters at all | **Not possible with the bench DAC rig by design**: its resistor bound keeps the lines inside 2.20–2.80 V. It would need a separate, deliberately approved test setup on the free rack, with a kill switch. User's decision |

Suggested: **R1a now; R1b + R1c in the next schematic revision**; R1d only if the user wants the data and approves a setup outside the rig's safety bound.

## Sources

- TI, [TPS3702 data sheet (timing)](https://ti.com/document-viewer/TPS3702/datasheet/GUID-C4FBF7EC-6D9E-4193-A2B4-1D57E7621D5B), [TPS3702 data sheet](https://www.ti.com/document-viewer/TPS3702/datasheet), [TPS3702-Q1](https://ti.com/document-viewer/ja-jp/TPS3702-Q1/datasheet/GUID-F2563257-6BEA-4529-ACDC-4C3075979141)
- TI, [SBOA367 op-amp shutdown behaviour](https://www.ti.com/document-viewer/lit/html/SBOA367B/GUID-AF70B7D9-6187-43AB-B843-5A7A7952B54D); [TLV9064-Q1 data sheet](https://ti.com/document-viewer/TLV9064-Q1/datasheet/GUID-BCD35C75-BAD9-4BF8-A002-69DA0138A016); [TLV906x data sheet](https://ti.com/document-viewer/TLV9061/datasheet/GUID-33CE705E-1E16-469A-B8E0-25FAB4D9D748); E2E, [TLV9064 input impedance without supply](https://e2e.ti.com/support/amplifiers-group/amplifiers/f/amplifiers-forum/1322351/tlv9064-input-impedance-without-supply)
- Repo: `hardware/gen/design.py` rev 1.1 (supply chain A, overlay quads, 22 µF on +5V0_A); `safety/element_model.py` E02; docs/04, 06, 14, 24, 46
