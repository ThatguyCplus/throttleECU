# 88: The guard's trip latch: preset/clear conflict, power-on and brownout

Schematic review plus research, 2026-11-20 (research loop; queue empty). The CH-C guard's comparators pull **TRIP_N** low; a **SN74LVC1G74-Q1** D flip-flop latches it, and its **Q̄ (GUARD_OKQ)** drives the guard FET in series with both relay coils (SM-15). This doc checks the latch logic. **One finding (§3.3) lets a stuck clear request disable the guard entirely. The guard is credited against common firmware defects, so this affects the safety argument for SG1: user's review.** *Analysis on the schematic, not a measurement.* No design value changed.

## 1. The circuit (`design.py` rev 1.1, guard sheet)

- **PRE̅ (pin 7) = TRIP_N**: wired-OR of the LM2901 open-collector outputs, 10 k to +5V0_B, 1 nF.
- **CLR̅ (pin 6) = GCLR_N**: 100 k to +5V0_B with 1 µF to ground (**power-on clear, τ ≈ 100 ms**), and an NMOS to ground driven by **GRST_2OO2 = CH-A reset AND CH-B reset** (SN74LVC1G08 on +3V3_B). The firmware rule: clear at INIT only.
- D and CLK tied to GND; Q = GTRIP (LED, and dividers to both MCUs); **Q̄ = GUARD_OKQ → 1 k → guard FET gate** (100 k pull-down).

## 2. What the sources say

| # | Source | Finding |
|---|---|---|
| T1 | TI SN74LVC1G74 data sheet (SCES794G), function table; SN74LVC74A data sheet | PRE̅ low → Q = H, Q̄ = L. CLR̅ low → Q = L, Q̄ = H. **PRE̅ and CLR̅ both low → Q = H and Q̄ = H**, a "nonstable" state that doesn't persist once either input returns high. The final state depends on which input releases last |
| T2 | USPTO 6008678 (flip-flop with preset and clear) | Commercial parts commonly give **clear priority over preset**; a design must state which input wins when both are asserted |
| T3 | Microchip sequential-logic notes; USPTO 7701265 (power-on latch reset) | A flip-flop's power-up state is **indeterminate** without a defined reset; latch outputs should be forced **inactive** at power-on |
| T4 | Auburn ELEC 4200 flip-flop review; applied-EE notebook | Asynchronous set/reset inputs respond to **glitches**; release timing near other events leaves states inconsistent |

## 3. What happens in this latch

### 3.1 Power-on

For the first ~100 ms CLR̅ is low. If TRIP_N is also low (comparators settling, or a real fault present at key-on), the part sits in the **both-high** state (T1): **Q̄ = H = "guard OK"**, so the guard FET is **on** although a trip is asserted. When CLR̅ releases, PRE̅ wins and the latch trips correctly. During that window the coils still need the CH-A high side and CH-B's charge-pumped low side, which need running firmware, so nothing engages. **Acceptable, but the guard's veto is absent for the first ~100 ms**, and the safety case should say so.

### 3.2 Brownout of +5V0_B

The latch loses its state if +5V0_B dips, and the power-on RC **clears** it on recovery. A trip caused by a transient is then **forgotten in hardware**; a persisting fault re-trips at once. The MCUs read GTRIP (CH-A through its own divider on its own rail), so the trip is still logged in fault memory (docs/12). Q̄ goes low as the supply dies, so the FET turns off during the dip: safe. **The "latches until key-off" claim holds only while +5V0_B stays up**; correct the wording.

### 3.3 Stuck clear request (the main finding)

If **both** reset GPIOs stay high (a common firmware defect, or both pins stuck), GRST_2OO2 holds **CLR̅ low permanently**. Then:

- with no trip: Q̄ = H (guard OK), as expected;
- **with a trip: PRE̅ and CLR̅ both low → Q̄ = H** (T1). **The guard FET stays on while the guard is tripping.** The guard is disabled for as long as the clear is held.

The 2oo2 AND protects against **one** channel clearing on its own, but not against the **same defect in both firmwares**, which is precisely what docs/04 §6 says the guard covers. Today only the "INIT only" firmware rule prevents it.

## 4. Options (for the user's review)

| # | Fix | Effect |
|---|---|---|
| L1 | **Make the clear edge-triggered:** couple GRST_2OO2 to the clear NMOS through a small series capacitor and gate resistor (e.g. 10 nF / 100 k, a ~1 ms pulse), so a **held** request produces only one short pulse | A stuck-high request can't hold CLR̅ low; the guard re-trips within ~1 ms. Hardware only, a few parts |
| L2 | **Let a clear happen only when no trip is present:** AND the clear request with TRIP_N (clear allowed only if TRIP_N is high) | An active trip always wins over a clear, which removes the both-low state entirely except at power-on |
| L3 | **Power-on:** gate Q̄ with the power-on RC too (Q̄ AND "POR done"), so the guard FET stays **off** for the first ~100 ms instead of on | Removes the §3.1 window; costs one gate |
| L4 | **Self-test** (SM-17 extension): at key-on, assert GUARD_TEST and the clear request together and check that GTRIP still reads tripped, i.e. that the trip wins | Detects a latch that lets a clear override a trip (latent-fault coverage) |

Suggested: **L2 (or L1) and L4** in the next schematic revision; **L3** if cheap. Correct the "latches until key-off" text in the guard sheet and docs/04 SM-15 to "latches until key-off or a +5V0_B dropout; trips are also logged by both MCUs".

## Sources

- TI: [SN74LVC1G74 data sheet (SCES794)](https://www.ti.com/lit/pdf/SCES794), [function table (SCES794G)](https://www.ti.com/document-viewer/SN74LVC1G74/datasheet/GUID-5B142612-63EF-4603-BE77-864DBAB5E302), [product page](https://www.ti.com/product/SN74LVC1G74); [SN74LVC74A data sheet (manualmachine)](https://manualmachine.com/texasinstruments/sn74lvc74ad/4335482-datasheet); [dtsheet copy](https://dtsheet.com/model/3395378)
- Patents: [USPTO 6008678](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6008678), [USPTO 7701265](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7701265)
- Microchip, [sequential logic](https://onlinedocs.microchip.com/oxy/GUID-AFCB5DCC-964F-4BE7-AA46-C756FA87ED7B-en-US-21/GUID-385D2758-AD2F-4D6B-AA94-F811A52ADE0D.html); Auburn, [flip-flop review](https://eng.auburn.edu/~nelson/courses/elec4200/ClassMaterial/Review_FlipFlops.pdf); [applied-EE notebook, latches and flip-flops](https://applied-ee.github.io/ee-notebook/docs/digital/sequential-logic/latches-and-flip-flops)
- Repo: `hardware/gen/design.py` rev 1.1 (trip latch, GCLR_N RC, GRST_2OO2 AND gate, GUARD_OKQ → guard FET); docs/04 (SM-15, SM-17, §6), 12, 87
