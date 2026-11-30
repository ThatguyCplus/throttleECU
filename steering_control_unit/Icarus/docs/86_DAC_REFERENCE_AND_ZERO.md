# 86: CH-A's DAC reference and the zero of Δ (follow-up to docs/85 C4)

Research plus a schematic trace, 2026-11-20 (research loop; queue empty). docs/85 row C4 assumed the DAC and VMID_A are both ratiometric to +3V3_A, so a reference error cancels in DCMD − VMID. **The schematic doesn't show that.** This doc checks it. **The result is a small in-phase Δ offset at "zero" command; it belongs in the docs/43 accuracy budget and the Δmax argument: user's review.** No design value changed.

## 1. What the schematic shows (`design.py` rev 1.1)

- **VMID_A** = +3V3_A / 2 through a 10 k / 10 k divider and a follower. It tracks the **TPS7B81/82 LDO's** output.
- **DCMD** = the F280049C's buffered DAC (DACA_OUT) through the 10 k / 1 µF slew filter and a follower.
- The MCU's **VREFHI_A and VREFHI_BC pins carry only 2.2 µF** to ground, with no external reference. That's the layout for the **internal reference mode**, where the device drives VREFHI itself.
- The **B3/VDAC pin** goes to a spare header, not to +3V3_A.

So the DAC's reference is either VREFHI (internal) or nothing defined, **not** +3V3_A. **DCMD and VMID come from different references.**

## 2. What the sources say

| # | Source | Finding |
|---|---|---|
| R1 | TI C2000 technical reference manuals (F280039 SPRUIW9C; F2807x SPRUHM9H; F28P55x SPRUJ53), DAC chapter | The buffered DAC's reference **DACREF is selectable: VDAC pin or VREFHI**. With VREFHI in internal mode, the reference is built from the internal **1.65 V / 2.5 V** sources; the ×2 gain is available only with VREFHI as DACREF in internal mode. The output never exceeds VDDA and is **non-linear near the rails** |
| R2 | TI SPRACZ9A, SPRUII7B (analog reference notes) | In internal reference mode, **nothing else may drive VREFHI**: the device drives the pin |
| R3 | TI F28004x data sheet (SPRS945) and errata (SPRZ439) | The F28004x has **ganged VREFHI pins** on the smaller packages, configured through ANAREFPP; an errata advisory exists on shared reference pins for related devices. Reference accuracy figures are in the data sheet's ADC/DAC electrical tables (not quoted in the search snippets) |

## 3. What it means

- At "zero" command, firmware writes the code it thinks equals 1.65 V. The actual DCMD differs from the actual VMID by the **internal-reference error plus the LDO's error / 2**. As an illustration only: a ±1 % internal reference and a ±1.5 % LDO give a mismatch of up to ~±40 mV. Times k = 0.110, that's **≈ ±4–5 mV of Δ on both lines, in phase**, with no command. It drifts with temperature as the two references drift separately.
- That's small against Δmax (0.18 V) and inside the dead band, but it's **half the 8.5 mV worst-case budget of docs/43**, and it's a **steady bias in one direction**: the zero of the overlay isn't zero.
- The **bound** (R2 in docs/14: a railed command-stage buffer can push at most k × 1.65 V = 0.18 V) is unaffected: it comes from the +3V3_A rail of the buffers, not from the references.
- SM-08's readback (EPS − RAW = commanded Δ ± ε) computes "commanded Δ" from the **firmware's** idea of zero. A mismatch of a few mV eats into ε.

## 4. Options (for the user's review)

| # | Option | Effect | Cost |
|---|---|---|---|
| Z1 | **Hardware ratiometric:** select DACREF = **VDAC** and tie VDAC to +3V3_A (through a small RC), so DCMD and VMID share the same reference | Reference errors cancel in DCMD − VMID, as C4 assumed | A schematic change; the ADC then still uses the internal reference, so ADC readings of VMID need their own scaling |
| Z2 | **Software ratiometric:** at key-on (W1, Δ path at zero, relays open), read VMID_A and DELTAM_A with the ADC, and trim the DAC zero code until DCMD = VMID; repeat periodically while disengaged | Removes the static mismatch to within ADC/DAC resolution; tracks drift | Firmware only; relies on the ADC, which shares VREFHI with the DAC (good: common reference) |
| Z3 | Keep as is, but **budget** the mismatch in docs/43 and widen ε | Honest, no change | Uses budget that the override and SDIF checks also want |

Suggested: **Z2 now** (it's needed anyway for a clean zero), and **Z1 at the next schematic revision**. Correct docs/85 row C4 to "not ratiometric in rev 1.1; see docs/86".

## Sources

- TI: [SPRUIW9C (F280039 TRM, DAC reference)](https://ti.com/document-viewer/lit/html/SPRUIW9C/GUID-B2D046D9-FC5B-43C1-A173-6D105E0D06F1), [SPRUHM9H (F2807x TRM)](https://ti.com/document-viewer/ja-jp/lit/html/SPRUHM9H/GUID-B2D046D9-FC5B-43C1-A173-6D105E0D06F1), [SPRUJ53 (F28P55x TRM)](https://www.ti.com.cn/document-viewer/cn/lit/html/SPRUJ53/GUID-20220308-CI0T-4AE8-89E6-926610D4E672), [SPRACZ9A](https://www.ti.com/document-viewer/lit/html/SPRACZ9A/GUID-F4D1540B-D032-4573-AABB-DD8460A61B45), [SPRUII7B analog voltage reference](https://www.ti.com/document-viewer/lit/html/SPRUII7B/analog-voltage-reference-header-t5217427-11), [SPRS945G (F28004x data sheet)](https://www.ti.com/document-viewer/lit/html/SPRS945G/GUID-4C0E8485-D224-4A8C-895A-B2D3F77A8866), [SPRZ439H (F28004x errata)](https://www.ti.com/document-viewer/lit/html/SPRZ439H/GUID-28D5F605-D22F-4A43-BD16-979B24A417DF), [SPRABY5 (C2000 ADC/DAC guide)](https://www.ti.com/document-viewer/lit/html/SPRABY5/GUID-20AD2665-E0C8-42F8-AFBD-3E6CF73A5197)
- Repo: `hardware/gen/design.py` rev 1.1 (VMIDD_A divider, DACA_OUT, VREFHI caps, VDAC on the spare header); docs/14 (R2), 43, 85
