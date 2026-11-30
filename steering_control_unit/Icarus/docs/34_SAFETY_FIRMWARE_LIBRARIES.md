# 34: TI safety firmware libraries for the two Icarus MCUs

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on **condition C1** (docs/11): rev 2.0 drops CH-C only if CH-A's own diagnostics (SM-26A) reach ≥ 90 % coverage. **Doesn't change Δmax or the FTTI**; it decides whether the CH-C guard comes back, so the user should review §3.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| L1 | TI SPRUID8D, *F28004x functional safety manual* (covers F280049C-Q1) | Sections exist for the **C2000 Safety Diagnostics Libraries** (§4.3, with a "software delivery form for STLs", §4.3.4), and a **software test of the ERRORSTS function** (§6.1.26). §4.2.5: "ERRORSTS pin will also be asserted along with NMI"; a fault can be handled in the MCU or at system level from ERRORSTS. The body text of §4.3 wasn't readable online |
| L2 | TI C2000 safety pages and FAQ (SWAB013/014) | The **C2000 Safety package with TÜV reports is available under NDA** from TI; FMEDA training is public, the device FMEDA numbers aren't |
| L3 | TI *Hercules SafeTI Diagnostic Library* (SAFETI_DIAG_LIB v2.4.0; release notes SPNA215A) | Functions to run and handle the Hercules safety mechanisms (PBIST, STC/LBIST, ECC, CCM lockstep, ESM). **Supports the TMS570LS04x/03x**, with per-device builds. Its software safety manual is **SPNU592** (FMEA of the library). HALCoGen generates the device setup; TI engineers on E2E advise copying the PBIST/STC routines from the library rather than relying on HALCoGen |
| L4 | TI HALCoGen tool page | Free code generator for TMS570 peripherals and startup, the expected base for CH-B firmware |
| L5 | (gap) | The TMS570LS04x **device** safety manual and FMEDA weren't found online; TI lists them under the product's functional-safety documents |

## 2. What this means for Icarus

- **The evidence C1 needs exists but is behind an NDA**: TI's C2000 safety package (FMEDA, TÜV report, STL coverage) for CH-A, and the TMS570LS04x safety manual and FMEDA for CH-B. Both are requested through TI (myTI account, sometimes a TI field contact). That's the action docs/11 C1 already names.
- **CH-B is the easier side:** the SafeTI library is public, supports the exact part, and has its own software safety manual (SPNU592). The lockstep CPU (SM-25) does most of the work in hardware.
- **CH-A needs the C2000 STL/SDL:** without it, firmware must write its own CPU, RAM, flash and clock tests, and the ≥ 90 % coverage claim behind SM-26A would rest on Icarus's own analysis, which is much weaker evidence. The ERRORSTS self-test (§6.1.26) is exactly docs/12 T03/T11.
- **Decision rule, already in docs/11 C1:** if TI's package can't be obtained or doesn't support ≥ 90 % for SM-26A, CH-C (the analog guard) comes back. The rev 1.1 board still has CH-C, so nothing is lost yet.

## 3. For the user

- Request from TI: (a) the **C2000 Safety package** for F28004x-Q1 (FMEDA, safety manual appendices, STL), (b) the **TMS570LS04x functional safety manual and FMEDA**. Both need a TI account; the NDA terms are the user's call.
- Until they arrive, keep CH-C in any board that might be built.

## Sources

- TI SPRUID8D: [§4.2.5 management of faults](https://www.ti.com/document-viewer/lit/html/SPRUID8D/GUID-B7934014-41D8-4E15-9CF8-2FF0686DC53F), [document front](https://www.ti.com/document-viewer/lit/html/SPRUID8D/GUID-4231384E-51C8-477C-9914-D56E5393872F.html)
- TI C2000 functional safety FAQ: [SWAB014](https://ti.com/lit/SWAB014)
- TI, [Hercules SafeTI Diagnostic Library](https://www.ti.com/tool/safeti_diag_lib), [library documentation](https://software-dl.ti.com/hercules/hercules_docs/latest/hercules/SafeTIDiagLib/SafeTIDiagLib.html), [release notes SPNA215](https://ti.com/lit/pdf/spna215), SPNU592 software safety manual ([mirror](https://cdn.hackaday.io/files/8461361995424/SPNU592.pdf), verify on ti.com)
- TI, [HALCoGen](https://www.ti.com/tool/HALCOGEN); TI E2E, [PBIST and STC on TMS570](https://e2e.ti.com/support/microcontrollers/arm-based-microcontrollers-group/arm-based-microcontrollers/f/arm-based-microcontrollers-forum/1458229/tms570lc4357-pbist-and-stc)
