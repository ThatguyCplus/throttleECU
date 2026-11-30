# 105: Do the two MCUs have room for everything now planned?

Datasheet check plus a pin count from `design.py`, 2026-11-20 (research loop; queue empty). Since docs/46 budgeted **CPU time**, the research docs have added work to both channels: oversampling (docs/81), an override detector with a kickback discriminator (docs/70, 92), a calibration block (docs/76), E2E plus an attention bit (docs/44, 79), an event recorder (docs/104), and possibly a bootloader with A/B images (docs/76). This doc checks **memory and peripherals**. **Doesn't change Δmax or the FTTI.** The trade-offs in §3 are for the user's review.

## 1. The parts

| | CH-A: TMS320F280049C | CH-B: TMS570LS0432 |
|---|---|---|
| Core | C28x 100 MHz + **CLA** | Cortex-R4F lockstep |
| Flash | **256 KB in two independent banks** (ECC) | **384 KB** (ECC) |
| RAM | **100 KB** (ECC or parity) | **32 KB** (ECC) |
| ADC | 3 × 12-bit SAR | 1 × 12-bit MibADC, **16 inputs** |
| CAN / UART | 2 / 3 | 2 DCAN / **1 SCI** (the LIN module in SCI mode) |
| Timers | ePWM, eCAP, CLA | N2HET (19 I/O) |

Sources: TI product pages and data sheets (SPNS186C for the TMS570; the F280049C product page and data sheet).

## 2. What the schematic already uses (rev 1.1)

- **CH-B ADC: 13 of 16 inputs used** (RAW3M, RAW6M, D3M, D6M, SM, REF3M, LSN1, LSN2, GNODEM, VBATM, V5M, VCC2M, TSGM), reference = VDDA_B: **3 spare**.
- **CH-B's only SCI is the link to CH-A** (LINK_A2B / LINK_B2A). Firmware updates on CH-B therefore go through **JTAG**, which fits docs/76's "not over the planner bus" rule but rules out an SCI bootloader on CH-B without freeing that SCI.
- CH-A: plenty of ADC inputs and UARTs; the DAC drives DCMD.

## 3. Memory: where it gets tight

| Item | CH-A (100 KB RAM) | CH-B (32 KB RAM) |
|---|---|---|
| Safety loop, checks, E2E, override, calibration block | Small (a few KB) | Small (a few KB) |
| TI self-test library (docs/34) | C2000 STL functions are hundreds of words each (C2000Ware integration notes) | SafeTI Hercules library: footprint not published in the sources found; budget it from the release package |
| Oversampling buffers (docs/81, 64 samples × ~8 channels) | ~1 KB | ~1 KB |
| CAN and link buffers | ~1–2 KB | ~1–2 KB |
| **Event recorder (docs/104)** | **15–20 KB** after the docs/104 cut | **≤ 4–6 KB**: CH-B can hold only a short, low-rate view |
| Stack, heap, fault memory mirror | a few KB | a few KB |

**CH-B is the constraint.** Its event recorder must be small (e.g. 0.5 s before / 0.25 s after, its own 6–8 channels at 500 Hz), and anything else that grows on CH-B needs a RAM figure first.

**Flash:** CH-A's 256 KB is **two 128 KB banks**. The F28004x Flash API must run from RAM or the other bank (docs/76 U3). A full **A/B image scheme halves the space to 128 KB per image**, and the bootloader also takes space. If the application plus STL plus calibration fits in about 100 KB, A/B works; otherwise use a single image with a fixed bootloader (docs/76 §2.1 item 4 allows that). CH-B's 384 KB has room.

## 4. Proposals (for the user's review)

1. Keep a **resource table** (RAM, flash, ADC pins, timers per channel) next to docs/46's CPU budget, updated at each firmware milestone; build the map-file check into the docs/80 toolchain.
2. **Size CH-B's event recorder to ≤ 6 KB** (docs/104).
3. Decide **A/B images vs single image on CH-A** once the first full build's map file shows the real flash size.
4. Before adding anything to CH-B's ADC, note the **3 spare inputs**; anything more goes to CH-A or CH-C hardware.
5. Get the **SafeTI Hercules library footprint** from TI's package or the safety manual request (docs/50 U6).

## Sources

- TI: [TMS320F280049C product page](https://www.ti.com/product/TMS320F280049C), [F280049C data sheet copy (E2E)](https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/171/tms320f280049c.pdf); [TMS570LS0432 product page](https://www.ti.com/product/TMS570LS0432), data sheet SPNS186C: [description](https://www.ti.com/document-viewer/lit/html/SPNS186C/description-spns1606103), [memory map](https://www.ti.com/document-viewer/TMS570LS0432/datasheet/memory-map-table-spns1609609), [flash configuration](https://www.ti.com/document-viewer/TMS570LS0432/datasheet/flash-memory-configuration-spns1604646), [CPU self-test](https://www.ti.com/document-viewer/lit/html/SPNS186C/cpu-self-test-spns1603031), [Keil copy](https://WWW.KEIL.COM/dd/docs/datashts/ti/tms570ls0432_ds.pdf)
- Self-test libraries: [C2000Ware diagnostic library integration notes (F280015x)](https://dev.ti.com/tirex/content/C2000Ware_5_00_00_00/libraries/diagnostic/f280015x/docs/html/profiling.html), [F280013x](https://dev.ti.com/tirex/content/C2000Ware_5_01_00_00/libraries/diagnostic/f280013x/docs/html/profiling.html); [SafeTI Hercules diagnostic library datasheet (E2E)](https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/908/SafeTI_5F00_Diagnostic_5F00_Library_5F00_Datasheet.pdf), [SPNU552](https://ti.com/lit/pdf/spnu552), [SPNU592A](https://ti.com/lit/ug/spnu592a/spnu592a.pdf)
- Repo: `hardware/gen/design.py` rev 1.1 (CH-A and CH-B pin maps); docs/34, 44, 46, 50, 70, 76, 79, 80, 81, 92, 104
