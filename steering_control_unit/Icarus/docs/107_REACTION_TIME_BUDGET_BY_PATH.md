# 107: Fault-reaction time, path by path (FDTI + FRTI against the FTTI)

Synthesis plus a short method search, 2026-11-20 (research loop; queue empty). docs/04 §4 gives one budget: "≤ 20 ms total" against an FTTI of ≥ 100 ms. Since then several docs have changed pieces of it: ADC averaging (docs/81), relay timing (docs/94), the CH-B gate (docs/89), the link timeout (docs/106), the guard qualification (docs/103), the PhotoMOS option (docs/84). This doc splits the budget **by detection path**, in ISO 26262:2018 terms. **All of it is FTTI material: user's review.** No design value changed. Several entries are estimates from the schematic, flagged as such.

## 1. Method

ISO 26262-1:2018: the **FTTI** runs from the fault to a possible hazardous event. The **FDTI** is the longest time a safety mechanism takes to detect the fault, and the **FRTI** runs from detection to the safe state. Their sum (sometimes called FHTI) must stay below the FTTI (TI SFFS889, SFFS222; practitioner summaries). The FTTI's end point is itself a judgement (SAE 2019-01-0110, 2024-01-2791; USPTO 12347247), which is why docs/22 and 101 model it from vehicle dynamics.

## 2. Budget by path (rev 1.1, best current numbers)

| # | Path (who detects, who acts) | FDTI | FRTI | Total | Source / status |
|---|---|---|---|---|---|
| P1 | **CH-A** readback or check (SM-08A); CH-A drops its high side | 1 ms ADC window + 5 ms debounce = **6 ms** | TPS1H100 off (µs) + G6K release ≤ 3 ms + NC bounce ≤ ~3 ms = **≤ 6 ms** | **≈ 12 ms** | docs/81, 46, 94; bounce still to measure |
| P2 | **CH-B only** (CH-A is the faulty channel): SM-08B or SW-04 mismatch; CH-B stops its pump | 6 ms | gate decay **6–17 ms** + relay ≤ 6 ms | **≈ 18–29 ms** | docs/89: **over the 20 ms target**; ≈ 13–14 ms with the 10 nF gate (docs/89 E1) |
| P3 | **Link loss** (docs/106) | 3 ms (3 frames) | both channels act: the faster path wins (P1's FRTI, ≤ 6 ms); if CH-A is dead, P2's | **≈ 9 ms**, or **≈ 15–26 ms** with CH-A dead | docs/106 proposal |
| P4 | **CH-C guard**, gross analog fault (railed summer, broken line, opposite-sign error, SDIF) | comparator ~1.3 µs (+ 0.1–0.2 ms if docs/103's qualification is added) | latch + guard FET (µs) + relay ≤ 6 ms | **≈ 6 ms** | docs/87: blind to |Δ − Δexp| ≤ 0.25 V |
| P5 | **Watchdog** (MCU hang): TPS3850 timeout | **11 ms** | CH-A: enable AND (µs) + relay ≤ 6 ms; CH-B: pump decay 6–17 ms + relay | **≈ 17 ms** (CH-A hang); **≈ 23–34 ms** (CH-B hang, CH-B's own path) | docs/04 §4. **Update (docs/108):** with CH-A healthy, CH-A's 3 ms link timeout ends a CH-B hang in **≈ 9–12 ms**; the 23–34 ms is only CH-B's own, slower path |
| P6 | **Supply UV/OV** (TPS3702) | ≈ 20 µs | as P1 / P2 by channel | **≈ 6 ms / 12–23 ms** | docs/82; but a **fast rail collapse** exposes both lines for the relay time |
| P7 | **Both-line exposure** in docs/82 (rail collapse) and 83 (lost ground) | µs | relay release ≤ 6 ms, or **≤ 0.5 ms with the PhotoMOS** (docs/84) | **≤ 6 ms** of wrong signal | Not a "detect and react" path; the hardware just has to let go |
| — | Driver override ramp-out (FSR-06) | — | ≤ 200 ms by design | — | A functional transition, not a fault reaction |

## 3. What it shows

- **P1, P3 (CH-A alive), P4 and P7** fit easily inside the 20 ms target.
- **P2 and the CH-B side of P3, P5 and P6 don't**: the charge-pumped gate (docs/89) is the long pole every time CH-B is the channel that has to act. These are exactly the cases where CH-A is the faulty one, so they matter.
- Everything is still well inside an **FTTI ≥ 100 ms**, but that FTTI is itself provisional (docs/17 F8, docs/22, docs/101: the understeer gradient isn't measured yet).

## 4. Proposals (for the user's review)

1. **Replace docs/04 §4's single table with this per-path table** (docs/93 X5), and keep it current as a living budget beside docs/105's resource table.
2. **Fix the long pole:** the 10 nF gate cap or the active discharge FET (docs/89 E1/E2). With it, every path drops to about 19 ms or less (worst: a CH-B hang, 11 ms watchdog + ~2 ms gate + ≤ 6 ms relay), inside the 20 ms target.
3. **Measure, don't estimate:** the docs/89 E3 key-on timing test, the G6K bounce (docs/94), and the docs/58 fault-injection tests should report **detection-to-release** times per path, so the safety case carries measured numbers.
4. **Pin down the FTTI** with the docs/101 understeer test and the docs/22 model, then check the worst path (currently P5 CH-B, ~34 ms) against it with margin.

## Sources

- Method: TI [SFFS889 (F28001x safety manual, FTTI/FDTI)](https://ti.com/document-viewer/lit/html/SFFS889/GUID-2348D7FE-1722-4D82-BC93-5A874E87F8BC), [SFFS222](https://ti.com/document-viewer/lit/html/SFFS222/GUID-C94C9BFA-2DF4-41F8-B939-DFAE1D74DB88); SAE [2019-01-0110 (FTTI process)](https://saemobilus.sae.org/papers/a-fault-tolerant-time-interval-process-functional-safety-development-2019-01-0110), [2024-01-2791 (determining FTTIs)](https://saemobilus.sae.org/downloads/papers/2024-01-2791/Full%20Text%20PDF); [USPTO 12347247 (FTTI of ADAS)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12347247); [FuSa FTTI notes (nvdungx)](https://nvdungx.github.io/FUSA-FTTI); SemiEngineering, [ISO 26262](https://semiengineering.com/knowledge_centers/automotive/iso-26262/)
- Repo: docs/04 §4, 17, 22, 24, 46, 58, 81, 82, 83, 84, 87, 89, 93, 94, 101, 103, 105, 106
