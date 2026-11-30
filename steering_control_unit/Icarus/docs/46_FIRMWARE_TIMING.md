# 46: Firmware timing for both channels (1 kHz safety cycle)

Desk research plus an estimate, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SW-05 (readback at ≥ 1 kHz, ≤ 5 ms debounce), SW-08 (watchdog served from the end of a verified cycle) and the ≤ 20 ms reaction budget (docs/04 §4). **Doesn't change Δmax; supports the FTTI budget** (no review needed unless the estimate in §2 is challenged).

## 1. Findings

| # | Source | Finding |
|---|---|---|
| T1 | TI SPRACW5A (C2000 real-time benchmarks) and SPRACS0 (CLA offloading) | F28004x ADC interrupt response: **17 cycles on the CLA, 47 on the C28x**; with "early interrupt" the ISR starts while the conversion is still running. The **CLA can run a whole control or monitoring task** (sample, compute, act) with no C28x involvement |
| T2 | C2000Ware examples | `cla_ex5_adc_just_in_time`, `cla_ex6_cpu_offloading`, `cla_ex7_shared_resource_handling`: ready starting points |
| T3 | F28004x training material | 100 MHz C28x + CLA, ePWM-triggered ADC start-of-conversion |
| T4 | (gap) | No TMS570 RTI/HALCoGen cycle-time reference found this round; HALCoGen's RTI compare interrupt is the usual 1 kHz tick |

## 2. Estimated budget per 1 ms cycle

| Task | CH-A (F280049C, 100 MHz) | CH-B (TMS570, 80 MHz) |
|---|---|---|
| ADC: ~10 channels, timer-triggered, read in ISR | < 2 µs (CLA) | ~5 µs |
| Readback math: RAW, EPS, Δ, SDIF, sum of 6–8 comparisons | ~5 µs | ~5 µs |
| CAN E2E receive: CRC-8 table lookup over 8 bytes + counter (docs/44) | ~2 µs | ~2 µs |
| Cross-channel UART frame with CRC-16 | ~5 µs | ~5 µs |
| State machine, limits, slew, envelope (SW-02/03) | ~20 µs | ~20 µs |
| Background self-test slice (RAM/flash CRC, STL / SafeTI) | ~100 µs | ~100 µs |
| **Total** | **≈ 135 µs (≈ 14 %)** | **≈ 140 µs (≈ 14 %)** |

These are order-of-magnitude estimates, not measurements. Even 3× worse leaves half the cycle free.

## 3. Proposed structure (both channels)

1. **Timer-triggered ADC at 1 kHz** (ePWM on CH-A, RTI on CH-B), so sampling is jitter-free and both channels sample on their own clock (diversity, T45 cross-check).
2. **Safety ISR** (CLA on CH-A): acquire, run every readback and limit check, set or clear the channel's GPIO enable directly. Fault reaction never waits for the main loop.
3. **Main loop:** CAN E2E, UART link, state machine, diagnostics frame, background self-test slices.
4. **Watchdog (PMIC Q&A):** answered only after the main loop has seen a complete, verified ISR cycle count and a passing self-test slice (SW-08); never from the ISR.
5. **Debounce 5 ms = 5 cycles**, fault reaction then **≤ 1 ms to drop the enable + ≤ 7 ms relay release** (docs/24): about 13 ms, inside the 20 ms target.

## Sources

- TI, [SPRACW5A real-time benchmarks (C2000)](https://www.ti.com/document-viewer/lit/html/SPRACW5A/GUID-C1B6DAA5-D038-4A18-ABC7-50D7020CCB87), [SPRACS0 CLA offloading](https://ti.com/lit/SPRACS0), [C2000 CLA software development guide](https://software-dl.ti.com/C2000/docs/cla_software_dev_guide/_static/pdf/C2000_CLA_Software_Development_Guide.pdf), [F28004x microcontroller training](https://software-dl.ti.com/trainingTTO/trainingTTO_public_sw/F28004x/F28004x_Microcontroller_1-0.pdf), [F28004x FRM example guide](https://dev.ti.com/tirex/explore/content/C2000Ware_DigitalPower_SDK_5_04_00_00/c2000ware/device_support/f28004x/docs/F28004x_FRM_EX_UG.pdf)
- docs/04 §4 (reaction budget), docs/24 (relay release), docs/44 (E2E frame)
