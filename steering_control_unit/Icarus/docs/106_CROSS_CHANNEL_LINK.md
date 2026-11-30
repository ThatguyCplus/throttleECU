# 106: The CH-A ⇄ CH-B UART link: protocol, link loss and back-powering

Research plus a schematic check, 2026-11-20 (research loop; queue empty). SW-04 (docs/04) runs the cross-channel check over a plain UART (F280049C SCI-B ⇄ TMS570 SCI, the LIN module in SCI mode), with **470 Ω in series** on each direction (`design.py`). docs/06 F2 calls this the main check against a wrong CH-A command inside the envelope. No doc fixes the **rate, frame, timeout, link-loss reaction or back-powering limits**. **A link timeout is part of the reaction chain for that fault, so §3 item 2 is FTTI-relevant: user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| L1 | TI SPRY347, SPRADF6A, SFFS700 (dual-safety-MCU designs); BMS-design article (lockstep vs dual MCU) | In dual-MCU safety designs, the two MCUs **cross-check each other over a serial link**; on a mismatch **either one can force the safe state on its own**, through its own path to the actuator |
| L2 | USPTO 11360864 (vehicle safety control, lockstep and heartbeat) | One MCU monitors the other **cyclically**, with a cycle **shorter than the time the monitored side needs to reach its safe state**; a heartbeat unit is part of it |
| L3 | Chalmers thesis (dual-channel emergency stop) | Bidirectional cross-monitoring through a mailbox **plus an independent watchdog per channel** |
| L4 | TI SLAA689 (MSP430 back-powering); NXP AN4731; Microchip injection-current tables; ST community threads | Driving a pin of an **unpowered** MCU **back-powers it through its ESD diodes**, disturbing its supply even inside the diode current limit. Limit the current with a **series resistor**; typical per-pin injection limits are around **±1 mA** for general I/O (Microchip; check each TI part's data sheet). 1 kΩ on UART lines is a common community choice |

## 2. The arithmetic for rev 1.1

- If one channel is unpowered (its own rail failed, docs/82) and the other keeps transmitting, TX high = 3.3 V drives the dead RX through 470 Ω: **(3.3 − 0.6) V / 470 Ω ≈ 5.7 mA** into the dead MCU's supply. That's likely **above** typical per-pin injection limits (L4) and enough to half-power the dead channel.
- What a half-powered channel does matters. CH-B's low side needs a **PWM-driven charge pump** (SM-04), so a browned-out CH-B shouldn't energise a coil. Its supervisor should hold it in reset. But undefined I/O on a half-powered safety MCU is exactly what the DFA should rule out, not rely on.

## 3. Proposals (for the user's review)

1. **Series resistance:** raise the 470 Ω to **2.2 kΩ** (≈ 1.2 mA worst case) and confirm against the F28004x and TMS570 data-sheet injection limits. At 1 Mbaud the RC with ~10 pF input capacitance is about 22 ns, negligible.
2. **Frame and timeout:** one frame per 1 ms tick in each direction: {state, Δ commanded, Δ envelope, override flag, calibration-block CRC (docs/76), sequence counter, CRC-16}. At 1 Mbaud, 20 bytes take 0.2 ms. **Timeout: 3 missed or bad frames (3 ms)** → each channel drops **its own** enable (CH-A high side, CH-B low side) without waiting for the other (L1). Add the 3 ms to the docs/46 timing table (**FTTI chain: user's review**).
3. **Robustness:** receive by DMA or FIFO and process at a fixed point in the safety loop, so a **babbling** or noisy link can't starve the 1 kHz loop with interrupts; a stuck-low line (break) shows up as framing errors and then a timeout.
4. **Serialisation:** pack fields explicitly, byte by byte; the C28x has a **16-bit char** and the two cores differ in alignment (docs/80 §4). Test the link back-to-back with deliberately corrupted frames (docs/58).
5. **Key-on:** the existing T05 handshake (docs/12) runs over this link; add the docs/76 compatibility ID so mismatched builds refuse to engage.

## Sources

- Dual-MCU safety: TI [SPRY347](https://www.ti.com/document-viewer/lit/html/SPRY347/GUID-3DA5E464-4391-4248-B254-73C740E37ABB), [SPRADF6A](https://ti.com/document-viewer/lit/html/SPRADF6A/GUID-203DCA3F-C200-4E1E-B394-6EBB694EE3E7), [SFFS700](https://www.ti.com/document-viewer/lit/html/SFFS700/GUID-25394E64-BA04-40EC-A3CD-869F6DB5E36A.html), [SDAA393](https://www.ti.com.cn/document-viewer/cn/lit/html/SDAA393/GUID-C3AFEBB0-0B8D-4B2B-BC31-1FBD6D596E45); [Battery Design, lockstep vs dual MCU](https://www.batterydesign.net/battery-management-system/functional-safety/bms-hardware-architectural-metrics-spfm-lfm-pmhf/dual-core-lockstep-vs-dual-microcontroller-architectures-for-asil-d-bms/); [USPTO 11360864](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11360864); [Chalmers thesis](https://odr.chalmers.se/bitstreams/77759179-b294-4468-a5ff-74d971a4e22f/download); [Freescale MPC564xL white paper](https://investors.freescale.com/docs/en/white-paper/MPC564XLWP.pdf)
- Back-powering and injection: TI [SLAA689](https://edgeworker.ti.com/lit/pdf/slaa689); NXP [AN4731](https://NXP.com/docs/en/application-note/AN4731.pdf); Microchip injection current tables ([1](https://onlinedocs.microchip.com/pr/GUID-2BBF0A73-A043-4A40-A6CA-0FF154E4BFFE-en-US-6/GUID-8B909676-792C-40C6-993E-AC68B3871C18.html), [2](https://onlinedocs.microchip.com/oxy/GUID-4B3D771E-5647-4191-AD45-C897B0D23071-en-US-3/GUID-BBC663CE-0CC9-4FD7-8E3D-14D3902D3B52.html)); ST community, [current injection when VDD = 0 V](https://community.st.com/t5/stm32-mcus-products/how-to-protect-stm32-gpio-from-current-injection-when-vdd-0v/m-p/306219/highlight/true)
- Repo: `hardware/gen/design.py` rev 1.1 (LINK_A2B / LINK_B2A, 470 Ω); docs/04 (SW-04), 06 (F2), 12 (T05), 46, 58, 76, 80, 82
