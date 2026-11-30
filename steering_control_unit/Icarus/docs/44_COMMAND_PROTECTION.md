# 44: Protecting the planner's CAN command (SW-01)

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SW-01 (CRC, rolling counter, ≤ 50 ms timeout, range check) and FSR-07. **Doesn't change Δmax or the FTTI**, but the timeout is part of the reaction budget, so the user should confirm §3.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| E1 | AUTOSAR E2E Library SWS (R4.2.2) and E2E Protocol spec (R24-11), contents | Standard end-to-end protection **profiles** for in-vehicle messages, with defined **timeout detection** and receiver state machines. Profiles 1 and 2 are the classic CAN ones; Profile 11 is a later compact CAN profile. The normative text wasn't retrieved |
| E2 | Open-source implementations (`autosar-e2e`, `e2e-protection` Rust crates) | **Profile 11 layout:** byte 0 = **CRC-8** (polynomial 0x1D, SAE J1850, init 0x00), byte 1 = 4-bit **Data-ID nibble** + 4-bit **counter**, then the payload. Variant 11C uses the nibble for protection; default allowed counter jump is 1. P11 for classic CAN, P22 for CAN FD |
| E3 | Bench logs, docs/31 | The Toyota SAS frame has a checksum but **no counter**: an example of why a counter matters (a frozen sender looks valid) |

## 2. Proposal for Icarus (follows Profile 11, user's call)

- **Frame (8 bytes, one ID, e.g. 0x2E4-class):** byte 0 CRC-8 (0x1D) over a 16-bit **Data ID** (not sent, known to both ends) plus bytes 1–7; byte 1 = 4-bit counter + 4-bit mode (engage request / Δ valid); bytes 2–3 = commanded Δ (signed, in 0.1 mV or in N·m×100 once G1 sets the scale); bytes 4–5 = planner's own speed (for SW-02); byte 6 = sequence of the planner's last received `ICARUS_DIAG`; byte 7 spare.
- **Receiver rules, run independently on CH-A and CH-B** (both have their own CAN transceiver, docs/11 §3):
  1. CRC wrong → frame ignored, counts as missing.
  2. Counter not previous + 1 → ignored (repeat or skip); more than one skip in a row → ramp-out.
  3. No valid frame for **50 ms** (5 frames at 100 Hz) → ramp-out; for **200 ms** → disengage with warning.
  4. Δ outside the speed table or changing faster than the slew limit (docs/21 P5: ≥ 1.5 s from 0 to full) → reject.
- **Why the Data ID matters:** CRC-8 with a hidden Data ID catches a valid frame from another node landing on the wrong ID (masquerade), which a plain checksum doesn't.
- **Residual error:** CAN's own CRC-15 catches line errors; the E2E CRC-8 + counter + timeout target the faults CAN can't see (a stuck or repeating sender, a software bug writing the wrong ID). The quantitative residual-error argument is in the AUTOSAR spec, which should be read before relying on it for ASIL D.

## 3. For the user

- Confirm the 50 ms timeout and 100 Hz command rate (fits the 100 ms FTTI placeholder with 20 ms reaction).
- Choose the Δ unit once G1 sets volts per N·m.

## Sources

- AUTOSAR, [E2E Library SWS R4.2.2](https://www.autosar.org/fileadmin/standards/R4.2.2/CP/AUTOSAR_SWS_E2ELibrary.pdf), [E2E Protocol PRS R24-11](https://autosar.org/fileadmin/standards/R24-11/FO/AUTOSAR_FO_PRS_E2EProtocol.pdf), [E2E Library R3.2.3](https://www.autosar.org/fileadmin/standards/R3.2.3/CP/AUTOSAR_SWS_E2ELibrary.pdf)
- Implementations: [autosar-e2e Profile 11 source](https://docs.rs/crate/autosar-e2e/latest/source/src/profiles/profile11.rs), [autosar-e2e README](https://docs.rs/crate/autosar-e2e/1.0.0/source/README.md), [e2e-protection P11](https://docs.rs/crate/e2e-protection/0.2.0/source/src/p11.rs)
- docs/31 (SAS frame without counter), docs/21 (slew-rate precedent)
