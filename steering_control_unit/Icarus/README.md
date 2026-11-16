# Icarus — dual-channel steering torque-overlay unit (Honda Insight EPS)

Icarus adds a **bounded, double-monitored steering torque** by intercepting the OEM EPS torque-sensor signals (VT3/VT6). The OEM EPS still drives the motor. If anything goes wrong, Icarus drops out and the car steers exactly as stock.

**Status:** concept phase (ISO 26262 Parts 3–4 drafts). No schematic, PCB or firmware yet.

## Core safety idea: a deliberately overbuilt interceptor

- **Fail-silent hardware.** With no power or no enable, NC relay contacts put the OEM sensor straight through to the EPS.
- **Three independent shut-off channels:**
  - CH-A, the control F280049C;
  - CH-B, the monitor F280049C;
  - CH-C, an analog comparator guard with no software, which latches off.

  Any one of them removes the overlay.
- **Two cascaded relays.** The overlay reaches the EPS only if both are energized. Each coil needs a high side from one MCU and a low side from the other.
- **No shared regulators.** Each channel has its own buck, LDO, supervisor and window watchdog.
- **Authority limited by resistors.** The largest torque offset is fixed in analog hardware, so software can't exceed it.
- **One offset, both lines, by circuit.** VT3 and VT6 move in phase (measured 2026-11-15), so one DAC feeds two identical summers, one op-amp package per line, and the readbacks check that the two offsets stay equal. The EPS's VT3/VT6 plausibility DTCs latch until erased.

## Documents

| File | ISO 26262 | Contents |
|---|---|---|
| [docs/00_PROJECT_BRIEF.md](docs/00_PROJECT_BRIEF.md) | — | The improved project prompt: goals, reuse, constraints, limits |
| [docs/01_ITEM_DEFINITION.md](docs/01_ITEM_DEFINITION.md) | Part 3 §5 | Functions, boundary, interfaces, modes, assumptions |
| [docs/02_HARA.md](docs/02_HARA.md) | Part 3 §6 | Hazardous events, S/E/C, ASIL, safety goals SG1–SG5 |
| [docs/03_FUNCTIONAL_SAFETY_CONCEPT.md](docs/03_FUNCTIONAL_SAFETY_CONCEPT.md) | Part 3 §7 | FSR-01…16, decomposition B(D)+B(D), safe states |
| [docs/04_TECHNICAL_SAFETY_CONCEPT.md](docs/04_TECHNICAL_SAFETY_CONCEPT.md) | Part 4 §6 | Block diagram, hardware/software safety mechanisms, timing, metrics, DFA |
| [docs/05_HARDWARE_BASIS.md](docs/05_HARDWARE_BASIS.md) | Part 5 input | Parts (reused vs new), rails, MCU resource budget |
| [docs/06_SAFETY_ELEMENT.md](docs/06_SAFETY_ELEMENT.md) | Parts 5, 9 | Safety element tree, ASIL allocation, analysis findings F1–F7, recommendations R1–R6 |
| [docs/07_FMEDA_FTA.md](docs/07_FMEDA_FTA.md) | Part 5 §8–9 | Generated FMEDA (SPFM/LFM/PMHF), connector short analysis, cut sets, sensitivity |
| [docs/11_REV2_DESIGN_REVIEW.md](docs/11_REV2_DESIGN_REVIEW.md) | Parts 2–9 | **Rev 2.0 decision (2026-11-15):** safety PMIC per channel, LiPo backup / CH-C / speed stage cut, all-automotive BOM, FMEDA trade study (`safety/rev2_trade.py`) |
| [docs/12_SELF_TEST.md](docs/12_SELF_TEST.md) | Parts 4–5 | Self-test windows (power-up, key-on engine off, parked post-run, driving), test list, added safety functions M1–M10 |
| [docs/13_REV2_DATASHEET_FINDINGS.md](docs/13_REV2_DATASHEET_FINDINGS.md) | Part 5 | Datasheet check of the rev 2.0 parts; pin data in `hardware/gen/rev2_parts.py`. New risk D1: load dump vs the PMIC's 40 V rating |
| [docs/14_EPS_DATA_GAME_PLAN.md](docs/14_EPS_DATA_GAME_PLAN.md) | Parts 3–5, 8 | **First EPS bench data (2026-11-16):** VT3/VT6 are in phase (A1 disproved), assist curve with a cliff, what changes in Icarus, bench campaign, safety plan, gates G1–G5 |
| [docs/15_GAME_PLAN_SUMMARY.md](docs/15_GAME_PLAN_SUMMARY.md) | — | One-page version of doc 14 |
| `safety/` | — | `element_model.py` (the model), `analyze.py` (the analysis), `fmeda.csv` |

## Related folders (read-only references)

| Folder | Used for |
|---|---|
| `../data_capture/` | EPS pinout, signal levels and DTC behaviour. The logger measures the TBD-DATA values |
| `../toyota_sas/` | Steering-angle sensor on CAN |
| `../../f411testingreliablitymotor/c2000_f280049_throttle/` | Parts, layout rules and `safety.c` patterns. **Do not modify** |

## Planned layout

```
Icarus/
  docs/        ISO 26262 work products (this phase)
  hardware/    KiCad project (next: schematic)
  firmware/    ch_a_control/, ch_b_monitor/ (CCS projects, after the schematic)
  test/        HIL bench plans using the data logger and the VSP/NEP generator
```

## Next steps

1. **Measure the TBD-DATA values on the bench** (docs/14 §4): volts per N·m, the assist curve at road speed, the EPS mismatch limits, and the relay-gap tolerance (A2). A1 is settled: in phase.
2. **Freeze Δmax, the relay part and the interception harness**, then draw the schematic in `hardware/`.
3. **Run the FMEDA** (SPFM/LFM/PMHF) on the schematic and iterate the safety mechanisms.
4. **Write the firmware** for both channels, then run the HIL bench, then do vehicle tests on private ground.

Compliance with ISO 26262 also needs a safety plan, confirmation reviews and an independent assessment. These documents are inputs to that process, not a substitute for it.
