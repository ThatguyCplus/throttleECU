# 47: Conformal coating, sealing and leakage at the 1 MΩ taps

Desk research plus a calculation, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on the readback accuracy (docs/43), the layout of the overlay block (gate G3) and the creepage item in `hardware/README.md`. **Doesn't change Δmax or the FTTI**; the layout rules in §3 are for the user's review.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| C1 | ISO 20653:2023 (DLS EMC, SGS, Arrow summaries) | The road-vehicle IP code; the required grade depends on **where the unit is mounted** (passenger compartment, covered engine bay, exposed engine bay, exterior). The grade for a cabin unit isn't given in the free summaries; the OEM's environmental spec normally decides it |
| C2 | High-impedance PCBA notes (industrial monitor knowledge base) | Coating controls surface leakage, dendrites and corrosion, but **coating over contamination is worse than no coating**: it traps residue and moisture. Check surface insulation resistance (SIR) before coating; ROSE cleanliness testers can't verify above about 60 MΩ |
| C3 | Guard-ring design notes (Best PCBs blog) | A **guard ring driven to the protected node's own voltage** (from a low-impedance source, e.g. the buffer output) removes leakage into the node; a grounded guard around a node sitting volts above ground can make it worse |

## 2. Calculation: what surface leakage does to a 1 MΩ tap

Each Icarus tap is 1 MΩ from a torque line into a follower input (FSR-14). A leakage path from nearby copper forms a divider with that 1 MΩ:

| Leakage resistance | From 12 V copper (VBAT, coil) | From 5 V copper |
|---|---|---|
| 100 MΩ (a damp, dirty board) | **94 mV error** | 25 mV |
| 1 GΩ | 9.5 mV | 2.5 mV |
| 10 GΩ (clean, dry, coated) | 0.9 mV | 0.2 mV |

**The readback budget is single-digit millivolts (docs/43).** A humid, contaminated board near 12 V copper could add tens of millivolts to a tap: enough to false-trip the guard or, worse, to mask a real mismatch. The taps feed monitoring only (the EPS path is the low-impedance summer output), so this is a detection problem, not a steering one.

## 3. Layout and process rules (for the user's review, apply at G3)

1. **Driven guard ring** around each 1 MΩ tap node and its op-amp input pin, driven by that follower's own output (C3). Both layers, plus the 100 pF cap inside the ring.
2. **Distance:** keep VBAT, coil and switching-regulator copper several millimetres from any 1 MΩ node; the creepage open item in `hardware/README.md` should become a netclass rule for the tap nets.
3. **Clean, then coat:** wash the assembly (no-clean flux residue under TSSOPs is the classic leakage path), check SIR on a sample, then coat (C2). Acrylic is the easy-to-rework default; the chemistry choice wasn't covered by the sources found.
4. **Enclosure:** cabin mounting behind the kick panel; seal the AMPSEAL through the wall (docs/11 §6) and add a breather or desiccant against condensation, since the footwell sees wet shoes and HVAC humidity.

## Sources

- ISO 20653: [DLS EMC overview](https://www.dlsemc.com/iso-20653-road-vehicles/), [SGS IP tests](https://www.sgs.com.tw/en/service/page/119/2/121-reliability-auto-services/313-iso20653-road-vehicles-ip-tests), [Arrow on IP ratings in automotive electronics](https://www.arrow.com/en/research-and-events/articles/understanding-ip-ratings-in-automotive-electronics-manufacturing), [ISO 20653:2023](https://online.standard.no/en/iso-20653-2023)
- High-impedance PCBA: [IPC SIR testing for high-impedance PCBA](https://industrialmonitordirect.com/blogs/knowledgebase/ipc-sir-testing-for-high-impedance-pcba-achieving-sub-microamp-leakage), [conformal coating best practices](https://industrialmonitordirect.com/blogs/knowledgebase/conformal-coating-for-outdoor-iot-field-proven-best-practices)
- Guard rings: [Best PCBs, guard ring PCB](https://www.bestpcbs.com/blog/2026/08/guard-ring-pcb/), [circuit board conformal coating](https://www.bestpcbs.com/blog/2026/07/circuit-board-conformal-coating/)
