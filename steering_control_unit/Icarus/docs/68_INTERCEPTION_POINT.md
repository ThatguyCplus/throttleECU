# 68: Interception point revisited: connector B (cabin) or the gearbox 7P

Research plus a reasoned comparison, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Re-checks docs/04 §7 item 4 (cabin Y-harness at connector B) against the later findings. **Doesn't change Δmax or the FTTI.** Conclusion unchanged; one harness rule added for the user's review.

## 1. Facts

| # | Source | Finding |
|---|---|---|
| P1 | `EPS_PINOUT.md` | Connector B (14P, green) is on the EPS control unit **under the right kick panel, in the cabin**. The torque sensor's 7P (black) is **on the steering gearbox, left rear of the engine bay: "wet, hot and moving"** |
| P2 | ISO 16750-1 / -4 (iTeh catalogue, DIN, Intertek summaries) | Climatic loads are graded by **mounting location**; the engine-compartment temperature range is **much wider** than the passenger compartment's. The 2023 editions subdivide locations further and tie test severity to them; the 2010 edition of part 4 is withdrawn |
| P3 | IABG standards list (2025) | IPX4K = splash water at increased pressure, a typical engine-bay requirement; cabin units need much less |
| P4 | docs/11 §5.3, docs/13 | Both relays are −40 to +85 °C parts: **cabin only** |

## 2. Comparison with the newer findings

| Factor | Connector B (cabin) | Gearbox 7P (engine bay) |
|---|---|---|
| Temperature / water (P2, P3) | Cabin class; the relays' 85 °C limit fits (P4) | Engine-bay class; 85 °C relays and the TLV9064 op-amps would need re-qualifying; IPX4K sealing |
| Harness length to Icarus | Short | Long run through the bulkhead: more EMC pick-up on µA lines (docs/27) and more places for an open wire (docs/54 F5) |
| EMC (docs/27) | Close to the EPS ECU and its 20 kHz motor bridge (connector A is next to B) | Close to the motor itself: worse |
| Service / bypass (docs/11 §6, docs/33) | Plug-in Y with genuine connector halves; bypass plug in seconds | Hard to reach, heat-cycled |
| Signals available | VT3, VT6, Vcc1, Vcc2, VSP, NEP, IG1, WLP, RT+ all at one connector | Only the sensor's 5 lines |
| In-phase overlay (docs/14) | Unaffected by location | Unaffected |

**Conclusion: connector B stays the right interception point.** The newer findings (open-wire masking, EMC, relay temperature) all strengthen it.

## 3. One harness rule (for review)

Because docs/54 F5 makes a **sensor-side open wire** the worst single fault, keep the sensor-side run between connector B and Icarus **as short as possible and without splices** (docs/33): build the Y from genuine connector halves, put Icarus near the EPS ECU behind the kick panel, and route the AMPSEAL harness away from the motor cables at connector A.

## Sources

- Repo: `data_capture/EPS_PINOUT.md` (locations), docs/04 §7, 11, 13, 27, 33, 54
- ISO 16750: [ISO 16750-1:2023](https://iteh.es/catalog/standards/iso/c33947ef-4101-485e-ae6a-1fd36e4e2c04/iso-16750-1-2023), [ISO 16750-1:2018](https://iteh.es/catalog/standards/iso/4658ee9f-c1bb-4cf5-ad34-68b4eb415cad/iso-16750-1-2018), [ISO 16750-4:2023](https://iteh.es/catalog/standards/iso/0ad163f0-0b86-48d9-ae0c-8a7a8497548d/iso-16750-4-2023), [ISO 16750-4:2010 (withdrawn)](https://standards.iteh.ai/catalog/standards/iso/d9b22149-ab21-42b7-b6f6-43942d61d066/iso-16750-4-2010), [Intertek ISO 16750-4 summary](https://w3inte.intertek.co.th/automotive/standards/iso-16750-4/)
- [IABG environmental test standards list (2025)](https://iabg.de/fileadmin/Daten/06_MEDIATHEK/08_SONSTIGE-PDFs/Normen_Umweltsimulation_EN_2025.pdf)
