# 110: How warm does Icarus get behind the kick panel?

Research plus a rough estimate, 2026-11-20 (research loop; queue empty). docs/94 and 109 showed that the G6K relays are rated to **85 °C** and need more coil voltage hot (11.7 V at 80 °C). docs/102 proposes a splash-resistant, vented box. No doc estimates how much the board **heats itself** inside that box, or what the footwell reaches on a hot day. **Doesn't change Δmax or the FTTI.** All numbers here are estimates to be replaced by measurement (§3).

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| H1 | ASU / UC San Diego, *Temperature* 2018 (Tempe, six cars, summer) | After 1 h in sun: cabin air **≈ 47 °C**, dashboard **≈ 69 °C**; in shade, cabin air ≈ 38 °C |
| H2 | JJMIE 2022 (parked car study) | Under direct sun: dashboard **87.5 °C**, steering wheel 60 °C, cabin air **59 °C**; black vs silver cars differ by up to **25 °C** |
| H3 | MDPI Engineering Proceedings 125(1):15 (2026, small hatchback) | Measured the **rear footwell**, windscreen and head height; summer thermal images span **38–81 °C** across surfaces (footwell values not in the abstract) |
| H4 | TI F28004x data sheet (SPRS945), *power consumption summary*; TI E2E thread | Current depends on use case; a user's full-load estimate was **~200 mA at 3.3 V** (not an official figure); the data sheet tables give per-mode values |

Footwell air sits **below the dashboard** and out of direct sun, so expect the hot-soak footwell somewhere between cabin air (~47–59 °C) and the hot surfaces: call it **~55–65 °C** after a long summer soak, to be measured.

## 2. Rough self-heating estimate (rev 1.1)

| Source | Estimate |
|---|---|
| CH-A F280049C (≤ ~200 mA at 3.3 V, H4) | ≤ 0.65 W |
| CH-B TMS570LS0432 (no figure found; assume similar) | ~0.4 W |
| 3.3 V LDOs from 5 V (dropping 1.7 V at the MCU currents) | ~0.5 W together |
| Two 5 V bucks from 12 V (~85 % efficient at this load) | ~0.3 W |
| Relay coils (2 × 12 V × 9 mA, inside the relays) | 0.22 W |
| CAN transceivers, op-amps, supervisors, LEDs | ~0.2–0.3 W |
| **Total** | **≈ 2–2.5 W** |

A closed plastic box of roughly 100 × 100 × 40 mm has about 0.036 m² of surface; with natural convection (h ≈ 5–7 W/m²K) that's **≈ 4–6 K/W**, so **≈ 10–15 K** of internal rise. The relay coils add their own few kelvin of self-heating.

**Result:** a hot-soaked footwell (~60 °C) + box rise (~12 K) + coil self-heating (~5 K) puts the relay coils near **75–80 °C**: inside the 85 °C rating but with little margin, and right where docs/109's pull-in needs **~11.5–11.7 V**. It drops quickly once the cabin's A/C runs. The TI parts (−40 to 125 °C) and the op-amps have far more margin.

## 3. Proposals (for the user's review)

1. **Measure**: a thermocouple or the MCUs' internal temperature sensors, logged (docs/61) through a summer hot soak and a drive, inside and outside the box.
2. **Cut the obvious heat**: the 3.3 V **LDOs dropping from 5 V** are the biggest avoidable loss. Feeding them from a lower intermediate rail, or using a small buck, would halve it (a schematic decision). LED current can be minimal or LEDs can be off in normal running.
3. **Mount the relays at the cool end of the board** and away from the regulators; vented box (docs/102); avoid direct sun or heater-duct air.
4. **Engage window**: docs/109's VBAT ≥ ~12.8 V rule already covers a hot coil; optionally also refuse engagement above a board-temperature limit (e.g. 75 °C) until the cabin cools.

## Sources

- Cabin temperatures: [ASU news (2018 study)](https://news.asu.edu/20180516-discoveries-asu-study-hot-cars-can-hit-deadly-temperatures-within-one-hour), [UC San Diego Scripps highlight](https://scripps.ucsd.edu/news/research-highlight-hot-cars-can-hit-life-threatening-levels-approximately-one-hour), [Live Science](https://www.livescience.com/62651-how-hot-cars-get.html), [EurekAlert](https://www.eurekalert.org/news-releases/824646); [JJMIE 2022](https://jjmie.hu.edu.jo/vol16-5/06-JJMIE-184-22.pdf); [MDPI Eng. Proc. 125(1):15](https://www.mdpi.com/2673-4591/125/1/15)
- MCU power: TI F28004x data sheet, [power consumption summary](https://ti.com/document-viewer/lit/html/SPRS945G/GUID-93E133FF-83DE-4472-82E4-3901DF618D99), [current consumption](https://www.ti.com/document-viewer/lit/html/SPRS945G/GUID-C1A9DC3F-965D-4266-B86E-67DFDE267C95); [TI E2E, F280049C current consumption](https://e2e.ti.com/support/microcontrollers/c2000-microcontrollers-group/c2000/f/c2000-microcontrollers-forum/985588/tms320f280049c-current-consumption)
- Repo: `hardware/gen/design.py` rev 1.1 (supply chains, relays, LEDs); docs/43, 61, 94, 102, 109
