# 102: Water in the passenger footwell, and where to mount Icarus

Research plus a check of the local EPS manual, 2026-11-20 (research loop; queue empty). docs/68 chose connector B, under the right kick panel, partly because it's in the "dry cabin". docs/47 covers coating and leakage on the 1 MΩ nodes. Neither asks **how dry** that footwell really is on a 20-year-old car. **Doesn't change Δmax or the FTTI.** Moisture on the high-impedance taps is a slow-drift and open-wire risk (docs/47, 69), so the mounting rules in §3 are for the user's review.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| W1 | Honda, *2000–06 Insight EPS* (local copy), control-unit replacement | Step 2: **"Remove the right kick panel."** Confirms the right-hand location on the US (LHD) car |
| W2 | `data_capture/EPS_PINOUT.md` | EPS control unit and motor relay sit under the right kick panel, **on the wiper sub-harness** |
| W3 | Automotix component-location index, 2004 Insight | Lists the EPS unit under the **left** side of the dash. Likely a right-hand-drive or diagram variant: on **RHD cars (UK, Japan) the passenger footwell is on the left**. Check the car in hand, not the index |
| W4 | Honda-Tech (Integra, Civic, del Sol threads), S2Ki (S2000), CarComplaints (2000 Civic), Car Talk | On Honda cars of the same era, water reaches the **passenger footwell** through **clogged cowl drains**, a **failed cowl seal or dried foam strip** (water into the HVAC intake), or a **blocked A/C condensate drain** (only when the A/C runs). One Integra owner's water ran **onto the carpet next to the ECU** |
| W5 | Diagnostic advice in the same threads | Pull the kick panel and carpet, check whether the padding is wet first, run water over the windshield base and hood corner, check that the A/C drain flows |
| W6 | Go-Parts note on later Honda EPS faults | Inspect EPS connectors for **corrosion and loose pins**; water intrusion has corroded pins on similar Hondas |

No Insight-specific leak reports turned up. The causes above are generic to Honda's cowl and HVAC layout of the period.

## 2. Why it matters here

- Connector B and Icarus's Y-harness sit **low in the passenger footwell, under the cowl and next to the HVAC box**: the exact path W4 describes.
- The taps are **1 MΩ** nodes; a film of moisture or dried contamination forms leakage paths that shift readings slowly (docs/47) or, through corrosion, become intermittent opens (docs/69, 75).
- Humidity cycling inside a sealed box can condense on the board even without a leak.

## 3. Proposals (for the user's review)

1. **Pre-fit inspection** (adds to docs/77 §3 item 4): clear the cowl drains, check the cowl seal and foam, confirm the A/C condensate drain flows, check the footwell padding is dry, look for corrosion on connectors A and B.
2. **Mount high, not on the floor:** fix the Icarus box to the kick-panel or dash structure above carpet level, connector **pointing down**, with a **drip loop** in every cable so water runs away from the connector.
3. **Keep the Y-harness short and sealed** (docs/68): AMPSEAL at Icarus, genuine Honda halves at connector B, no splices; where possible keep connector B's own orientation.
4. **Enclosure:** splash-resistant (around IPX4 under ISO 20653, a cabin-floor class) with a **breather/vent membrane** rather than a fully sealed box, to avoid trapping condensation; conformal coat as docs/47.
5. **Check the car's hand of drive** before ordering harness lengths (W3).

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, component location and control-unit replacement (local copy; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf)); Automotix component locations: [2000](https://automotix.net/autorepair/diy/2000-honda-insight-component_location.html), [2001](https://automotix.net/autorepair/diy/2001-honda-insight-component_location.html), [2004](https://automotix.net/autorepair/diy/2004-honda-insight-component_location.html)
- Leak threads: Honda-Tech [Integra Type R](https://honda-tech.com/forums/acura-integra-type-r-8/passenger-floor-wet-3011566/), [Civic/del Sol](https://honda-tech.com/forums/honda-civic-del-sol-1992-2000-1/water-leak-passenger-side-floor-3188699/), [del Sol](https://honda-tech.com/forums/honda-civic-del-sol-1992-2000-1/93-del-sol-si-wet-floor-3227533/), [1996 Civic](https://honda-tech.com/forums/honda-civic-del-sol-1992-2000-1/96-honda-civic-water-floor-console-passengers-side-after-rains-3315929/); S2Ki, [S2000 passenger footwell](https://s2ki.com/forums/s2000-under-hood-22/water-leak-passenger-footwell-1020720); CarComplaints, [2000 Civic](https://m.carcomplaints.com/Honda/Civic/2000/body_paint/water_leaking_into_footwell.shtml); Car Talk, [rain water on passenger floor](https://community.cartalk.com/t/rain-water-on-passenger-floor/72721); Edmunds forum, [finding water leaks](https://forums.edmunds.com/discussion/comment/2329581); [diag.net](https://diag.net/discussion/shm9lj4wii2ilpz6v5najotwb2)
- Connector corrosion: [Go-Parts, Honda EPS note](https://www.go-parts.com/garage/obd-u0131-honda-insight-2019-2022)
- Repo: `data_capture/EPS_PINOUT.md`; docs/47, 68, 69, 75, 77
