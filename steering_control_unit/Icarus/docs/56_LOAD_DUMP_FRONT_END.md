# 56: Rev 2.0 load-dump front end: concrete options for docs/13 D1

Desk research plus a sizing calculation, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Fills in option (a) of docs/23 for the TPS65381A-Q1's 40 V absolute maximum. **Doesn't affect Δmax or the FTTI.** The choice is decision U5 (docs/50) for the user.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| L1 | Analog Devices LTC4380 product page, LT Journal article, Mouser | **Surge stopper** driving an external N-MOSFET: **AEC-Q100**, 4–72 V operation, **8 µA** quiescent, gate clamp **31.5 V typ (30–33 V)** on the low-clamp variants, 50 V or adjustable on others. Rides through ISO 16750-2 load dumps from a **clamped** alternator without interrupting the load; on an **unclamped** dump it switches off to protect the FET |
| L2 | Same article | With an unclamped alternator, the whole dump energy lands in the on-board TVS; with test B (35 V clamped), the source resistance Ri isn't in series with the clamp |
| L3 | docs/23 | The Insight has no alternator; its DC-DC converter likely overshoots far less than an ISO dump, but that's unmeasured |

## 2. Option (a1): series resistor ahead of the TVS (calculation)

Assumptions: ISO test B, 35 V for 400 ms, Ri 0.5 Ω; a 24 V-standoff TVS conducting from about 27 V; board load about 0.2 A (docs/11); cold crank at 6 V at the connector.

| Series R | Dump current | Pulse energy in R | TVS clamp (est.) | Normal drop | Input at a 6 V crank |
|---|---|---|---|---|---|
| 1.0 Ω | 5.3 A | 11.4 J | ~35 V | 0.20 V | 5.80 V |
| 2.2 Ω | 3.0 A | 7.7 J | ~31 V | 0.44 V | 5.56 V |
| **3.3 Ω** | **2.1 A** | **5.9 J** | **~30 V** | **0.66 V** | **5.34 V** |
| 4.7 Ω | 1.5 A | 4.4 J | ~29 V | 0.94 V | 5.06 V |
| 10 Ω | 0.8 A | 2.3 J | ~28 V | 2.00 V | 4.00 V |

- **3.3 Ω** keeps the PMIC input near 30 V (10 V margin to 40 V) but drops 0.66 V in normal running and pushes a 6 V crank to 5.3 V, **below the PMIC's 5.8 V start threshold** (docs/13): the board would reset in a deep crank. That's safe (pass-through) but loses Icarus for that event.
- The resistor must be a **pulse-rated** part (anti-surge thick film or wirewound, several joules at 400 ms). The TVS clamp figures are estimates; use the chosen TVS's V-I curve.
- **The relay coils** should stay on the unlimited side if possible, so a coil inrush doesn't drop across R; their own drop-out at low voltage is the safe direction.

## 3. Option (a2): surge stopper (L1)

- LTC4380 + one AEC-Q101 N-MOSFET in series: **~0 V drop** in normal running (FET on), output held at ~31.5 V during a dump, 8 µA quiescent. No crank penalty. Costs about **$10–11** for the LTC4380 alone at DigiKey (checked 2026-11-19, docs/57), plus the FET, so roughly $11–12 more than a resistor and adds a FET with its own SOA check for 400 ms at (35 − 31.5) V × 0.2 A ≈ 0.7 W, which is easy.
- Its failure modes (FET short = no protection, latent; FET open = no power, safe) need an FMEDA line and a key-on check (VBAT vs PMIC input).

## 4. Recommendation for the user (U5)

- **(a2) LTC4380 + FET** if the margin and crank behaviour matter: no normal drop, ~31.5 V clamp, modest cost (~$11–12).
- **(a1) 2.2–3.3 Ω pulse resistor + TVS** if simplest and cheapest wins, accepting a reset in a deep crank.
- **(b) measure first** (docs/23 §3) can relax either later; it can't justify skipping protection before the car is measured.

## Sources

- Analog Devices: [LTC4380 product page](https://www.analog.com/en/products/ltc4380), [LT Journal: low quiescent current surge stopper for ISO 7637-2 and ISO 16750-2](https://www.analog.com/media/en/technical-documentation/lt-journal-article/LTJournal-V26N4-02-df-LTC4380-DanEddleman.pdf), [Mouser LTC4380 overview](https://www.mouser.co.uk/new/analog-devices/adi-ltc4380-stoppers)
- Coverage: [Power Systems Design](https://www.powersystemsdesign.com/articles/linears-8-c2-b5a-iq-surge-stopper-protects-electronics-from-overvoltage-overcurrent-transients/35/10083), [EE Power](https://eepower.com/new-industry-products/8a-iq-surge-stopper-protects-from-voltage-and-current-transients/), [Electropages](https://electropages.com/2016/04/linear-surge-device-protects-electronics-transients)
- docs/11, 13 (PMIC limits), 23 (Insight 12 V system)
