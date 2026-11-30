# 60: Kill switch and fusing for the bench EPS (and what applies in the car)

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Fills in docs/14 §5.1 H3/H5 ("kill switch rated for the motor current", "fuse 40 A or less"). **Doesn't change Δmax or the FTTI**; the bench wiring choice is the user's.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| K1 | `EPS_PINOUT.md` | EPS motor power +B (A2) comes from **Fuse 15, 40 A**; **IG1 (B6)** from Fuse 6, 7.5 A. The EPS has an internal fail-safe relay and an external motor relay (RT+, B11) it opens itself |
| K2 | Nilight, Intellitec 12 V battery disconnects | **100 A continuous**, 150 A intermittent, 500 A cranking for 5 s are common ratings for 12–32 V manual switches |
| K3 | Carling BD series data sheet (DigiKey) | **Endurance under load:** 50,000 make-break cycles at 100 A, 20,000 at 200 A, 3,000 at 250 A: a real switching rating, not just a carry rating |
| K4 | Waytek catalogue | Solid-state disconnects up to 300 A with built-in inductive-load protection |
| K5 | (gap) | No published **DC interrupting rating** for a stalled-motor fault was found for these switches |

## 2. Recommendation for the bench

1. **Primary stop: cut IG1 (B6), not +B.** With IG1 gone the EPS turns itself off: it opens its own motor relay and fail-safe relay (K1), so the arc happens inside the parts designed for it. A small switch or a 12 V latching push-button rated ≥ 10 A is enough. **Test it first** (docs/14 §5.4) by watching assist drop and RT+ go low on the scope.
2. **Backup hard stop on +B (A2):** a battery-disconnect switch with a **switching endurance rating at ≥ 100 A** (K3-type), within reach, for the case where the EPS doesn't respond to IG1. The motor's own inductive energy is small and the EPS H-bridge has freewheel diodes, but the switch should still be rated for breaking under load, not only carrying it (K5).
3. **Fuse at the battery:** 40 A on +B (same as the car's Fuse 15) and 7.5 A on IG1, as close to the battery as possible.
4. **Don't put the kill switch in the torque lines:** opening VT3/VT6 sets a latching DTC (docs/24).

## 3. In the car (stages V2 and later)

- The car keeps its own Fuse 15. The driver's and passenger's disengage (Icarus M1, plus the docs/36 suggestion) drop Icarus to pass-through but **don't turn off the EPS**, which is right on the road (losing assist mid-corner is hazard HE6).
- For closed-course testing only, an IG1-style EPS cut in reach of the second person is an extra layer, used only at low speed.

## Sources

- Repo: `data_capture/EPS_PINOUT.md` (fuses, relays)
- Carling, [BD series battery disconnect data sheet (DigiKey)](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/7156/bdseriaa.pdf), [TTI overview](https://www.tti.com/content/ttiinc/en/manufacturers/carling-technologies/products/Carling-Technologies-BD-Series-Battery-Disconnect-Switch.html)
- [Nilight 100 A disconnect](https://www.nilight.com/a/p/products/100a-on-off-disconnetc-battery-switch); [Intellitec 100 A latching disconnect](https://camperid.com/intellitec/battery-disconnect-switch-mpn-01-00055-000.html)
- Waytek, [catalogue: battery switches](https://catalog.waytekwire.com/Waytek-2023-Catalog-235/155/); TE, [battery disconnect switches](https://www.te.com/usa-en/products/relays-contactors-switches/switches/battery-disconnect-switches.html); [Littelfuse manual disconnects](https://origin-savvis.littelfuse.com/products/switches/manual-battery-disconnect-switches/080987_00.aspx)
