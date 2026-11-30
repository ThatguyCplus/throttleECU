# 37: Signal-relay wear-out over the car's life

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Feeds the FMEDA's relay failure modes (stuck-on-NO, open contact) and the key-on proof test (SM-09). **Doesn't change Δmax or the FTTI.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| W1 | TE Axicom P2 V23079 datasheet (K1; copy extracted for docs/13) | Mechanical endurance **typ. 10 × 10⁶** operations; electrical endurance **typ. 5 × 10⁶ at 12 V / 10 mA**, falling to 10⁵ at 12 V / 5 A |
| W2 | Panasonic TX series catalog (K2; same extraction) | Mechanical life **min. 10⁸** operations (at 180 cycles per minute) |
| W3 | TE, *Relay contact life* application note | In dry or low-level circuits, contacts can **fail to conduct even though they close**, because of a thin insulating film (sulfide, oxide, contamination) that only arcing breaks. **Gold overlay** is the usual answer and won't wear through unless arced |
| W4 | Relay application note (Scribd) | Gold *flash* burns off after a few arcing cycles, after which the silver base sulfides; keep gold-flashed contacts away from arcing loads |
| W5 | Electronic Design, *Testing techniques to improve relay reliability* | A dry-reed life test (28 units, 25 M operations, 10 V / 4 mA) failed at 8.4, 12.2, 21.8 and 22.6 M operations; screened populations about **0.2 % per million operations**. Reed relays, so only an analogy |
| W6 | MIL relay specs (NSSC mirror) | Failure rate expressed as % per 10,000 operations, from 100,000-operation tests, not as FIT |

## 2. Icarus's duty cycle (estimate)

- Engagements: say 10 per drive, 2 drives a day → about 7,300 operations a year.
- Key-on proof tests (T12–T16, docs/12): about 6 operations per relay per key-on → about 4,400 a year at 2 key-ons a day.
- **≈ 12,000 operations a year, ≈ 180,000 over 15 years.** That is **under 4 % of the P2's 5 × 10⁶ electrical rating** and under 2 % of its mechanical rating; the TX has 50× more mechanical margin. **Wear-out isn't a concern.**

## 3. What does matter

- **The film failure (W3) is the real low-level risk:** a contact that closes but doesn't conduct is an *open* NO or NC contact. On the NC side that's the dangerous direction for SG3 (EPS input floating, latching DTC), mitigated by the 100 kΩ bypass (R4) and caught by the key-on proof test. Icarus switches µA, no arcing, so **both relays must have true gold-overlay contacts, not gold flash**. The P2 has gold-covered bifurcated contacts rated to 100 µV (docs/13); the TX2 has gold-clad twin crossbar contacts. Both fit.
- **Infrequent switching is worse than frequent for film growth.** A car parked for weeks then switched once is the worst case; the key-on proof test (several operations) also wipes the contacts.
- **FMEDA input:** with wear-out negligible, the relay rates in `safety/element_model.py` should stay random-failure rates (per hour, SN 29500 or vendor FIT), not cycle-based. No change needed now.

## Sources

- TE P2 V23079 and Panasonic TX datasheets (local extracts from the docs/13 work); public copies: [TE P2 (Farnell)](https://www.farnell.com/datasheets/1728718.pdf), [Panasonic TX catalog (DigiKey)](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/410/TX_Series_Rev2010.pdf)
- TE, [Relay contact life](https://www.te.com/en/products/relays-and-contactors/electromechanical-relays/intersection/relay-contact-life.html)
- [Relay application note (Scribd)](https://www.scribd.com/doc/57099921/Relay-Application-Note)
- Electronic Design, [Testing techniques to improve relay reliability](https://www.electronicdesign.com/home/article/21201042/testing-techniques-to-improve-relay-reliability)
- Assembly Magazine, [Switches and relays: high reliability at low loads](https://www.assemblymag.com/articles/94940-switches-relays-high-reliability-at-low-loads)
- MIL relay specification mirror: [NSSC](https://ir.nssc.ac.cn/bitstream/2SGJ6JRJ/75868/1/86666)
