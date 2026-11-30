# 66: Alternatives for relay K2 (TX2SA stock nearly gone)

Live DigiKey check (read-only) plus research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Follows docs/57 (TX2SA-12V-Z down to 10 in stock). **Doesn't affect Δmax or the FTTI.** The choice is the user's; nothing ordered.

## 1. What K2 needs (docs/11, docs/13, docs/37)

DPDT (2 Form C), 12 V coil (~1 kΩ), **gold or gold-overlay contacts** for µA dry switching, release ≤ 4–6 ms, −40 to +85 °C, **a different vendor from K1** (TE P2), surface mount. No AEC-Q200 signal relay exists (docs/11 §5.3), so "marketed for automotive" is the best available.

## 2. Candidates (DigiKey, 2026-11-19)

| Part | Maker | Stock | Price | Contacts / rating | Notes |
|---|---|---|---|---|---|
| TX2SA-12V-Z (current K2) | Panasonic | **10** | $2.31 | Gold-clad twin crossbar, 2 A | Same pinout as K1 (docs/13) |
| TX2SA-L2-12V-Z, TX2SA-12V-TH | Panasonic | 0 | $4.7 | — | Latching / THT variants, out of stock |
| **TXS2SA-12V-Z** | Panasonic | **1,224** | $4.32 | 1 A, TX-S family | Same TX family: **pinout likely compatible, verify against the TX-S data sheet**; keeps vendor diversity from K1 |
| **TQ2SA-12V-Z** | Panasonic | 143 | $2.41 | Gold-clad silver, 500 mA (fine for µA signals) | TQ family: **different footprint and pin count** (new footprint needed) |
| **EE2-12NU** | KEMET | **8,888** | $2.29 | Silver alloy with **gold-alloy overlay**, 2 A, −40 to +85 °C, UL/CSA/TÜV | A third vendor; listed as general purpose, **no automotive marketing found**; footprint to check |
| G6K-2F-Y DC12 | Omron (Aratas) | 20,839 | $5.05 | Gold-clad, 1 A | Dropped in docs/11 as not marketed for automotive |
| G6S-2F DC12 | Omron (Aratas) | 2,658 | $4.92 | 2 A | Same automotive caveat |
| IM-series (e.g. IM03TS, 5 V) | TE | 5,291 | $4.60 | — | **Same vendor as K1**: loses the diversity K2 exists for |

## 3. Recommendation (for the user)

1. **Simplest:** buy a few TX2SA-12V-Z now (10 left) if rev 2.0 will be built soon; no design change.
2. **Lasting second source within the plan:** **Panasonic TXS2SA-12V-Z** (1,224 in stock): same vendor family as the current K2, so vendor diversity from TE stays; confirm pinout, coil resistance and release time against its data sheet before adopting.
3. **Third-vendor option:** KEMET EE2-12NU, plentiful and gold-overlay, but with no automotive claim and a new footprint; acceptable only on the same argument the P2 already uses (cabin mounting, key-on proof test, docs/11 §5.3).
4. Avoid another TE part for K2 (loses diversity) and the Omron G6K unless the automotive argument is dropped.

## Sources

- DigiKey live search through `~/tools/digikey_mcp`, 2026-11-19 (scratchpad cache `dk_k2.json`)
- KEMET EE2: [DigiKey EE2-12NU](https://www.digikey.co.uk/en/products/detail/kemet/EE2-12NU/4291099), [EC2/EE2 data sheet (DigiKey HTML)](https://www.digikey.at/de/htmldatasheets/production/2505563/0/0/1/ec2-ee2-series.html), [Farnell EE2-12NUH-L](https://il.farnell.com/kemet/ee2-12nuh-l/relay-signal-dpdt-250vac-220vdc/dp/2360793)
- Panasonic TX/TQ: [TX series catalogue (DigiKey)](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/410/TX_Series_Rev2010.pdf); docs/11, 13, 37, 57
