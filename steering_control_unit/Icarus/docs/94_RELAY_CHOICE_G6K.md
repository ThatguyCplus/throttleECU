# 94: The relay in rev 1.1 (G6K-2F-Y) against the earlier choices

Live DigiKey check (read-only, nothing ordered) plus research, 2026-11-20 (research loop; follows docs/93 X6). `design.py` rev 1.1 fits **Omron G6K-2F-Y DC12** for **both K1 and K2**, noted "automotive equivalent TBD". docs/24 (gap timing), 37 (lifetime), 57 and 66 (stock) were written for the Axicom P2 / Panasonic TX2. **Relay timing is part of the FTTI chain (docs/24, 89), and the qualification question touches the project's AEC-Q rule: user's review.** No design value changed.

## 1. Data (DigiKey parametrics, 2026-11-20)

| | **G6K-2F-Y DC12** (rev 1.1) | TX2SA-12V-Z | TQ2SA-12V-Z |
|---|---|---|---|
| Maker | Aratas (formerly Omron Components) | Panasonic | Panasonic |
| Form, mount | DPDT, SMD gull-wing, **fully sealed** | DPDT, SMD, fully sealed | DPDT, SMD, not listed as sealed |
| Contacts | Ag + Au | Ag + Au | AgNi + Au |
| Coil | 12 V, **9.1 mA** (≈ 1.32 kΩ) | 12 V, 11.7 mA | 12 V, 11.7 mA |
| Must operate / **must release** | 9.6 V / **1.2 V** | 9 V / 1.2 V | 9 V / 1.2 V |
| Operate / **release** | 3 ms / **3 ms** | 4 ms / 4 ms | 4 ms / 4 ms |
| Operating temperature | **−40 to 85 °C** (one distributor lists −40 to 70 °C: confirm on the data sheet) | −40 to 85 °C | −40 to 85 °C |
| Qualification / grade | **none listed** | none listed | none listed |
| Stock / lead time | **25,687** / 43 weeks | **10** / 52 weeks | 121 / 52 weeks |
| Price (1 pc) | $5.05 | $2.31 | $2.41 |

Other sources: the Omron G6K catalogue gives typical operate and release times of about **1.2 ms**; FCL (Fujitsu) sells an **automotive signal-relay line** that includes the 2 Form C **FTR-B3** (1 A); Panasonic lists a **TX2SL** variant described as "SMD automotive". Neither was found on DigiKey in this check.

## 2. What changes because of the G6K

| Topic | Effect |
|---|---|
| Relay gap (docs/24) | Release ≤ 3 ms (vs 4–6 ms), so the per-relay gap and the pass-through settling improve. **Bounce isn't in the parametrics**: measure it on the bench (docs/24 §3) before re-doing the ≤ 7 ms figure |
| CH-B turn-off (docs/89) | Must-release 1.2 V on a 1.32 kΩ coil = **0.91 mA**: the low-side FET must get below ~1 mA, i.e. to about its threshold. That confirms docs/89's model; the slow gate decay is still the long pole |
| Cabin temperature (docs/68 P4) | 85 °C if the DigiKey figure holds; **70 °C would be too low** for a kick-panel location in summer. Read the official data sheet |
| Stock (docs/57, 66) | G6K is plentiful; TX2SA is nearly gone, which is likely why rev 1.1 moved |
| Same type for K1 and K2 (docs/04 §6 DFA) | Both relays are now the **same part from the same maker**: one batch defect or contamination hits both. docs/04 suggested considering two types. A **G6K + TQ2SA** pair (different makers, similar footprint class, same must-release) would add diversity, at the cost of a second footprint and the TQ's 4 ms timing |
| Project rule "AEC-Q only" | **No relay in this table is automotive-qualified.** Relays aren't AEC-Q100/Q200 parts anyway; automotive relays are qualified by the maker (e.g. the FCL automotive line, Panasonic's automotive signal relays). Either accept an industrial relay with a written rationale, or source an automotive-line part |

## 3. For the user's review

1. Confirm the G6K-2F-Y temperature rating (85 vs 70 °C) from the Aratas/Omron data sheet.
2. Decide: keep G6K for both (stock, sealed, fast), or **G6K + a second maker's relay** for K1/K2 diversity, or an **automotive-line** signal relay (FCL FTR-B3 family, Panasonic automotive signal relays) once availability is checked.
3. Redo docs/24's gap numbers with G6K bounce measured, and update docs/04 §4 relay release to the measured figure (docs/93 X5, X6).
4. Record the qualification rationale for whichever relay is chosen in the safety case (docs/64).

## Sources

- DigiKey (read-only parametrics): [G6K-2F-Y DC12](https://www.digikey.com/en/products/detail/aratas-formerly-omron-components/G6K-2F-Y-DC12/307649), [TX2SA-12V-Z](https://www.digikey.com/en/products/detail/panasonic-industry/TX2SA-12V-Z/649639), [TQ2SA-12V-Z](https://www.digikey.com/en/products/detail/panasonic-industry/TQ2SA-12V-Z/333977)
- Omron G6K: [product page](https://components.omron.com/sg-en/products/relays/G6K), [G6K news (2025)](https://components.omron.com/sg-en/news/20251126), [Japanese catalogue](https://www.fa.omron.co.jp/data_pdf/cat/g6k_sdbt-018_1_18.pdf), [Bürklin G6K-2F-Y 12 VDC](https://www.buerklin.com/en/p/29G8438), [CERN copy](https://sy-dep-epc-lpc.web.cern.ch/components/datasheets/epc-lpc%20(converters)/G6K%20-%20SMD%20Relay%20-%20OMRON.pdf), [Farnell copy](https://www.farnell.com/datasheets/2914111.pdf), [elcodis](https://elcodis.com/parts/6445407/G6K-2F-Y.html)
- Alternatives: FCL, [automotive signal-switching relays (GlobalSpec)](https://www.globalspec.com/FeaturedProducts/Detail/FCLComponentsAmerica/Signal_Switching_Relays_Automotive_Applications/360585/1); Panasonic, [TX2SL-H (datasheets.com)](https://www.datasheets.com/panasonic/tx2sl-h-5v-z), [signal relay series](https://na.industrial.panasonic.com/products/relays-contactors/mechanical-signal-relays/lineup/signal-relays/series/119572), [AGQ200S12 (DigiKey)](https://www.digikey.com/en/products/detail/panasonic-electric-works/AGQ200S12/1973205); [TX2SA-12V (Future Electronics)](https://futureelectronics.com/p/electromechanical--relays--signal-relays/tx2sa-12v-panasonic-3772910)
- Repo: `hardware/gen/design.py` rev 1.1 (K1, K2); docs/04 §4 and §6, 24, 37, 57, 64, 66, 68, 89, 93
