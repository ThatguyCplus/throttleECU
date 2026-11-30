# 64: Safety case skeleton for Icarus (GSN-style)

Desk research plus a skeleton, 2026-11-19 (research loop, item 2 of `RESEARCH_QUEUE.md`). **Doesn't change Δmax or the FTTI.** It shows where each existing document sits as evidence and which leaves are still empty; the structure is for the user's review (and for the independent reviewer at gate G4, docs/29).

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| G1 | itemis, *Safety case* glossary; ISO 26262 framing | A safety case is an **argument supported by evidence**, the evidence being the ISO 26262 work products, built up across the lifecycle |
| G2 | GSN pattern papers (Mälardalen University: es.mdu.se 3694, 5880, 2689; McMaster ISSRE 2017) | GSN: a top **goal** decomposed through **strategies** into sub-goals until each leaf rests on **evidence**; the notation makes gaps visible (a goal with no evidence). Patterns and templates for ISO 26262 exist |
| G3 | Palin, Ward, Habli, Rivett (IET 2011) | A worked ISO 26262 safety-case structure; an ASIL claim decomposes into **severity, exposure and controllability** claims |
| G4 | TU Delft, Springer examples | ASIL D items (an intersection system, truck emergency braking) argued as "the product is safe" → sub-claims → evidence, with ASIL decomposition as one strategy |

## 2. Skeleton (text form of the GSN tree)

```
G0  Icarus is acceptably safe to use as a hands-on L2 overlay on the owner's 2000 Insight, on private ground
 ├─ C: item definition (docs/01), operating limits (docs/01 §5, docs/38)
 ├─ S1  Argue over hazards: the HARA is complete and correct
 │   ├─ G1.1 Hazards identified ............................ E: docs/02 §1–3
 │   ├─ G1.2 S/E/C ratings justified ....................... E: docs/02; C-tests ⟂ EMPTY (vehicle stages V2–V5)
 │   └─ G1.3 Controllability of a stuck overlay ............ E: docs/17, 22, 26, 45; ⟂ G1/G2 measurements EMPTY
 ├─ S2  Argue over safety goals SG1–SG5
 │   ├─ G2.1 SG1 (no unintended torque, ASIL D)
 │   │   ├─ S: decomposition B(D)+B(D) ..................... E: docs/03 §1, docs/11
 │   │   ├─ G: authority bounded in hardware ............... E: docs/04 SM-05, rev 1.1 R2 (docs/06 R9); ⟂ Δmax value EMPTY
 │   │   ├─ G: faults detected within the FTTI ............ E: docs/04 §4, 24, 46; ⟂ fault-injection results EMPTY (docs/58)
 │   │   ├─ G: hardware metrics met ........................ E: docs/07 (placeholder rates); ⟂ vendor FMEDA EMPTY (docs/34, C1)
 │   │   ├─ G: dependent failures addressed ................ E: docs/04 §6, 11 §4.4, 14 R1; ⟂ docs/54 F5 open
 │   │   └─ G: software developed to ASIL B(D) ............. ⟂ EMPTY (no firmware yet)
 │   ├─ G2.2 SG2 (driver can always override) ............ E: FSR-06, M1 (docs/12); ⟂ override threshold after G1
 │   ├─ G2.3 SG3 (no Icarus-caused loss of assist) ....... E: docs/19, 24, 33, 37, 41/42; ⟂ phase 5 limits EMPTY
 │   ├─ G2.4 SG4 (no silent loss of overlay) .............. E: docs/12, 25, 35, 39; ⟂ hands-on monitor decision (U2)
 │   └─ G2.5 SG5 (no oscillating/fast overlay) ........... E: SM-07, docs/45 slew; ⟂ slew choice (U8)
 ├─ S3  Argue over the process
 │   ├─ G3.1 Safety plan and confirmation measures ....... ⟂ EMPTY (docs/11 §2, docs/29)
 │   ├─ G3.2 Tool confidence ............................... E: check_netlist.py, analyze.py, bench_design_numbers.py; ⟂ review EMPTY
 │   └─ G3.3 Independent assessment ....................... ⟂ EMPTY (gate G4)
 └─ S4  Argue over assumptions
     ├─ A1 in phase ........................................ E: docs/14, 19, 59; ⟂ car confirmation at V0
     ├─ A2 relay gap tolerated .............................. E: docs/24; ⟂ phase 5 EMPTY
     ├─ A3 driver can overpower ............................. E: docs/17, 63; ⟂ G1 EMPTY
     └─ A6 hands-on driver .................................. E: docs/25, 39; ⟂ U2
```

`E:` = existing evidence; `⟂ … EMPTY` = a leaf with no evidence yet (the gaps G2 says the notation should expose).

## 3. What it shows

- **Most empty leaves are measurements** (G1, G2, phase 5, fault injection, V0–V5) and **two process items** (safety plan, independent assessment). Design documents are relatively complete.
- **The software leg is entirely empty**: no firmware exists for the Icarus MCUs yet.
- A drawing tool isn't needed now; the text tree can become a real GSN diagram (for example with the free Astah GSN or a draw.io template) when the reviewer is chosen.

## Sources

- [itemis: safety case](https://www.itemis.com/en/glossary/safety-case/)
- Mälardalen University GSN papers: [3694](https://www.es.mdu.se/pdf_publications/3694.pdf), [5880](https://www.es.mdu.se/pdf_publications/5880.pdf), [2689](https://www.es.mdu.se/pdf_publications/2689.pdf); McMaster, [ISSRE 2017 assurance case templates](https://www.cas.mcmaster.ca/~lawford/papers/ISSRE2017.pdf)
- Palin, Ward, Habli, Rivett, [ISO 26262 safety cases (IET 2011, Scribd copy)](https://www.scribd.com/document/505062451/2011IETPalinWardHabliRivett)
- [TU Delft example](https://repository.tudelft.nl/file/File_e6a01e59-0786-4e01-982a-5bb386fa14a0); Springer, [safety-case chapter](https://springerlink.bibliotecabuap.elogim.com/10.1007/978-3-030-82083-1_34); [SICE 2014 GSN slides](https://www.sice.or.jp/org/ce-wg/activity/wg/2014/02/26/images/20140226_Matsubara.pdf)
