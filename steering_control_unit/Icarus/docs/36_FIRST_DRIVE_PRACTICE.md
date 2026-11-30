# 36: How other projects run first drives of a steering controller

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Compares published practice with the vehicle stages in docs/14 §5.6. **Doesn't change Δmax or the FTTI.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| F1 | openpilot car-porting tools (DeepWiki summary of the repo); opendbc README | Before any road test: interface tests that catch signal typos without a car, a **route check** of recorded drives for missing or blocked messages and safety mismatches, and safety logic with **unit tests for every car variant and 100 % line coverage enforced** |
| F2 | comma.ai porting guides | Each brand's safety model has its own regression test file; a video of the car under control is required before a port is listed. No published first-drive procedure |
| F3 | Chalmers steer-by-wire test vehicles (two papers) | Production car with **dual command pedals**; a **co-driver on the other seat ready to intervene**; a hand-wheel torque input **immediately interrupts** the external steering interface, which made it "a safe platform for testing on test tracks" |
| F4 | CMU SRX research vehicle (IV 2013) | Tested extensively on a **closed test field before public roads**; the drive-by-wire system and computers are tied to an **E-stop** |
| F5 | AVL, IPG (industry) | Steer-by-wire development follows ISO 26262 and DIN 70065, with redundant power and fail-operational concepts; much testing moves to HIL and simulation first |

## 2. Compared with Icarus (docs/14 §5.6)

| Practice | Icarus today | Gap |
|---|---|---|
| Software safety unit tests with full coverage (F1) | Planned (ISO 26262-6, docs/11 §2), not written | Write unit tests for the engage envelope, limits and override **before** V2 |
| Replay of recorded data through the safety logic (F1) | Bench logs exist (docs/14) | Add a replay harness: feed `merged.csv` into the firmware's safety functions offline |
| Driver override cuts the interface at once (F3) | SW-03 + hardware disengage (M1) | Same idea; covered |
| Second person able to intervene (F3) | docs/14 §5.6: two people from V2 | Covered; consider a passenger-side kill switch, as F3's dual controls do |
| Closed course before roads (F4) | Private ground only (V3–V5) | Covered |
| E-stop tied to the actuator (F4) | Kill switch on EPS supply (bench); M1 disengage (car) | In the car, make sure the second person can reach a disengage too |

## 3. Suggestions (user's call)

- Before stage V2: a **replay test** of the bench and car logs through the firmware's safety functions, and unit tests of SW-01 to SW-05 with coverage measured.
- A second disengage button on the passenger side, wired into the same M1 coil-return loop (two NC contacts in series).

## Sources

- [openpilot car porting and simulation tools (DeepWiki)](https://deepwiki.com/commaai/openpilot/5.8-simulation-and-car-porting-tools); [opendbc README](https://cdn.jsdelivr.net/gh/commaai/opendbc@master/README.md); comma.ai, [How to write a car port](https://blog.comma.ai/how-to-write-a-car-port-for-openpilot/), [Toyota port guide](https://blog.comma.ai/openpilot-port-guide-for-toyota-models/), [car port docs](https://docs.comma.ai/how-to/car-port/)
- Chalmers: [537171](https://research.chalmers.se/publication/537171/file/537171_Fulltext.pdf), [543606](https://research.chalmers.se/publication/543606/file/543606_Fulltext.pdf)
- CMU, [SRX autonomous vehicle (IV 2013)](https://ri.cmu.edu/pub_files/2013/6/2013_IV_SRX.pdf)
- AVL, [steering for automated driving](https://publications.avl.com/avl-focus-issue-2025/page/43); IPG, [steer-by-wire test and validation](https://www.ipg-automotive.com/events/news/news-detail/steer-by-wire-efficient-test-and-validation-of-next-generation-steering-systems)
