# 35: Driver warnings when Icarus disengages

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SG4 (no unannounced loss of overlay, warning within 200 ms, FSR-15) and on A6 (hands-on driver). **Doesn't change Δmax or the FTTI.** The hardware suggestion in §3 is for the user's review.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| D1 | UN R79 (as summarised by ESV 2017 and GRVA documents) | Category B1 lane-keeping is **hands-on**; R79 tests a **warning cascade** for hands-off (an optical warning first, escalating), at two speeds; haptic warnings may replace acoustic ones only in some vehicle classes, and not through the steering wheel alone. A system switching to standby must be signalled. Exact timings need the consolidated text (docs/25 gives 15 s warning / 1 min deactivation for hands-off) |
| D2 | Gold et al. 2013; Eriksson & Stanton 2017 review of 25 studies | Take-over time budgets studied most: **3, 4, 6, 7 s**; drivers distracted by a task take about **1–4 s**, up to 4–8 s in complex scenes; with time pressure removed they take 2–3.5 s longer. Shorter budgets → faster but **poorer-quality** take-overs. Reviews argue even 7 s may not cover the spread |
| D3 | Lin et al. (via the reviews) | Undistracted drivers react in **0.8–1.8 s** in emergency take-overs |

## 2. What this means for Icarus

- **Icarus is hands-on (A6, level 2).** With hands on, a disengage returns the steering to the driver instantly (pass-through), and the driver is already in the loop: the 0.8–1.8 s figure (D3) applies, not the 4–7 s take-over budgets (D2), which are for drivers who were out of the loop.
- **That makes the hands-on monitor (docs/25) the real enabler of SG4's C1 rating**, not the warning itself: if the driver might be hands-off, a silent disengage leaves them with seconds, not tenths, to react.
- **What a disengage warning should do:** say *that* Icarus stopped and *why* (fault vs planner request), immediately (≤ 200 ms, FSR-15), in a way a driver notices without looking: an optical signal alone (the IND_OUT lamp) is the weakest modality; R79 escalates from optical to acoustic.

## 3. For the user's review (hardware, no change made)

- **Add an acoustic channel:** a small automotive piezo buzzer driven like IND_OUT (both channels can sound it, as M4 does for the lamp). A fault-driven disengage would then give lamp + chime; a planner-requested disengage, lamp only or a short tone. About $1 and one more driver FET.
- **Escalation for hands-off (with docs/25):** lamp at 15 s hands-off, lamp + chime shortly after, ramp-out and stay off at 60 s.
- Also log every warning on CAN (`ICARUS_DIAG`, docs/12 §4) so the planner and the data logger see it.

## Sources

- UN R79: [consolidated text Rev. 3 Amend. 2](https://www.marklines.com/statics/unece/pdf_201901/R079r3am2e.pdf); GRVA documents [Supplement 2 to the 02 series](https://globalautoregs.com/modifications/1786), [amendments to the 03/04 series](https://globalautoregs.com/documents/30639); [ESV 2017 hands-off detection paper](https://www-nrd.nhtsa.dot.gov/pdf/ESV/Proceedings/25/25ESV-000202.pdf)
- Eriksson & Stanton, [Rolling out the red (and green) carpet](https://eprints.soton.ac.uk/428188/1/ErikssonEtAl_RollingOutTheCarpet_unmarked_1_.pdf); TU Delft repository: [take-over review](https://repository.tudelft.nl/file/File_e596e351-4e68-4225-aa3b-8fa934146af8?preview=1); [MDPI 2023 take-over study](https://mdpi.com/1660-4601/20/4/3069); [TUM thesis](https://mediatum.ub.tum.de/doc/1535156/1535156.pdf); [Visual Expert on take-over time](https://www.visualexpert.com/Resources/takeovertime.html)
