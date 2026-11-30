# 18: What the Insight EPS does when the speed signal (VSP) is lost

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: it bears on the hands-off check for Δmax in docs/17 §3 and on cutting the speed stage (docs/11 §4.1).**

## 1. What the service manual says

Source: Honda Insight 2000–06 service manual, *Electrical Power Steering (EPS)*, local copy `Desktop/Honda-Insight-2000-2006/electrical_power_steering.pdf` (same file as the [doppelhub manual repo](https://github.com/doppelhub/Insight-Service-Manual)).

| # | Finding | Page |
|---|---|---|
| V1 | **DTC 22 has two set conditions:** "a problem with the average vehicle speed and engine speed", and "**excessive change of the vehicle speed sensor (VSS) signal**" | p. 12, DTC table |
| V2 | On any detected fault the control unit "turns on the EPS indicator, memorizes the DTC, **stops power assist** and manual steering operation begins" | p. 4 |
| V3 | DTC 22 is self-clearing: the indicator goes off when the system returns to normal (unlike 11/15/16/17/18/67) | p. 4 |
| V4 | The plausibility condition behind "average vehicle speed and engine speed": ≥ 2,000 rpm with ≤ 1 mph for **6 minutes**, or ≤ 280 rpm with ≥ 6.2 mph for 3 s | p. 3, p. 30 |
| V5 | DTC 23 (engine speed) is the only code with a stated fallback: assist returns to normal once vehicle speed is ≥ 1 mph | p. 4 |

## 2. What that implies (inference, not tested)

- **Sudden VSP loss at road speed** (wire breaks, sensor dies): the speed signal jumps from, say, 60 mph to 0. That is an "excessive change" (V1), so the most likely result is **DTC 22, lamp on, assist off** (V2), not a fall-back to parking-level assist. Manual steering means a stuck Icarus overlay would then do **nothing** at all, because the EPS ignores the torque sensor with assist stopped.
- **The dangerous window is before DTC 22 sets**, or a slow decay that doesn't count as an "excessive change". If the EPS ever sees 0 mph while moving without setting DTC 22, it would apply parking-level assist. The 6-minute plausibility timer (V4) is far too slow to protect against that.
- The manual gives **no number** for "excessive change" (mph per second, or how many missed pulses) and no assist curve versus speed.

## 3. What this changes, pending the user's review

- docs/17 §3 said to run the hands-off check "at the VSP-lost assist gain if the EPS falls back". On this reading the EPS doesn't fall back, it shuts assist off: that is the **safe** direction for Icarus. It still needs the bench test, because a slow decay or a single missed pulse may behave differently.
- docs/11 §4.1 cut the speed stage on the basis that "the EPS reduces assist with speed". That's still unproven; this adds that losing the speed signal most likely ends assist rather than raising it.

## 4. Bench test to settle it (docs/14 phase 3)

With NEP at 880 rpm, VSP at 60 mph equivalent (about 74 Hz, scale unverified) and a fixed 0.2 V in-phase offset:
1. Stop VSP instantly. Record lamp (B13), motor current proxy and whether DTC 22 sets, and how fast.
2. Ramp VSP down from 60 to 0 mph over 1 s, 5 s and 30 s. Find the slowest ramp that **doesn't** set DTC 22, and the assist at 0 mph in that case.
3. Drop single pulses at 60 mph (1, 2, 5 in a row): does one glitch set DTC 22?

## Sources

- Honda, *2000–06 Insight Electrical Power Steering* (service manual section), pp. 3, 4, 12, 30, local copy above; same content at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf)
- Other Honda EPS manuals agree DTC 22 is the speed-signal code and list its tachometer-first troubleshooting: [Jazz DTC 22/23](https://hondziarze.duckdns.org/jazz/A00/HTML/K0/SAA2EK0K72200081220FAAT00.HTML), [Civic DTC 22](https://www.manualslib.com/manual/813630/Honda-Civic.html?page=524)
