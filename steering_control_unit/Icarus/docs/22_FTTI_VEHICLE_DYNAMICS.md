# 22: FTTI from vehicle dynamics: how fast a stuck overlay moves the car

Desk research and a hand calculation, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: it bears directly on the FTTI (docs/02 SG1, placeholder 100 ms) and on what limits Δmax.** No design value is changed.

## 1. Method

The literature derives FTTI by fault injection in simulation: inject the fault, measure lateral error against a limit, and take the time to reach it (Chalmers lateral-control studies, refs below). No source ties a stuck *torque* directly to a time-to-lane-exit, so this doc does the simplest version by hand with the Insight numbers from docs/20:

- Wheelbase L = 2.4 m, steering ratio N = 16.4.
- Understeer gradient **2°/g, assumed** (typical small front-drive car; not an Insight figure).
- Steady-state road-wheel angle for lateral acceleration a_y at speed v: δ = L·a_y/v² + K_us·a_y; handwheel angle = N·δ.
- Lateral offset under a constant a_y: y = ½·a_y·t². A second case adds a 0.25 s first-order lag for yaw and lateral build-up (assumed).
- Margin: 0.3 m (half the spare width inside a lane, docs/02).

## 2. Results

**Handwheel angle that produces 1 m/s² of lateral acceleration**

| Speed | 30 mph | 45 mph | 60 mph | 75 mph |
|---|---|---|---|---|
| Handwheel | 15.9° | 8.9° | 6.5° | 5.4° |

**Time to move sideways, for a step of lateral acceleration**

| a_y | To 0.3 m (step) | To 0.3 m (0.25 s lag) | To 1 m (step) | Offset after 120 ms (20 ms Icarus reaction + 100 ms FTTI) |
|---|---|---|---|---|
| 0.5 m/s² | 1.10 s | — | 2.0 s | 0.4 cm |
| 1 m/s² | 0.77 s | 0.98 s | 1.41 s | 0.7 cm |
| 3 m/s² | 0.45 s | 0.63 s | 0.82 s | 2.2 cm |
| 5 m/s² | 0.35 s | 0.52 s | 0.63 s | 3.6 cm |

## 3. What it means

1. **Lateral offset isn't what limits the FTTI.** Even a violent 5 m/s² pull moves the car under 4 cm in the 120 ms it takes Icarus to react inside a 100 ms FTTI. By the 0.3 m criterion alone the FTTI could be about **350 ms**. The 100 ms placeholder is therefore conservative for lane position; it still matches NHTSA's EPS figure (docs/17 F8). What a shorter FTTI protects against is the **torque step the driver feels** (startle, docs/17 F3), not the drift.
2. **At speed, a few degrees of handwheel is enough to matter.** At 60–75 mph about 6° of handwheel gives 1 m/s². With hands off, how far the wheel turns under a stuck Δ depends on the EPS assist at that speed, which is unmeasured (docs/14 phase 3). So the hands-off drift case can't be computed yet, only bounded once phase 3 gives assist torque against Δ.
3. **Cross-check with other criteria:** openpilot's "1 m in no less than 0.9 s" (docs/17 F7) corresponds to roughly a_y ≤ 2.5 m/s² as a step. MoreTorque's "no 3.7 m lane exit in under 1.7 s" (docs/21 P4) is looser (about a_y ≤ 2.6 m/s² for the full lane width). Together they suggest **a stuck Δmax should not produce more than about 2 m/s² hands-off at any speed**. That is a target for the user to accept or reject, not a finding.

## 4. What still has to be measured

- Assist torque (or rack force) against Δ at road-speed VSP values (docs/14 phase 3), then a hands-off model: torque balance of assist + Δ against the self-aligning moment gives the handwheel angle, which the table above turns into a_y.
- The Insight's real understeer gradient (the 2°/g here is assumed). A coast-down cornering test or published Honda data would replace it.

## Sources

- Fault-injection derivation of FTTI for lateral control (Chalmers): [core.ac.uk 154343171](https://core.ac.uk/download/154343171.pdf), [core.ac.uk 154343158](https://core.ac.uk/download/154343158.pdf)
- Maximum lateral deviation as the controllability measure: [Springer 2024, 978-3-031-70392-8_123](https://link.springer.com/chapter/10.1007/978-3-031-70392-8_123)
- Driver perception of an unintended steering overlay depends on the vehicle path: [USPTO 10053144](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10053144)
- FTTI for EPS unintended assist (ASIL D): [SysCon 2013 record](https://manuscript.isc.ac/Inventory/49/613692.htm); JTEKT on fail-operational steering: [JTEKT Engineering Journal 1017](https://www.jtekt.co.jp/engineering-journal/assets/1017/1017_07.pdf)
- Vehicle numbers: docs/20; criteria: docs/17 F7, docs/21 P4
