# 26: Self-aligning torque and the hands-off response to a stuck overlay

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: it sets out how to compute the hands-off lateral acceleration for a stuck Δmax (docs/22 target ≤ ~2 m/s²), which bounds Δmax.** No published typical values were found, so the result is a method and a measurement plan.

## 1. What the literature gives

| # | Source | Finding |
|---|---|---|
| A1 | Norman, SAE 840069 (1984), *Objective evaluation of on-center handling*; ISO 13674-1/-2 (weave test) | The standard measure is the **on-centre steering-torque gradient** (N·m per g, usually taken at 0.1 g) plus the torque at 0 g (friction dead band), from a low-frequency sinusoidal steer at highway speed. **No typical numbers were readable in the sources found** (paywalled) |
| A2 | Steering-feel thesis (Scribd copy), patents US 11142243, US 9102355 | Self-aligning torque rises about linearly with lateral tyre force at small slip angles, then flattens. Mass and steering ratio dominate the torque without assist. Lateral acceleration is the key parameter for steering feel at speed |
| A3 | DTIC ADA626807 (US Army test procedure) | Measures steering-wheel torque against lateral acceleration below 0.2 g with a strain-gauged wheel, 1 % uncertainty: the method a bench-free car test would follow |

## 2. The hands-off balance (derivation, for review)

With the driver's hands off, nothing holds the top of the column, so in steady state the **real torsion-bar torque is about zero** (only wheel inertia and friction). The EPS therefore sees only the overlay, Δ, as "driver torque", and applies its assist torque A(Δ, v) at the rack. The car turns until the tyres' self-aligning moment balances it:

  A(Δ, v) ≈ G_SAT(v) × a_y

where G_SAT is the aligning gradient referred to the column (N·m per m/s²). So

  **a_y, hands-off ≈ A(Δmax, v) / G_SAT(v)**

- Hands-on, the driver cancels Δ with −Δ and the overlay does nothing (docs/17 §1). Hands-off, what matters is how much **assist** Δmax buys, not Δmax itself.
- At 0 mph the bench showed A is ~0 inside ±0.2 V; if the curve at speed has the same dead band, a Δmax inside it gives a hands-off a_y of about zero. That is a strong argument for keeping Δmax near the dead band at speed, **once phase 3 shows the curve at speed.**

## 3. What to measure (both are now known gaps)

1. **A(Δ, v):** assist motor current (clamp probe) against an in-phase offset at road-speed VSP (docs/14 phase 3), converted to N·m at the column with the motor's torque constant and the gear ratio (or simply calibrated against the spring scale at 0 mph).
2. **G_SAT(v):** on the car, gentle steady curves at 30, 45 and 60 mph on private ground, logging the torque sensor (in N·m after gate G1) and lateral acceleration (a phone accelerometer is enough), **with assist disabled** (pull the EPS fuse: manual steering, so the sensor reads the full aligning torque). The slope is G_SAT. Low a_y only (≤ 0.2 g).

Then a_y(Δmax) at each speed compares directly with the docs/22 target.

## Sources

- Norman, [SAE 840069](https://saemobilus.sae.org/papers/objective-evaluation-center-handling-performance-840069) ([TRID](https://trid.trb.org/View/211291)); [SAE 2008-01-0502](https://saemobilus.sae.org/papers/centre-steering-wheel-torque-characteristics-steady-state-cornering-2008-01-0502); [SAE 1999-01-3765](https://saemobilus.sae.org/content/1999-01-3765)
- ISO weave test: [ISO 13674-1:2023](https://genorma.com/en/standards/iso-13674-1-2023), [ISO 13674-2:2016](https://iteh.es/catalog/standards/iso/2a44b007-3cef-4b2d-a70a-cd7438292347/iso-13674-2-2016), [ISO/DIS 23985](https://standardsdevelopment.elot.gr/drafts/13853)
- [Exploration of Steering Feel (thesis)](https://www.scribd.com/document/616544102/Exploration-of-Steering-Feel); [FISITA F2008-12-158](https://go.fisita.com/store/papers/FISITA2008/F2008-12-158)
- Patents: [US 11142243](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11142243), [US 9102355](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9102355)
- [DTIC ADA626807](https://apps.dtic.mil/sti/pdfs/ADA626807.pdf)
