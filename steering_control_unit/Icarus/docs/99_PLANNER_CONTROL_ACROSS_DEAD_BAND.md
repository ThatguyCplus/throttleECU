# 99: Controlling through the EPS dead band: what the planner's control law has to cope with

Research, 2026-11-20 (research loop; queue empty). The bench assist curve at 0 mph (docs/14 §2.2) is: **nothing measurable within ±0.20 V** of centre, a gentle rise to 0.6 V, a **cliff at 0.6–0.7 V**, saturation beyond. Every doc so far treats Δ as a limit. None asks how a **planner** steers through a plant like that, or what its control law does to the safety goals (SG5 oscillation, docs/74). **The dead band, the hardware Δmax and the cliff together define a narrow usable window; how Δmax sits in it is the user's decision.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| Z1 | Purdue (Yao), *sandwiched dead-band* systems (IMECE04) | **Inverse dead-band compensation** is exact only at low bandwidth. Past a bandwidth threshold, actuator dynamics make the compensation inexact and a **limit cycle** appears; describing functions predict when |
| Z2 | arXiv 2607.28142 (data-driven dead-zone compensation, 2026); NTU smooth dead-zone inverse (IEEE TAC 2006); HKU dead-zone paper | The exact inverse is **discontinuous** and causes **chattering**; **smooth inverses** and adaptive laws avoid it, at the cost of ultimately bounded rather than exact tracking |
| Z3 | arXiv 2310.07675 (sliding mode, hydraulic actuator); arXiv 2206.00276 (adaptive fuzzy dead-zone) | Feedforward dead-zone compensation **raised chattering near zero crossings**; a low-pass filter was added. Alternative: treat the dead zone as gain plus a bounded disturbance and don't invert it |
| Z4 | MDPI Electronics 11(9):1337 (EPS dead zone); Clemson rack-force estimation | In EPS the dead zone comes from **stiction and backlash**; friction depends on load (LuGre model); disturbance observers plus feedforward friction compensation are used |
| Z5 | USPTO 10654479 (lane-deviation prevention) | When the **driver also steers**, their torque already covers part of the friction: adding the full compensation then **over-assists** |
| Z6 | sunnypilot docs, *lateral control* (torque controller) | openpilot-style torque control has a **learned friction term** (LiveTorqueParameters; default friction 0.01, range 0–1) and jerk-based friction scaling: the open-source way to handle a dead zone |

## 2. What it means for Icarus

- **Hands off, at 0 mph**, a Δ below 0.2 V does **nothing**; the bench rig and the current hardware bound (±0.18 V, SM-05, TBD-DATA) sit **inside** the dead band. A Δmax that's useful hands-off has to reach past 0.2 V, and the cliff starts at 0.6 V: the usable window is roughly **0.2–0.6 V** at 0 mph (docs/14 §3 "enough to steer"; docs/53 CR-02; docs/73 steepest slope). The window at road speed is still to be measured (docs/40, phase 3).
- **A naive inverse** (command ±0.2 V the moment any correction is wanted) turns every sign change of the lateral error into a **0.4 V step** in Δ: exactly the chattering and limit cycling Z1–Z3 describe, and an SG5 / HE9 risk (wheel shake). docs/74's band limit and U8's slew would smooth it, but the planner shouldn't rely on them to hide a limit cycle.
- **Hands on** (docs/73, Z5): the driver's own torque already moves the operating point, so the same Δ has a different effect. A fixed friction term over-assists when the driver is helping.

## 3. Proposals for the planner (and checks Icarus enforces)

1. **No discontinuous inverse:** use a smooth dead-band compensation (Z2) or a learned friction term (Z6) that ramps in, with a **hysteresis band around zero error** so small errors don't flip Δ's sign.
2. **Low loop bandwidth:** keep the lateral loop well below the EPS resonance and inside docs/74's 3–5 Hz limit; Z1 says the limit cycle appears as bandwidth rises.
3. **Use the measured driver torque** (SW-03's estimate) to reduce the compensation when the driver is already steering (Z5, docs/73).
4. **Icarus-side checks** (independent of the planner): the docs/74 W4 **oscillation monitor** (Δ sign reversals or 5–20 Hz energy) and the U8 slew stay as the guard against a planner that limit-cycles anyway.
5. **Test before driving:** run the planner in closed loop against a model of the measured curve (dead band, slope, cliff) in the replay harness (docs/71) and look for limit cycles; then on the bench with the DAC rig inside its bound.
6. **For the user's review:** where Δmax sits in the 0.2–0.6 V window decides whether hands-off steering works at all at low speed. That's the same decision as docs/53 CR-02, docs/73 and docs/78, now with the control consequence spelled out.

## Sources

- Dead-zone control: [Purdue IMECE04 (Yao)](https://engineering.purdue.edu/~byao/Papers/IMECE04_EH60946.pdf), [NTU smooth dead-zone inverse](https://personal.ntu.edu.sg/ecywen/IEEE/deadzone.pdf), [arXiv 2607.28142](https://arxiv.org/pdf/2607.28142), [arXiv 2206.00276](https://arxiv.org/pdf/2206.00276), [arXiv 2310.07675](https://arxiv.org/pdf/2310.07675), [arXiv 2312.06304](https://arxiv.org/pdf/2312.06304), [HKU](https://hub.hku.hk/bitstream/10722/46647/1/41230.pdf), [sandwiched dead-band characterisation](https://typeset.io/pdf/characterization-and-attenuation-of-sandwiched-deadband-5exa3roe9f.pdf)
- Steering: [MDPI Electronics 11(9):1337](https://mdpi.com/2079-9292/11/9/1337), [Clemson rack-force estimation](https://cecas.clemson.edu/ayalew/Papers/Vehicle%20Systems%20Dynamics%20and%20Control/Papers/Rack%20Force%20Estimation%20for%20Electric%20Power%20Steering/asme2e.pdf), [USPTO 10654479](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10654479), [USPTO 8738229](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8738229), [USPTO 6718241](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6718241); sunnypilot, [lateral control](https://mintlify.com/sunnypilot/sunnypilot/advanced/lateral-control)
- Repo: docs/14 §2.2 and §3, 40, 53, 71, 73, 74, 78; SM-05
