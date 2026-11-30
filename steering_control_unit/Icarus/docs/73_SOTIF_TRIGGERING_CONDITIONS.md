# 73: SOTIF (ISO 21448): hazards with nothing broken

Desk research plus reasoning on the bench data, 2026-11-19 (research loop; queue empty, no doc covered SOTIF). ISO 26262 (docs/02–07) covers **faults**. ISO 21448 covers hazards when every part works as designed but the function is **insufficient** for the situation, or is **foreseeably misused**. **§2.1 affects what Δmax means in practice and needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| S1 | ISO 21448:2022 preview (ANSI webstore); Ansys, Swift Navigation, Point One summaries | SOTIF = no unreasonable risk from **functional insufficiencies** (of the specification or of performance) and **reasonably foreseeable misuse**. Clause 7 identifies insufficiencies and their **triggering conditions**; clause 8 modifies the function; known-unsafe and unknown-unsafe scenarios are then reduced by verification and validation |
| S2 | Point One / Swift Navigation | The classic LKA example: camera **loses lane markings in snow or fog**, or positioning error steers the car out of lane. Nothing failed |
| S3 | arXiv 2407.21569 (SOTIF analysis of an MPC trajectory planner for LKA) | Works through insufficiencies and triggering conditions for an LKA planner; notes many proposed "triggering conditions" don't really qualify under the standard's definition, so the list needs care |
| S4 | arXiv 2506.10363 (quantitative residual-risk validation) | Residual risk is shown by testing scenario classes with enough exposure, not by argument alone |
| S5 | Kia LKA owner's manual; DEKRA, Smith System, Nationwide winter guidance; Bendix (trucks on ice) | Production LKA **limits or switches off** on poor markings, high speed or bad roads; electronic aids only work with **tyre grip**; the biggest risk is **over-reliance** by the driver |

## 2. Icarus-specific triggering conditions

### 2.1 The overlay's authority depends on the driver's own torque (review)

Icarus adds Δ to the sensor voltage; the EPS turns that into assist through its curve: **dead band ±0.2 V**, then a rise, and a **cliff at 0.6–0.7 V** from centre (docs/14). So the **same Δ gives very different assist** depending on where the driver already is:

- Hands light, straight road: driver torque ≈ 0, a small Δ lands in the dead band and does little.
- Driver holding a curve or crosswind (say 0.3–0.4 V of driver torque): the same Δ starts on the steep part, and a Δ of 0.3 V could reach the cliff.

Δmax is a limit on the **added voltage**, but the hazard comes from the **added assist torque** at the rack. That increment is largest when Δ adds to an existing driver torque in the same direction. Check that the Δmax argument (docs/14 R1, docs/22) uses the **steepest slope of the assist curve**, not the slope around centre. Possible functional fix: limit Δ by a function of the measured driver torque (smaller Δ when |T_driver| is near the cliff). This would sit in SW-03 / the planner, not the hardware. **User's review.**

### 2.2 Other triggering conditions (no fault)

| # | Triggering condition | Effect | Existing or possible measure |
|---|---|---|---|
| T1 | Planner misperception: faded, snow-covered or false lane lines, sun glare (S2) | A **valid, well-formed** command steering the wrong way, within Δmax | Bounded by Δmax and override (same as a fault); planner confidence gate; disengage when lane confidence is low |
| T2 | Low friction (ice, snow, wet leaves) (S5) | Less aligning torque, so the same assist moves the wheels **further**; the free bench rack is close to this worst case. Small slip angles can also exceed the grip available | Disengage below a temperature or on ABS/VSA activity, if those signals can be read; otherwise a driver-selected "off in winter" |
| T3 | Speed-dependent assist (docs/40) | The EPS gives most assist at low speed; the same Δ means more at parking speed | SW-02 speed window (engage only above a minimum speed) |
| T4 | Driver resting a hand lightly, mostly hands-off (S5 over-reliance; docs/55) | The driver is slow to notice a wrong command | Hands-on monitoring (docs/25), warnings (docs/35), short engagement time |
| T5 | Driver steering hard in an emergency while Δ is active | The overlay adds or subtracts at the moment of most need | Override thresholds (docs/70); ramp Δ out early as |T| rises |
| T6 | Crosswind, crowned road, towing load | Steady driver torque pushes the operating point up the assist curve (see 2.1) | Δ limit as a function of driver torque (2.1) |
| T7 | SAS frame valid but wrong (zero not learned, wheel alignment changed) | Plausibility checks that use the angle (docs/31, docs/70) give wrong results | Re-learn the SAS zero after alignment work; cross-check with yaw rate if available |

## 3. Suggested next steps (for review)

1. Add a short SOTIF section to the safety case (docs/64): specification of the intended function, the triggering conditions above, and which are accepted by design (Δmax, override).
2. Measure the assist curve's **slope against operating point** on the bench with the DAC rig (the data already shows the shape), and feed the steepest slope into the Δmax argument.
3. Decide on the engage conditions that address T2 and T3 (minimum speed, temperature or winter switch).
4. Add the T-cases as replay overlays (docs/71) where they can be simulated (T5, T6).

## Sources

- ISO, [ISO 21448:2022 preview](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+21448-2022.pdf); Ansys, [What is SOTIF](https://www.ansys.com/simulation-topics/what-is-sotif); Point One, [What is ISO 21448](https://pointonenav.com/gnss-terms/what-is-iso-21448/); [Swift Navigation](https://www.swiftnav.com/?p=22416)
- arXiv [2407.21569](https://arxiv.org/html/2407.21569v2) (SOTIF of an MPC planner), [2506.10363](https://arxiv.org/pdf/2506.10363) (residual risk), [2110.08664](https://arxiv.org/pdf/2110.08664) (critical scenarios); [27th ESV paper 000009](https://index.mirasmart.com/27esv/PDFfiles/27ESV-000009.pdf)
- Kia, [Limitations of Lane Keeping Assist](https://ownersmanual.kia.com/full_webhelp/CL4/2026/en_US/topics/t00454.html); [DEKRA](https://sustainability.dekra.com/en/electronic-safety-systems-are-no-substitute-for-careful-driving); [Smith System](https://www.smith-system.com/blog/2022-12-08-the-dangers-of-over-reliance-on-technology-in-extreme-weather); [Nationwide](https://www.nationwide.com/lc/resources/auto-insurance/articles/winter-car-safety-features); [Bendix via Fleet Maintenance](https://fleetmaintenance.com/equipment/safety-and-technology/article/21289414/bendix-commercial-vehicle-systems-winter-truck-driving-collision-mitigation-technology-on-slick-roads)
- Repo: docs/02, 14, 22, 25, 31, 35, 40, 55, 64, 70, 71
