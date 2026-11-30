# 45: What production and openpilot lane-keeping limits look like

Desk research, 2026-11-19 (research loop; item 2 of `RESEARCH_QUEUE.md`, taken ahead of item 1 because it anchors Δmax). **Needs the user's review: these are real-world anchors for Δmax, the slew limit and the hands-off criterion.** No design value changed.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| P1 | openpilot `docs/SAFETY.md` | Requirement: "The vehicle must not alter its trajectory too quickly for the driver to safely react." Limits follow **ISO 11270 and ISO 15622**, which "translate to **0.9 seconds of maximum actuation to achieve a 1 m lateral deviation**". Driver can override at any time by steering, braking or accelerating |
| P2 | ISO 11270:2014 (LKAS), via a third-party summary | Example limits **LKAS lateral acceleration ≤ 3 m/s², lateral jerk ≤ 5 m/s³** (the summary prints the jerk unit wrongly; standard text not read) |
| P3 | openpilot Toyota `values.py` (docs.comma.ai) | Torque command capped at **1500 units**; must not exceed the EPS's measured motor torque by more than **350 units** (`STEER_ERROR_MAX`); rise **15 units per frame (100 Hz)** = **1.0 s from zero to peak**, fall 25 per frame (must stay under 45 or the RAV4 faults). Toyota's EPS also rate-limits internally (~1500 units/s). **Units aren't N·m** and no conversion was found |
| P4 | openpilot / panda safety model (third-party copy, docs/21 P5) | Same structure for other brands: an absolute cap, a cap relative to measured EPS torque, rise and fall limits; ramp ≥ 1.5 s in the copy reviewed |
| P5 | openpilot Honda notes | While engaged, Honda's steering, gas and brake commands are held to the **same limits as the stock Honda system** (Honda's LKAS command is already torque-limited by the EPS) |

## 2. What this means for Icarus

- **Three independent anchors now agree on the hands-off criterion:** openpilot's 0.9 s per metre (P1), MoreTorque's 3.7 m lane in ≥ 1.7 s (docs/21), and the ISO 11270 example of ≤ 3 m/s² with ≤ 5 m/s³ jerk (P2). docs/22's proposed **≤ ~2 m/s² hands-off for a stuck Δmax** is a little stricter than all three, which is right for a *fault* (they bound normal operation).
- **Rise time:** production-grade practice ramps to full command in **1.0–1.5 s** (P3, P4). Icarus's hardware RC (τ ≈ 10 ms, SM-07) is a stuck-path bound, not the normal slew; the **firmware** slew should follow the 1.0–1.5 s precedent, and the jerk example (P2) gives a second check once a_y per volt is known.
- **"Relative to measured torque" (P3):** openpilot caps the command relative to what the EPS motor is actually doing. Icarus can't read the Insight EPS's motor torque (no CAN), but it could read motor current with a clamp-on sensor; that's a possible future monitor, not needed now.
- **No N·m anchor:** the production caps are in internal units, so they don't give a Δmax in N·m. docs/17's ≤ ~3 N·m (from driver studies) remains the torque anchor.

## 3. For the user's review

- Adopt **≥ 1 s from zero to Δmax** as the firmware slew limit (FSR-05's software part), with the RC as the hardware backstop.
- Record **ISO 11270's 3 m/s² / 5 m/s³** as the normal-operation envelope next to docs/22's ≤ 2 m/s² stuck-fault target.

## Sources

- openpilot, [SAFETY.md](https://raw.githubusercontent.com/commaai/openpilot/master/docs/SAFETY.md), [safety concepts](https://docs.comma.ai/concepts/safety/)
- openpilot Toyota, [values.py](https://docs.comma.ai/_modules/selfdrive/car/toyota/values.html); [opendbc README](https://cdn.jsdelivr.net/gh/commaai/opendbc@master/README.md)
- Third-party SAFETY.md copy: [raspberry-pilot](https://github.com/jp12AI/raspberry-pilot/blob/resonant-rails/SAFETY.md)
- ISO 11270:2014: [iTeh catalogue](https://standards.iteh.ai/catalog/standards/iso/808a3e9d-fc87-4892-85d1-6087e2ee3370/iso-11270-2014); summary of example limits: [criticality-metrics, lateral jerk](https://criticality-metrics.readthedocs.io/en/latest/_sources/jerk-scale/LatJ.rst.txt)
