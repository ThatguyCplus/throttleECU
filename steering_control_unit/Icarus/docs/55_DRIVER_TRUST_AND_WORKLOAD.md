# 55: Driver workload and trust with a weak guidance torque

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on A6 (hands-on driver), the hands-on monitor (docs/25) and how strong Icarus's normal command should be. **Doesn't set Δmax**, but one point (H3) argues for keeping normal operation below Δmax; for the user's review.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| H1 | Adaptive haptic guidance simulator study (arXiv 2009.04100, 10 subjects) | Guidance whose authority **decreases** as the driver takes over lowered workload and lane-departure risk compared with manual driving **and** with fixed-authority guidance |
| H2 | Workload-adaptive shared control (Nature Communications Engineering 2022) | Adapting authority to the driver's workload gave lower workload, **higher trust**, better lane keeping and less control effort |
| H3 | Human Factors study on continuous vs bandwidth guidance (as summarised in the TUM thesis and arXiv 2004.00167) | **Continuous** guidance performs better and is preferred, but at the cost of **after-effects** and **driver-automation conflict** (large driver torques against the guidance) |
| H4 | ESV 2023 (27ESV-000296) and complacency literature | **Complacency** builds when trust grows beyond what the system justifies; drivers commonly over-trust automation and fail to take over in time |
| H5 | Fatigue study (same body of work) | With a fatigued, low-attention driver, haptic guidance **reduces** lane-departure risk |
| H6 | (gap) | No long-duration study tying a specific guidance torque to trust, complacency and fatigue together was found |

## 2. What this means for Icarus

- **The design that research favours is the one docs/21 suggested:** authority that **drops as the driver's own torque rises** (H1, H2), not a fixed command that the driver has to fight (H3's conflict). Icarus's hard override (SW-03) is the backstop; a smooth reduction before it is the comfort and trust feature.
- **Weak guidance is double-edged:** it lowers workload and helps a tired driver (H5) but invites over-trust (H4), the pattern behind the openpilot probe (docs/39). That reinforces the hands-on monitor (docs/25) as a requirement rather than a rule.
- **Normal command vs Δmax (H3), for the user's review:** Δmax is a fault bound. Day-to-day guidance should sit well below it, so the driver rarely has to push hard against the overlay, which is where conflict and after-effects come from. A planner limit of, say, half of Δmax in normal operation would keep that margin. That's a planner-side setting, not a hardware change.

## Sources

- [arXiv 2009.04100: adaptive authority haptic guidance](https://arxiv.org/pdf/2009.04100)
- [Nature Communications Engineering 2022, workload-adaptive shared control](https://www.nature.com/articles/s44172-022-00051-2.pdf)
- [arXiv 2004.00167](https://arxiv.org/pdf/2004.00167.pdf); [TUM thesis](https://mediatum.ub.tum.de/doc/1308026/document.pdf)
- [ESV 2023, 27ESV-000296](https://index.mirasmart.com/27esv/PDFfiles/27ESV-000296.pdf)
- [IET Intelligent Transport Systems 2022](https://doaj.org/article/9fef46bac93844319b5f1b0ba80aaffd); [Springer Nature community: multi-level collaborative steering](https://communities.springernature.com/posts/haptics-based-multi-level-collaborative-steering-control-for-automated-driving); [Springer 2021 shared control paper](https://springerlink.bibliotecabuap.elogim.com/content/pdf/10.1007/s42454-021-00030-6.pdf)
