# 101: Real Insight vehicle parameters for the FTTI model, and how to measure the missing one

Research, 2026-11-20 (research loop; queue empty). docs/22's lateral-drift FTTI model uses wheelbase 2.4 m and steering ratio 16.4, and **assumes** an understeer gradient of 2°/g (its §4 asks for the real figure). This doc checks the published Insight numbers and sets out a measurement for the gradient. **The FTTI estimate depends on these values: user's review.** No design value changed.

## 1. Published figures (1st-gen Insight, 2000–06)

| Parameter | Value | Source | Agrees with docs/22? |
|---|---|---|---|
| Overall steering ratio | **16.4 : 1** (some sites round to 16) | Autobytel; Cars.com | Yes |
| Turns lock to lock | **3.32** (≈ ±598° at the wheel; some sites round to 3) | Autobytel; Cars.com | New |
| Mean road-wheel angle at lock | 598° / 16.4 ≈ **±36°** | derived | New |
| Turning circle, curb to curb | **31.4 ft (9.6 m)** | Edmunds; Honda 2001 spec chart | New |
| Wheelbase | 2.40 m (94.5 in) | Honda spec chart; Edmunds | Yes |
| Curb weight | **1,847–1,887 lb (838–856 kg)**: M/T vs CVT and A/C versions | Honda 2001 spec chart; Autotk; Edmunds; KBB; Autobytel | New |
| Tyres | **P165/65R14**, low rolling resistance, all-season | Autotk | New |
| Weight distribution, CG height | **Not found** in public spec sheets; an NHTSA vehicle-database report may carry inertial data (not opened) | — | Gap |
| Understeer gradient, skidpad g | **Not found** for the 1st gen (search results were for the 2010 car, about 0.79 g, a different vehicle) | — | Gap |

The narrow, low-rolling-resistance 165/65R14 tyres suggest **low cornering stiffness**, so the real gradient may well be **higher** than 2°/g. A higher understeer gradient means a given steering error produces **less** lateral acceleration at speed, which lengthens docs/22's drift time. That's favourable, but it has to be measured, not assumed.

## 2. Measuring the understeer gradient (proposal)

ISO 4138 (*steady-state circular driving*, 2021 edition) defines three open-loop methods. **Method 1, constant radius with increasing speed** fits Icarus's instruments:

1. An empty, flat paved area; mark a circle of known radius (e.g. 30 m).
2. Drive it at slowly rising speeds, holding each for a few seconds. Log the **SAS angle** (docs/100, with its zero and sign checked), **speed** (VSP), and **lateral acceleration** (a phone IMU or GNSS fixed to the body, or the logger if it gets an IMU).
3. Road-wheel angle δ = SAS / 16.4. The understeer gradient K is the slope of δ against lateral acceleration, after subtracting the Ackermann angle L/R: K = dδ/da_y.
4. Stay well below the grip limit (e.g. ≤ 0.4 g), both directions, two runs each. Pass-through only; Icarus not engaged.

Use K in docs/22 instead of 2°/g and re-run the FTTI drift estimate. Record the tyre make and pressures with the result, since both change K.

## 3. Other uses

- **docs/97 angle window:** the lock is at about ±600° of wheel angle; a lane-keeping window of, say, ±90° of wheel angle (≈ ±5.5° road wheel) is far from it.
- **docs/63 rim radius** and **docs/51 V per N·m** complete the parameter set: rim radius, ratio, K and mass are all the model needs.

## Sources

- Specs: [Autobytel 2000 Insight](https://autobytel.com/honda/insight/2000), [Autobytel 2001](https://autobytel.com/honda/insight/2001), [Cars.com 2001](https://www.cars.com/research/honda-insight-2001/specs/12886), [Cars.com 2002](https://www.cars.com/research/honda-insight-2002/specs/11019/), [Cars.com 2003](https://www.cars.com/research/honda-insight-2003/specs/102805), [Edmunds 2000](https://www.edmunds.com/honda/insight/2000/features-specs), [Edmunds 2001](https://www.edmunds.com/honda/insight/2001/features-specs), [Honda 2001 Insight specifications](https://hondanews.com/en-US/releases/release-01826e314fcb7fe314b204004c34c892-2001-honda-insight-specifications), [Autotk 2000](https://www.autotk.com/honda/insight/2000/), [KBB 2000](https://www.kbb.com/honda/insight/2000/specs), [Parkers](https://parkers.co.uk/honda/insight/coupe-2000/10i-hybrid-electric-3d/specs), [auto-data.net](https://www.auto-data.net/en/honda-insight-1.0-i-12v-76hp-12361), [iSeeCars](https://www.iseecars.com/car/2000-honda-insight-specs), [2000 Insight brochure (xr793)](https://xr793.com/wp-content/uploads/2017/06/2000-Honda-Insight.pdf); (Cararac lists AWD and 16-inch tyres, clearly wrong, not used)
- Handling data gap: [NHTSA vehicle-database report v03558](https://nrd-static.nhtsa.dot.gov/reports/vehdb/v00000/v03500/v03558R001.pdf) (not opened); [PriusChat, 2010 Insight skidpad](https://priuschat.com/goto/post?id=801323) (2nd gen); [Wikipedia, Honda Insight](https://en.wikipedia.org/wiki/Honda_Insight)
- ISO 4138: [ISO 4138:2021 (iTeh)](https://standards.iteh.ai/catalog/standards/iso/d98b7944-45f2-477d-80f3-cba545998a68/iso-4138-2021), [ISO committee page](https://committee.iso.org/standard/81710.html), [2021 preview](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+4138-2021.pdf), [2012 preview](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+4138-2012.pdf), [2004 (iTeh)](https://standards.iteh.ai/catalog/standards/iso/68b8a132-c992-4569-ad8c-2ae6efdaa55b/iso-4138-2004), [DIN contents](https://www.din.de/de/mitwirken/normenausschuesse/naautomobil/veroeffentlichungen/wdc-beuth:din21:346142295/toc-3302517/download)
- Repo: docs/22, 51, 63, 97, 100
