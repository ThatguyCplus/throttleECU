# 25: Detecting hands on the wheel from the torque sensor alone

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). It bears on assumption A6 (hands-on driver, docs/01) and on HE8 in the HARA, where C1 rests on a hands-on driver. **It doesn't change Δmax, but a hands-on requirement changes the HARA's controllability argument, so the user should review §3.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| H1 | ESV 2017 paper (25ESV-000202) and UN R79 (as cited by JTEKT) | Lane-keeping systems must start a hands-off **warning within 15 s** of the driver letting go, and R79 requires the function to **deactivate after the driver hasn't held the wheel for more than one minute**. Torque sensors alone were judged **not robust enough** for this at standstill and on straight, smooth roads, especially at low speed |
| H2 | JTEKT Engineering Journal 1017 (2020), *Hands on/off detection based on EPS sensors* | No extra sensor: a **model-based estimate of driver torque** from the existing EPS sensors, compared against a threshold with a **transition time window** (values not in the abstract) |
| H3 | Nexteer *Hands-off detection* (software product) | Production EPS hands-off detection without a rim sensor exists as a commercial feature |
| H4 | Patents US 10029676 (Steering Solutions), US 10160484, US 12722686, US 10139298, a Korean filing | Frequency methods: hands-off torque has little content below **about 2 Hz**; split low and high bands and weight them; compare the measured steering resonance with the free (hands-off) natural frequency, which a hand's mass and damping shift; or inject a small vibration and look at the response. Road inputs (stones, potholes) are high-frequency and get filtered out |
| H5 | Related-art patent US 10286951 | The simplest method: torque below a threshold for **more than ~15 s** means hands off |
| H6 | BluePilot (openpilot fork) note | On one platform the EPS detected grip at **~0.5 N·m**, while openpilot's "steering pressed" needed **~1.0 N·m**. Single fork, single car |

## 2. What Icarus could do (options, not requirements)

- **Icarus already reads the raw sensor on both channels** (RAW3/RAW6 into CH-A and CH-B), so a torque-only hands-on monitor is firmware, not hardware.
- **Simplest robust version (H5 + H1):** sensor-side driver torque magnitude below a small threshold (~0.3–0.5 N·m after the zero reference, docs/14 R3) for 15 s → warn on the indicator and CAN; 60 s → ramp out and stay disengaged until hands are back. Thresholds need the volts per N·m (gate G1); at the docs/20 estimate, 0.5 N·m ≈ 65–80 mV, above the 25 mV rest band.
- **Better on straight roads (H4):** add the low-frequency (< 2 Hz) energy or resonance check. Icarus samples at 1 kHz, enough for either.
- **Interaction with the overlay:** while Icarus is engaged, the sensor-side signal still shows only the driver's own torque (the overlay goes to the EPS side), so a hands-on monitor isn't fooled by the overlay. That is an advantage of interception over motor-side control.
- **Limit (H1):** torque-only detection is weak at low speed and on smooth straight roads. The HARA's C1 for HE8 should not rest on it alone; it can support the driver-monitoring requirement, not replace it.

## 3. For the user's review

Assumption A6 ("hands-on, SAE level 2") has no mechanism behind it yet. Options: (a) add a hands-on monitor requirement (FSR, ASIL B per HE8) using §2's simple version; (b) keep A6 as an operating rule only. Option (a) costs firmware only.

## Sources

- ESV 2017, *Hands off detection requirements for UN R79 regulated lane keeping assist systems*: [NHTSA ESV PDF](https://www-nrd.nhtsa.dot.gov/pdf/ESV/Proceedings/25/25ESV-000202.pdf), [TRID record](https://trid.trb.org/View/1493727)
- JTEKT, [Hands on/off detection based on EPS sensors](https://www.jtekt.co.jp/e/engineering-journal/1017/1017-06.html)
- Nexteer, [Hands-off detection](https://www.nexteer.com/software/hands-off-detection/)
- Patents: [US 10029676](https://patents.google.com/patent/US10029676), [US 10160484](https://patents.google.com/patent/US10160484), [US 12722686](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12722686), [US 10139298](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10139298), [US 12384380](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12384380), [US 10286951](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10286951)
- BluePilot note: [pull request 155](https://ithub.global.ssl.fastly.net/BluePilotDev/bluepilot/pull/155)
