# 40: How EPS assist usually changes with speed (no Insight data found)

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: it predicts the shape of the docs/14 phase 3 result, which decides Δmax at speed and whether the speed stage returns.** No Insight- or Showa-specific map was found; this is the general pattern from patents and Honda's own EPS papers.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| V1 | EPS assist-map patents (USPTO 8897967, 6401019, 7966114, 8626394, 10093344) | Standard structure: a base assist map of **assist torque against steering torque**, chosen or scaled by **vehicle speed**: a steep curve at low speed, a shallow one at high speed. Some use a speed-dependent gain on one curve instead. Several keep a separate **"malfunction" map** used after a fault |
| V2 | Automotive IQ, *EPS increases driver comfort* | The low-speed parking assist **must be reduced at speed** to stop the driver over-steering |
| V3 | Honda R&D Technical Review vol. 3 (1991), Honda's original EPS paper | Honda's first EPS was developed for vehicles of **450–1,000 kg** (the Insight is ~845 kg), compared against hydraulic steering. Full text not read (Japanese PDF) |
| V4 | Honda R&D Technical Review vol. 14-2 (2002), F-1 EPS | Honda's own EPS practice included a hard **cap on assist torque** (23 N·m in the F-1 unit). Race car, not a production map |
| V5 | EPS manual (docs/18) | The Insight EPS takes VSP and NEP, so it is speed-sensitive; the manual gives no map |

## 2. Prediction for docs/14 phase 3 (to be tested, not assumed)

- **Assist gain falls with speed** (V1, V2). The 0 mph curve measured on 2026-11-15 is then the **highest-gain** case: at road speed the same Δ buys **less** assist.
- **The dead band probably stays or widens** at speed (common practice for on-centre stability), which helps: a Δmax just past the 0 mph dead band may sit inside it at speed.
- **But less assist doesn't mean less lateral effect.** docs/22 showed the handwheel sensitivity grows sharply with speed (6° gives 1 m/s² at 60–75 mph vs 16° at 30 mph). The two trends work against each other, so **the hands-off check (docs/26) must be done at several speeds**, not just at 0 and the highest.
- **The "malfunction map" (V1)** is a reminder that some EPS units switch to a fixed degraded assist after a fault rather than stopping; the Insight manual says it **stops** assist on any detected fault (docs/18 V2), so that case doesn't apply here.

## 3. For the user's review

This supports keeping the docs/11 decision to drop the hardware speed stage **open** until phase 3 measures assist against Δ at 0, 10, 20, 30, 45, 60 and 75 mph (docs/14 §4). If the gain at speed falls as predicted and the dead band holds, a single Δmax may serve all speeds; if the dead band shrinks at speed, the speed stage or a speed-scheduled Δmax comes back.

## Sources

- Patents: [US 8897967](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8897967), [US 6401019](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6401019), [US 7966114](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7966114), [US 8626394](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8626394), [US 10093344](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10093344), [US 7406375](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7406375)
- Automotive IQ, [Electric power steering increases driver comfort](https://www.automotive-iq.com/chassis-systems/articles/electric-power-steering-increases-driver-comfort)
- Honda R&D Technical Review: [vol. 3 EPS (Japanese)](https://global.honda/jp/technical-review/PDF/003/003_58.pdf), [vol. 14-2 F-1 EPS](https://global.honda/en/technical-review/PDF/014-2/014-2_45e.pdf), [paper page](https://global.honda/en/technical-review/papers/10003464/)
- PistonHeads, [What is electric power steering](https://www.pistonheads.com/news/general-pistonheads/what-is-electric-power-steering-ph-explains/38138)
