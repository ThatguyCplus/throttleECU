# 38: Legal and regulatory position of an aftermarket steering interceptor (US, informational)

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Informational only, not legal advice.** Doesn't affect Δmax or the FTTI. docs/01 §5 already limits Icarus to private ground and leaves public-road use to the owner and local law.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| G1 | 49 U.S.C. § 30122 (Cornell LII, GovInfo) | Manufacturers, distributors, dealers, rental companies and **motor vehicle repair businesses** may not knowingly make inoperative any part of a device or element installed to comply with a federal motor vehicle safety standard. The statute names businesses, not owners modifying their own car (a plain reading; not a legal opinion) |
| G2 | 49 CFR Part 595 | The make-inoperative exemptions cover modifications for people with disabilities; nothing for driver-assistance equipment |
| G3 | NHTSA interpretation letter (rear-camera blocking product, via the interpretation file) | NHTSA points to **state authority** over vehicle use: "check with State officials about whether state law permits the modification" |
| G4 | NHTSA special order to comma.ai, October 2016 (TechCrunch, Engadget, Electrek, The Robot Report) | A **$999 aftermarket steering kit** drew a special order with **15 questions** on how it worked and was tested, answers under oath, fines up to **$21,000 per day**. comma.ai **cancelled the product** rather than answer, and later released openpilot as open source |
| G5 | NHTSA PE26007 (2026) | NHTSA opened a **preliminary evaluation of comma.ai's current products after five crashes** involving openpilot |

## 2. What this means for Icarus

- **A one-off device on the owner's own car, used on private ground**, sits outside the business-focused § 30122 duty and outside equipment-maker obligations, as long as nothing is sold, installed for others, or driven on public roads. That's the scope docs/01 §5 already sets.
- **Selling, giving away or installing Icarus for someone else changes the picture** (G4, G5): NHTSA treats aftermarket steering kits as motor-vehicle equipment and asks for safety evidence. The ISO 26262 work products here would be the start of that evidence, not a substitute for it.
- **Insurance:** no source found on disclosure duties; a modified steering system on a car that's driven on public roads would normally need to be declared to the insurer. Ask the insurer directly.
- **The Insight's EPS is a federally regulated system** only in the sense of FMVSS; there's no FMVSS specific to power-steering assist, but modifying it touches the same § 30122 logic if a business does it.

## 3. For the user

No design change. If Icarus is ever shared or installed on another car, get legal advice first and plan for an NHTSA-style information request (G4).

## Sources

- 49 U.S.C. § 30122: [Cornell LII](https://www.law.cornell.edu/uscode/text/49/30122), [GovInfo 2023](https://govinfo.gov/content/pkg/USCODE-2023-title49/pdf/USCODE-2023-title49-subtitleVI-partA-chap301-subchapII-sec30122.pdf)
- 49 CFR Part 595: [make-inoperative exemptions](https://chanrobles.com/usa/uslaws/cfr/title49/49-6.1.2.3.58.php)
- NHTSA [interpretation file search](https://www.nhtsa.gov/es/nhtsa-interpretation-file-search?page=95)
- 2016 special order: [TechCrunch](https://techcrunch.com/2016/10/28/comma-ai-cancels-the-comma-one-following-nhtsa-letter/), [Engadget](https://www.engadget.com/2016-10-28-geohot-comma-on-self-driving-canceled.html), [Electrek](https://electrek.co/2016/10/28/george-hotz-cancels-his-tesla-autopilot-like-comma-one-after-request-from-nhtsa/), [The Robot Report](https://www.therobotreport.com/the-delicate-balance-between-brilliance-safety-and-arrogance/), [The Truth About Cars (the 15 questions)](https://www.thetruthaboutcars.com/2016/10/15-questions-caused-george-hotz-cancel-comma-ai/?print=1)
- 2026 evaluation: [NHTSA PE26007 notice](https://static.nhtsa.gov/odi/inv/2026/INOA-PE26007-17274.pdf), [TechRadar](https://techradar.com/vehicle-tech/self-driving-vehicles/commas-self-driving-car-kit-faces-federal-probe-nhtsa-links-5-crashes-to-hands-free-aftermarket-device-thats-in-over-30-000-vehicles)
