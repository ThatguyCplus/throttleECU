# 92: Road disturbance torque (kickback, potholes, ruts) and Icarus's checks

Desk research, 2026-11-20 (research loop; queue empty). The bench rack is free and smooth, so none of the bench data contains **road-induced torque**. On the road, kickback and ruts twist the torsion bar exactly like a driver's hands. This doc asks what that does to Icarus's checks. **It bears on the override thresholds (docs/70) and the operating-point argument (docs/73), not on Δmax directly: user's review of the threshold rules in §3.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| K1 | Wikipedia, *Steering kickback*; JTEKT engineering journal 1008; SAE 2007-01-3658 | Kickback is a **sharp, short wheel motion** when a front wheel hits an obstacle or bump; it travels up the column and is what EPS kickback-reduction control targets. No N·m magnitudes in the free text |
| K2 | Vehicle Service Pros, *modern EPS overview*; SAE 2009-01-0044 (rutted roads) | The column torque sensor **can't tell driver torque from road torque**; on ruts a conventional EPS adds assist to the road-induced torque, causing **pull**; the paper detects rut torque and compensates only when present |
| K3 | arXiv 2006.16319 (rack force on uneven roads); Vehicles 2023 (uni-due); SAE 2026-26-0337 (road-induced wheel vibration in EVs) | Rack force on uneven roads has broadband content; rough surfaces raise steering-wheel vibration; rack-force estimators are used to separate road from driver |
| K4 | US 9862415 (LKA apparatus with road-disturbance detection), US 6778890 (override limits corrected for continuous disturbance), US 2023/0166773 (GM: override threshold includes external disturbances), US 12233867, US 2013/0060413 (lower override torque at high speed) | Production LKA **adapts the override threshold to road disturbances** and to speed, and some add an explicit **road-disturbance detector** so a bump isn't read as the driver taking over |

## 2. Effect on each Icarus check

| Check | Effect of road torque | Verdict |
|---|---|---|
| SM-08 readback (EPS − RAW = Δ) | Road torque is in RAW and passes to EPS unchanged; it **cancels** in the difference | Unaffected |
| SDIF (VT3/VT6 offsets equal) | In phase on both lines; cancels | Unaffected |
| CH-C guard D3/D6 | Same as SM-08 | Unaffected |
| **SW-03 override, fast path** (T_on ≈ 0.10 V for 20 ms, docs/70) | A kickback is a sharp spike lasting tens of ms: it can exceed 0.10 V for 20 ms → **spurious ramp-out on potholes** | Availability, not safety (ramp-out is the safe direction); but frequent drop-outs erode trust (docs/55) |
| SW-03 override, soft path (0.06 V for 300 ms) | Ruts and crowned roads give steady torque → possible false override; or the driver holding against a rut | Availability |
| Zero learning while driving straight (docs/32) | A rut or crosswind gives a steady torque that looks like a zero shift | **Could bias the zero**: learn only when the SAS angle and its rate say "straight and steady", and cap each update (docs/77 zero limit) |
| docs/73 operating point | A steady disturbance moves the operating point up the assist curve, so the same Δ gives more assist | Covered by docs/73's steepest-slope argument |

## 3. Proposals (for the user's review)

1. **Kickback discriminator for the fast path:** require the fast-path trigger to persist **with a consistent sign** (a kickback usually rings or reverses within tens of ms; a driver's takeover doesn't), or use the SAS: a driver override comes with a steering-angle change in the same direction, a kickback often with little net angle. Keep the soft path as the fallback.
2. **Sign rule from docs/70 step 4 stays:** torque against Δ overrides at the lower threshold; that's also the direction in which a road disturbance would have Δ fight the driver.
3. **Zero-learning guard:** no zero update unless |SAS rate| is small, the angle is near straight, the speed is steady, and the torque is steady over ≥ 2 s; each update capped (docs/32, 77).
4. **Get the numbers:** V0 logging (docs/61) on a known rough road and a pothole stretch at 30–60 mph, then replay through the docs/70 detector in the harness (docs/71) to count false trips per hour. Thresholds get set from that, not from the smooth bench.

## Sources

- Kickback: [Wikipedia](https://en.wikipedia.org/wiki/Steering_kickback), [JTEKT engineering journal 1008](https://www.jtekt.co.jp/e/engineering-journal/assets/1008/1008e_05.pdf), [SAE 2007-01-3658](https://saemobilus.sae.org/papers/a-control-strategy-kickback-reduction-using-electric-power-steering-combined-chassis-control-2007-01-3658); Vehicle Service Pros, [modern EPS overview](https://vehicleservicepros.com/industry-news/article/53089691/overview-of-a-modern-electronic-power-steering-system); [SAE 2009-01-0044 (rutted roads)](https://saemobilus.sae.org/content/2009-01-0044)
- Rack force and vibration: [arXiv 2006.16319](https://ar5iv.labs.arxiv.org/html/2006.16319), [arXiv 2002.01655](https://arxiv.org/pdf/2002.01655v1), [Vehicles 2023 (uni-due)](https://duepublico2.uni-due.de/servlets/MCRFileNodeServlet/duepublico_derivate_00081580/Vehicles_2023_05-00094.pdf), [SAE 2026-26-0337](https://saemobilus.sae.org/papers/refinement-road-induced-steering-wheel-vibration-electric-vehicle-2026-26-0337), [CORE 159785629](https://core.ac.uk/download/159785629.pdf)
- Override patents: [US 9862415](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9862415), [US 6778890](https://patentimages.storage.googleapis.com/b6/c0/04/2695227e8d00a3/US6778890.pdf), [US 2023/0166773](https://patents.justia.com/patent/20230166773), [US 12233867](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12233867), [US 2013/0060413](https://patents.google.com/patent/US20130060413), [US 2019/0047621](https://uspto.report/patent/app/20190047621), [US 8954235](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8954235)
- Repo: docs/25, 32, 55, 61, 70, 71, 73, 77
