# 72: Cybersecurity of the steering command: a first threat look (ISO/SAE 21434)

Desk research, 2026-11-19 (research loop; the queue was empty, and no doc covered security). docs/44 protects the CAN command against **faults** (CRC, counter, timeout). This doc asks what happens against a **deliberate** sender. **Doesn't change Δmax or the FTTI.** It does rely on the analog Δmax limit as the last security barrier, so §4 is for the user's review.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| C1 | IOActive, Miller & Valasek, *Survey of Remote Automotive Attack Surfaces*; CAN-dataset survey (arXiv 2308.04972) | Lane-keep and park-assist interfaces are named attack surfaces: any ECU that turns a **CAN message into steering** lets whoever can send that message steer. Their 2016 work steered a car at speed by CAN injection |
| C2 | Same, Jeep Cherokee follow-ups (SEI CMU blog) | Production ECUs ignored some dangerous diagnostic commands **at speed**: a speed gate in the receiver limited the attack. Several attacks needed **physical access** to the bus |
| C3 | AUTOSAR SecOC, as summarised by Alten, Chalmers theses, US 12021999, a SecOC guide | Classic CAN's 8-byte payload forces **truncated freshness and truncated MAC** (JASPAR profile 3: AES-128 CMAC, 4-bit freshness, 28-bit MAC). The receiver rebuilds the full freshness counter, which needs periodic **resynchronisation**. NIST treats ≥ 64-bit MACs as enough against guessing; a 24–28-bit MAC is weaker, so the TARA should set the length |
| C4 | Renesas CANsec blog; BMS cybersecurity article | Spoofing and replay on CAN are the standard threats; the cybersecurity assurance level (CAL) from the TARA should drive which controls are used |
| C5 | docs/17 F6 (arXiv 2204.06768) | Attack study on openpilot: a strategic attacker picks the **moment** (curve, close traffic), not just the size. Bounded authority still matters most |

## 2. Icarus's attack surface

- **I8:** one added 500 kbit/s CAN bus carrying the planner command and the Toyota SAS (docs/01). Anyone with a node on that bus can send a well-formed Profile 11 frame, because CRC and counter aren't secrets (docs/44).
- **SAS spoofing:** the SAS frame has a checksum but no counter or MAC (docs/31). A spoofed angle can't apply torque, but it could fool any plausibility check that uses the angle (docs/31, docs/70).
- **VSP and the NEP line:** analog or pulse lines inside the car. Tampering needs the harness, which is physical access.
- **Debug / flashing ports** on the F280049C and TMS570 (JTAG, SCI boot): physical access, but a reflashed MCU removes every software check.
- **Planner side:** whatever runs the planner (PC, openpilot-style device) may have Wi-Fi, LTE or USB. That makes it the **remote** entry point (C1).

## 3. What already limits an attacker (by design, not for security)

| Barrier | Why it holds against a deliberate sender |
|---|---|
| **Analog authority limit (SM-05/06)** | Δ = 0.110 · (DCMD − VMID) is set by 0.1 % resistor ratios and the DAC range. **No CAN message or firmware change can command more than Δmax.** This is the main security control, and it's hardware |
| RC slew limit (SM-07) | Limits how fast even a valid attacker can move Δ |
| Driver override (SW-03, docs/70) | The driver can still win, within the R79 50 N rim force (docs/63) |
| Engage envelope (SW-02) | Speed window, lamp, supply checks: the attacker can't engage outside them (C2's speed gate idea) |
| Two channels (SW-04) | A single reflashed MCU still faces the other channel's checks; both need reflashing |

Residual risk: inside the engage envelope, an attacker can apply up to **Δmax at the worst moment** (C5). The HARA's controllability argument (docs/02, docs/17) assumes a **fault**, which arrives at a random time. A deliberate Δmax hard-over in a curve is the same magnitude but chosen timing. That doesn't change Δmax, but it's worth checking that the controllability rating holds for the worst case, not just the average.

## 4. Options (for the user's review, nothing adopted)

1. **Keep the I8 bus physically private:** no gateway to the OBD port or the car's own buses, short and inside the cabin (docs/68). The cheapest and strongest step on classic CAN.
2. **Harden the planner device:** treat it as the remote entry point. Wi-Fi/LTE off while driving, no remote shell, signed updates.
3. **Optional message authentication:** SecOC-like truncated CMAC (C3) in bytes 6–7 of the docs/44 frame, with a key in each MCU (both have AES hardware or can do CMAC in software at 100 Hz). It costs payload bits and needs freshness resync at key-on. Value depends on a TARA and on (1).
4. **Physical engage request:** engagement needs a driver button (docs/35) as well as the CAN request, so a remote sender can't engage the overlay by itself.
5. **Lock the debug ports** in production builds (TI's JTAG lock / DCSM on the F280049C, the TMS570's debug security) and verify the firmware at boot (docs/12).
6. **Write a short TARA** (ISO/SAE 21434 clause 15: assets, damage scenarios, threat scenarios, attack paths, feasibility, risk) using the attack surface in §2, and add the security controls to the safety case (docs/64).

UN R155 / R156 type approval applies to vehicle manufacturers, not to this one-off build (docs/38 legal position). The engineering steps are still worth it.

## Sources

- IOActive, [Survey of Remote Automotive Attack Surfaces](https://ioactive.com/pdfs/IOActive_Remote_Attack_Surfaces.pdf); [can-train-and-test dataset (arXiv 2308.04972)](https://arxiv.org/pdf/2308.04972); SEI CMU, [The Jeep hack and beyond](https://www.sei.cmu.edu/blog/vehicle-cybersecurity-the-jeep-hack-and-beyond/); Dark Reading, [Car hackers release tools](https://www.darkreading.com/attacks-breaches/car-hackers-release-tools/d/d-id/1140243)
- SecOC: [Alten, SecOC in AUTOSAR](https://www.altenpolska.pl/en/2025/07/28/secure-onboard-communication-secoc-in-autosar-architecture-and-practical-implementation/); Chalmers [517815](https://research.chalmers.se/publication/517815/file/517815_Fulltext.pdf), [511915](https://web-test.research.chalmers.se/publication/511915/file/511915_Fulltext.pdf); [USPTO 12021999](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12021999); [SecOC freshness and MAC truncation](https://carloss-organization-4.gitbook.io/tech/ecus/vehicle_apps/secoc-tree/secoc-secoc-freshness-and-mac-truncation)
- Renesas, [CANsec, CAN XL layer-2 security](https://www.renesas.com/us/en/blogs/art-networking-series-8-cansec-can-xl-layer-2-security-protocol); Battery Design, [BMS cybersecurity](https://www.batterydesign.net/battery-management-system/bms-cybersecurity/)
- [arXiv 2204.06768](https://arxiv.org/pdf/2204.06768) (attacks on openpilot)
- Repo: docs/01, 02, 04, 12, 17, 31, 35, 38, 44, 63, 64, 68, 70
