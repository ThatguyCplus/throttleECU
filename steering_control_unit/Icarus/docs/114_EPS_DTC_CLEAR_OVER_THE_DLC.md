# 114: Can the EPS light be cleared over the diagnostic line (K-line), and does an open tool exist?

Research from the local Insight EPS manual, the repo pinout and the web, 2026-11-21 (user question plus research loop). Prompted by a "Honda K-line commands" table (wake-up `FE 04 72 8C`, 10400 baud, read DTC `72 05 74 01 14`, clear DTC `72 05 60 01 28`). **Doesn't change Δmax or the FTTI.** The "never touch SCS or DIAG-H from the Icarus harness" rule in §3 is the user's to confirm.

## 1. What the Insight manual and the pinout say

| # | Source | Finding |
|---|---|---|
| K1 | Honda, *2000–06 Insight EPS*, "How to retrieve DTCs" / "How to clear DTCs" (local copy) | Two methods: the **HDS method** (connect the Honda Diagnostic System to the 16P DLC, ignition on, **read and clear EPS DTCs from the HDS screens**), and the **Service Check Signal (SCS) method** ("use when the HDS software does not match the year/model"): short SCS to ground, wheels straight, ignition on, then the 45° steering gesture within 4 s (docs/42 K2) |
| K2 | `data_capture/EPS_PINOUT.md` | EPS connector **B3 = SCS** (DLC pin 9) and **B5 = DIAG-H**, the "Honda diagnostic line" (**DLC pin 14**). Both marked **"do not tap"** |
| K3 | `EPS_PINOUT.md` (OBDIIC&C crib sheet) | The community Insight DLC tool (OBDIIC&C) exposes **no EPS parameters** |

So **yes, the Insight EPS can be read and cleared by a tool over the DLC**: Honda's HDS does it. But it uses the EPS's own diagnostic wire on **pin 14**, not the ISO K-line on pin 7.

## 2. What's out there

| # | Source | Finding |
|---|---|---|
| G1 | The user's table (wake-up FE 04 72 8C, 10400 baud, address 0x72) | That's the **Honda motorcycle PGM-FI K-line protocol** (engine ECU at 0x72, KWP2000-like). It talks to a **bike's engine ECU**, not a car EPS |
| G2 | GitHub: [Adeen117/HondaECU](https://github.com/Adeen117/HondaECU), [aster94/Keyword-Protocol-2000](https://github.com/aster94/Keyword-Protocol-2000), K9CTec/Honda_K-line and sophienyaa/Honda-Motorcycle-ECU-Tools (listed, not opened); [Arduino forum, Honda K-line](https://forum.arduino.cc/t/serial-comunication-k-line/1371488) | Open tools for **Honda motorcycle ECUs** (read data, read/clear DTCs, some flashing). Clear-DTC framing and checksums are documented by users |
| G3 | GitHub: [kerpz/ArduinoHondaOBD](https://github.com/kerpz/ArduinoHondaOBD), [mr-sneezy/ArduinoHondaOBD1_to_OBD2_BT](https://github.com/mr-sneezy/ArduinoHondaOBD1_to_OBD2_BT), [andyzsmith/HonOBDapt](https://github.com/andyzsmith/HonOBDapt), [fedorenkoalex/CIVP30OBD_BT](https://github.com/fedorenkoalex/CIVP30OBD_BT) | Open tools for **Honda car engine ECUs** (OBD1-era serial). **Engine only**: none covers EPS, SRS or ABS modules |
| G4 | SAE **J2809**, *Honda diagnostic serial data link protocol, ABS/VSA* | Honda's **body-module protocol is documented, but only for ABS/VSA and only as a paid SAE standard** |
| G5 | NHTSA Honda job aid; Honda-Tech thread on cheap MVCI cables | HDS runs over the DLC; owners use **clone MVCI/J2534 cables with Honda's HDS software** to reach SRS, ABS and other modules (anecdotal; licensing is Honda's) |
| G6 | S2Ki threads; Honda Civic and Jazz service pages | Other Hondas use the same **SCS + steering-gesture** reset; owners report it works, sometimes only after the engine is started once |
| G7 | (gap) | **No public open-source implementation of the Insight EPS's DIAG-H protocol** was found |

### 2.1 Follow-up search (2026-11-21)

| # | Source | Finding |
|---|---|---|
| G8 | [huhwhatbruh/HondaDiagnosticSuite](https://github.com/huhwhatbruh/HondaDiagnosticSuite) ("hondascan", Rust CLI + GUI, GPL-3.0, started Oct 2026, last commit 19 Nov 2026), its [Supported-Vehicles](https://github.com/huhwhatbruh/HondaDiagnosticSuite/wiki/Supported-Vehicles) and [Adapters](https://github.com/huhwhatbruh/HondaDiagnosticSuite/wiki/Adapters) wiki pages, [issue #11](https://github.com/huhwhatbruh/HondaDiagnosticSuite/issues/11) | **The closest open project.** It works from Honda's own vehicle database ("182 systems") over CAN adapters (J2534, GODIAG GD101, XHorse M-VCI via [rmvci](https://github.com/FletcherD/rmvci), SocketCAN, ELM327). **Read EPS on a 2021 Civic (CAN).** Clearing codes has run on a car (2015 Accord). But: "113 of the 182 systems use the older K-line or Honda's own older protocol … for the older protocol there is only a session probe in the source, and an ELM327 cannot speak it." Pre-2008 K-line Hondas: generic OBD-II only, simulator-tested. **No ZE1 Insight, no pre-2008 EPS.** Issue #11 (2001 Acty) shows the older engine ECU answering ISO 9141-2 on pin 7, which isn't the EPS's line |
| G9 | [0bx86/HondaECU_v3.3.0](https://github.com/0bx86/HondaECU_v3.3.0), [roccofz1/HondaECU](https://github.com/roccofz1/HondaECU), [andreibaw/Honda_K-Line_KWP2000](https://github.com/andreibaw/Honda_K-Line_KWP2000), [Honda Winner 150 K-line protocol notes](https://github.com/phduc775-png/Honda-Winner-150-2016---K-Line-ECU-Telemetry-Protocol), [csouers/hondasnet](https://github.com/csouers/hondasnet) | More **motorcycle** K-line work (the user's table belongs here), plus Honda's S-NET bus. None for car body modules |
| G10 | S2Ki EPS reset threads; D-series forum | The S2000's EPS reset is **SCS (DLC pin 9) to ground (pin 4)** plus the steering gesture; one owner says the **2006** S2000 manual adds "the PGM tester must be communicating", i.e. later cars want the HDS. The Insight manual (K1) still offers the SCS method |
| G11 | Launch X431 Creader Elite / PRO-series listings (vendor marketing) | Claim Honda coverage from 1996 with **EPS** among the modules, and a non-16-pin adapter box for some 1996–2002 cars. **Not confirmed for the ZE1 Insight EPS**; check the maker's coverage list before buying |

**Bottom line:** no open-source tool speaks the 2000–06 Insight EPS's DIAG-H protocol today. The options that exist are the SCS jumper (free, documented), a Honda HDS (or HDS software on a clone MVCI cable), or possibly a commercial scanner if its coverage list names this car's EPS.

### 2.2 The protocol has a name: Honda 92Hm/2 on DIAG-H (2026-11-21)

| # | Source | Finding |
|---|---|---|
| P1 | *Honda 92Hm/2 Diagnostic Protocol Guide* and *H/99 Diagnostic Protocol Guide* (Honda ECP documents, posted on [Scribd](https://www.scribd.com/document/975378747/ECP-1-01-03-0327-HS-E5901-R0-92Hm2), [H/99](https://www.scribd.com/document/975378743/ECP-1-03-03-0327-HS-E5903-R0-H-99); not read in full) | **92Hm/2**: a **single-wire bus called DIAG-H** between the PGM Tester/HDS and up to **seven on-board ECUs**. Applied to non-OBD engine control, transmission, immobilizer, **SRS, ABS/VSA and electric power steering**. H/99 later extended it toward ISO 9141-2; CAN replaced both |
| P2 | InsightCentral, [Honda HIM HDS Project](https://www.insightcentral.net/threads/honda-him-hds-project.20427/) ([page 2](https://www.insightcentral.net/threads/honda-him-hds-project.20427/page-2)) | Insight owners looked at the HDS interface module (HIM): serial settings quoted as **9600 baud, 8N1**; DIAG-H appears on the **SRS and EPS** wiring pages; wire **F54** is the one shared serial line. Suggested method: **log the HIM's DIAG-H output, then emulate it**. Another forum source says the HDS DIAG line is a **5 V bus, not 12 V** like the ISO K-line, and gives about 10.4 kbit/s instead: **baud to be confirmed with a scope** |
| P3 | `EPS_PINOUT.md` | DIAG-H (B5) is a **pulled-up single wire with an open-collector transmitter** |
| P4 | Blue Streak, [iFlash 2534 HDS validation](https://bsecorp.com/blue-streak-electronics-announces-2534-iflash-vcis-validation-to-hondas-online-oem-diagnostic-system-hds/) | A J2534 device that lists **"Honda Diag-H protocol: Honda proprietary single-wire UART"** among its supported protocols, validated with Honda's online HDS |
| P5 | Honda techinfo FAQ, [i-HDS](https://techinfo.honda.com/Rjanisis/pubs/web/RJAAI001_FAQ.htm), [1-day i-HDS subscription](https://store.honda.com/1-day-i-hds-subscription) | Honda sells **short i-HDS subscriptions** for generic J2534-1/-2 pass-through devices, but: "It depends on the year of the vehicle. Some older vehicles may not have the capability." Coverage of a 2000 Insight EPS is **not confirmed** |
| P6 | HDS/HIM clone threads ([AcuraZine](https://acurazine.com/forums/3g-tl-problems-fixes-114/honda-hds-him-clone-issues-933354), [obdii365](https://blog.obdii365.com/2019/07/09/honda-diagnostic-system-hds-him-clone-any-good/), [Honda-Tech](https://honda-tech.com/forums/engine-management-tuning-124/honda-hds-cheap-mvci-cables-3312290/)) | Clone HIM boxes claim Honda/Acura **1992–2007** coverage, i.e. the DIAG-H era; quality varies (bad solder joints reported). They usually come with unlicensed copies of Honda's HDS software |
| P7 | rusEFI [`kline.cpp`](https://github.com/rusefi/rusefi/blob/master/firmware/hw_layer/kline.cpp), [SEFMJ forum thread](https://rusefi.com/forum/viewtopic.php?t=2514), [SEFMJ wiki](https://github.com/rusefi/rusefi/wiki/E24-SEFMJ-white-civic-si) | A **different** early-2000s Honda serial protocol (ECU ↔ body multiplex unit, 9600 8N1, CRC-terminated packets). Shows Honda's single-wire 9600 style, but **not** the 92Hm/2 diagnostic framing |

### 2.3 Buy or build

| Route | What | Rough cost | Status for the Insight EPS |
|---|---|---|---|
| **Buy A** | Honda **i-HDS** short subscription + a J2534 device that speaks Diag-H (e.g. Blue Streak iFlash 2534) | subscription (check the Honda store) + the device (hundreds of dollars) | Legit; **older-year coverage uncertain** (P5). Ask Honda/the device maker for "2000 Insight EPS" before paying |
| **Buy B** | HDS **HIM clone** with the HDS software it ships with | tens of dollars to ~$150 | Most likely to work on the 1992–2007 cars (P6); software licensing is the buyer's problem; quality varies |
| **Buy C** | Aftermarket scanner listing Honda Diag-H (Launch, Autel, Carman per vendor pages) | ~$100+ | Coverage of the ZE1 EPS unconfirmed; check the maker's vehicle list first |
| **Build** | Our own **DIAG-H node** (the AUX "diag node" already specced in `data_capture/AUX_LINK.md`, which already has "H-line OK" and "clear DTCs, module 3 = EPS" fields) | ~$20–40 in parts + one-time access to a working HDS for capture | Feasible; protocol must be learned by capture (below) |

**Build path (proposal):**

1. **Physical layer.** DIAG-H is open-collector with a pull-up (P3), 5 V class (P2). Transmit with an **open-drain N-MOSFET** from the MCU's UART TX to DLC pin 14; receive through a **resistor and a clamp or comparator** into the UART RX (3.3 V MCU); expect to hear your own echo (half-duplex). Power from DLC pin 16, ground on pins 4/5, with its own fuse. Never drive pin 14 high from a push-pull pin.
2. **Learn the protocol once.** Borrow or buy an HDS/HIM (route A or B). Clip a cheap **logic analyser** (a $10 8-channel unit is enough) onto pin 14 and ground. Record: (a) HDS connecting to the EPS, (b) reading EPS DTCs, (c) **clearing EPS DTCs**. Decode at 9600 8N1 (try ~10.4k if it doesn't frame). That gives the EPS's address, the request and response bytes, and the checksum rule.
3. **Read before write.** First firmware: send only the captured **read-DTC** request and compare the reply with the EPS lamp's blink codes (docs/67). Only after reads match, add the **clear** request.
4. **Interlocks** as in `AUX_LINK.md`: engine off, speed 0, two-step armed command, **SRS never**. On the car, Icarus in **pass-through**.
5. **Then share it.** HondaDiagnosticSuite (G8) has only a probe for this protocol; a capture of 92Hm/2 traffic with the EPS would be a real contribution there.

### 2.4 Capture kit (user chose: buy a HIM clone, 2026-11-21; nothing ordered)

| Item | Example listings | Price seen | Notes |
|---|---|---|---|
| **HDS HIM clone, double board** | eBay V3.104.24 ([1](https://www.ebay.com/itm/206658774178), [2](https://www.ebay.com/itm/318469034257), [3](https://www.ebay.com/itm/145279389889)); [VXDAS V3.102.004](https://www.vxdas.com/products/hds-him-diagnostic-tool-for-honda); [obd2-diag V3.104](https://www.obd2-diag.com/product/honda-him-tool/) | **~$99–131** (+ shipping); one at $178 | Clone with copied HDS software (licensing is the buyer's call). Vendors claim 1992–2020+ coverage; **not verified for the 2000–06 Insight EPS**. Honda itself says the genuine HIM only works with HDS ≤ 2.027.003 ([Honda FAQ](https://techinfo.honda.com/rjanisis/pubs/web/RJAAI001_FAQ.htm)); clones run patched 3.10x builds. Reports of poor solder joints and fake "genuine" units ([Piloteers](https://www.piloteers.org/threads/chinese-knock-off-honda-hds-him-diagnostic-tool.183145/), [AcuraZine](https://acurazine.com/forums/3g-tl-problems-fixes-114/honda-hds-him-clone-issues-933354)). Needs a Windows PC (often run in an older-Windows VM) |
| **OBD-II breakout box** (16-pin pass-through with test jacks) | Walmart: DUOYI DY29, AUTOOL ([listing](https://www.walmart.com/ip/OBD-II-Break-Out-Box/461655455), [category](https://www.walmart.com/c/kp/obd-breakout)) | **~$25–60** | Sits between the HIM cable and the car's DLC so pin 14 (and pin 9, 4/5, 16) can be probed while the HIM talks |
| **8-channel 24 MHz USB logic analyser** (fx2lafw "Saleae-clone" type) + sigrok **PulseView** (free) | Many sellers | **~$10–15** | Plenty for 9.6–10.4 kbit/s. **Measure pin 14's voltage with a meter first**: if it's above 5 V, add a divider or a series resistor and clamp before the analyser input |

**Capture procedure (pass-through car, engine off, Icarus not fitted or in pass-through):**

1. Meter DLC pin 14 to pin 5 with the ignition on: idle level (expected about 5 V, P2), to size the analyser input.
2. HIM → breakout box → DLC. Analyser channel 0 on pin 14, ground on pin 5. Sample at 1 MHz or more.
3. Record three runs, each in its own file: HDS **connects to EPS**; **reads EPS DTCs**; **clears EPS DTCs** (with a code stored, e.g. after a known NEP-stop DTC 23 on the bench, docs/67).
4. Decode in PulseView with the UART decoder at 9600 8N1, then ~10.4k if it doesn't frame. Note the bytes, which side sent them (HIM pulls low vs ECU replies), the timing gaps and the checksum pattern.
5. Save the captures with the docs/65 bench metadata; the AUX diag node (`AUX_LINK.md`) gets its first firmware from them, read-only first.

## 3. What this means for Icarus and the bench

1. **No custom K-line code is needed to clear the EPS light.** The SCS method is documented, works with a jumper wire, and the docs already use it (docs/41, 42, 67). The blink decoder (docs/67) can **read** the codes automatically.
2. **The motorcycle K-line table won't work on this car.** Wrong pin, wrong protocol, wrong module.
3. **Reverse-engineering DIAG-H is possible but not worth it now.** It would mean capturing pin 14 with a logic analyser while a real HDS (or clone) reads and clears EPS codes, then replaying the frames. Sending wrong frames to the EPS control unit risks setting codes or worse, and the SCS method already does the job.
4. **Rule (for the user to confirm):** **Icarus never connects to SCS (B3) or DIAG-H (B5)**, as `EPS_PINOUT.md` already says. A bench helper may pull SCS low through a transistor **only in pass-through, on the bench**, to automate the read step; the erase gesture still needs the real sensor and a hand on the wheel (docs/41 item 1).

## Sources

- Honda, *2000–06 Insight Electrical Power Steering* (local copy; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf)); Honda Civic [service check signal method](https://www.manualslib.com/manual/813630/Honda-Civic.html?page=512); Honda Jazz [EPS troubleshooting](https://hondziarze.duckdns.org/jazz/A00/HTML/21/SAA2E21K72200000000BBAT00.HTML)
- Open tools: see G2 and G3; [OBD2 K-line reader (muki01)](https://github.com/muki01/OBD2_K-line_Reader); [GitHub topic: honda](https://www.github.com/topics/honda); [rusEFI forum, Honda SEFMJ protocol](https://www.rusefi.com/forum/viewtopic.php?p=47371)
- Protocols and tools: [SAE J2809](https://saemobilus.sae.org/standards/j2809_200710-honda-diagnostic-serial-data-link-protocol-abs-vsa-system); [NHTSA Honda job aid](https://static.nhtsa.gov/odi/tsbs/2017/MC-10116738-9999.pdf); [Honda-Tech, HDS and MVCI cables](https://honda-tech.com/forums/engine-management-tuning-124/honda-hds-cheap-mvci-cables-3312290/); [SparkFun, getting started with OBD-II](https://learn.sparkfun.com/tutorials/getting-started-with-obd-ii/all)
- Owner reports: S2Ki, [resetting EPS DTCs](https://www.s2ki.com/forums/s2000-under-hood-22/how-do-i-reset-eps-dtcs-different-cel-580448/page2/), [reset without PGM tester](https://www.s2ki.com/s2000/topic/860277-how-to-reset-steering-torque-sensor-no-honda-pgm-tester/)
- Repo: `data_capture/EPS_PINOUT.md` (B3 SCS, B5 DIAG-H); docs/41, 42, 67
