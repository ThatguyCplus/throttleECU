# 76: Firmware updates and calibration data: getting a safe image into both MCUs

Desk research, 2026-11-19 (research loop; queue empty). docs/12 already covers the **run-time** side: flash CRC at POST and in the background (T03, T47), a firmware version and CRC exchange between channels (T05), and a CRC-protected fault memory. This doc covers the **change** side: how a new image or new calibration values reach the board, and what stops a wrong one. **The calibration block holds the firmware-side Δ limit, the volts-per-N·m scale and the override thresholds, so changing it changes the effective Δmax and the reaction. Every calibration change needs the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| U1 | Sibros bootloader page; Vector MICROSAR bootloader; Embitel ASIL bootloader case study | Production bootloaders use **CRC (often CRC-32) on every block during flashing**, reject a corrupt transfer, **validate the image after transfer** before it may start, and let an **interrupted flash restart** cleanly. A/B (redundant) banks for both **application and calibration** let the old image stay valid until the new one is verified |
| U2 | Embedded Computing Design, secure OTA architecture | The **bootloader itself is not updated** in the field; it stays the fixed root that checks everything else |
| U3 | TI SPNU628 (F28004x Flash API), SPRUJ27C, C2000 flash FAQs | The Flash API must run from **RAM or another bank** than the one being erased; **DCSM isn't configured by the API**: in a secured zone the API must run from that zone or the zone must be unlocked. Use only the F28004x-specific API version; read the Flash API errata first |
| U4 | TI SPRABV4 (serial flash programming of C2000) | TI's **SCI flash kernel**: host sends the image over SCI; kernel erases, programs, verifies. A ready starting point for a bench updater |
| U5 | (gap) | No source found on stationary-vehicle rules or on checking version compatibility between redundant controllers; the TMS570 F021 API wasn't covered by the search. ISO 26262-8 configuration and change management and ISO 26262-6's annex on software configuration (calibration data) apply, but check the clause numbers in the standard |

## 2. Rules proposed for Icarus

### 2.1 Updating firmware

1. **Only on the bench or parked with IG on and engine off**, never while the overlay could engage: the bootloader entry needs SW-02's envelope **false** (VSP = 0, NEP = 0) on both channels, and the relays stay de-energised (pass-through) throughout. Both MCUs being in the bootloader means no coil drive, so the NC contacts give the OEM path (SM-01).
2. **Not over the planner's CAN bus.** Flashing goes through a separate service connector (SCI/JTAG), so a compromised planner can't reflash Icarus (docs/72). A CAN bootloader, if ever added, needs authentication.
3. **Fixed bootloader, verified application.** The bootloader checks the application's CRC-32 (and, later, a signature) before jumping to it; a failed check stays in the bootloader with relays off.
4. **A/B banks are optional** for a one-off build; at minimum, an interrupted flash must leave the board in the bootloader, never running a half-written image.
5. **Both channels must agree** before engagement: T05 already compares firmware CRCs. Add a **compatibility ID** (interface version of the UART link and the calibration layout) so CH-A and CH-B from different builds refuse to engage rather than misread each other.

### 2.2 Calibration data (the part that changes Δmax in practice)

- Keep calibration (**firmware Δ limit, V per N·m from G1, zero limits, T_on / T_soft / T_off from docs/70, slew U8, band limit from docs/74, speed window**) in **one block** with its own version number and CRC, separate from the code. Each channel holds its own copy.
- At key-on, each channel checks its block's CRC and **sends the block's CRC to the other** (extend T05). Different blocks → no engagement.
- **Range-check every value against compiled-in hard limits** (the hardware Δmax bound, minimum and maximum thresholds). A calibration can make the system more cautious, but it can't go past the hardware limit (SM-05) or the compiled-in limits.
- Changing the calibration is a **safety change**: log what changed and why, re-run the replay harness (docs/71) with the new block, and record the block CRC in the bench and drive logs (docs/61). That makes every log traceable to the exact values it ran with.

### 2.3 Bench updater for now

The TI SCI flash kernel (U4) for the F280049C, and the matching TMS570 path (to look up), driven by a small script that flashes **both channels, then reads back both firmware and calibration CRCs** and prints them for the log. The script refuses to run if the bench rig shows VSP or NEP activity.

## 3. Ties to other docs

docs/12 (T03, T05, T47, fault memory), 36 (first-drive gates), 61 (logging), 64 (safety case: add the configuration-management evidence), 70 and 74 (thresholds and filters that live in the calibration block), 71 (replay on every calibration change), 72 (no flashing over the planner bus).

## Sources

- [Sibros bootloader](https://www.sibros.tech/bootloader); [Vector MICROSAR bootloader](https://www.vector.com/en/product/microsar-bootloader/); [Embitel ASIL bootloader case study](https://www.embitel.com/automotive-casestudies/development-of-asil-compliant-secure-bootloader-for-automotive); [Embedded Computing Design, secure OTA](https://www.embedded-computing.com/general/automotive-ecus-architecture-considerations-to-implement-secure-software-updates-over-the-air); [TalTech thesis](https://digikogu.taltech.ee/en/Download/6c3b8487-06b5-4322-8dc8-a09cbf0d2ccf); [ISO 26262 safety mechanisms notes](https://notebook-dg9.pages.dev/kb/embedded/asil/safety-mechanisms/)
- TI: [SPNU628 F28004x Flash API](https://ti.com/lit/pdf/spnu628), [SPRUJ27C flash API facts](https://www.ti.com/document-viewer/lit/html/SPRUJ27C/GUID-24A02B5A-F969-4451-A224-D922D17E9DC8), [SPRABV4 serial flash programming](https://ti.com/lit/SPRABV4), [C2000 Flash API FAQ](https://e2e.ti.com/support/microcontrollers/c2000-microcontrollers-group/c2000/f/c2000-microcontrollers-forum/951668/faq-faq-on-flash-api-usage-for-c2000-devices), [C2000 flash FAQ](https://e2e.ti.com/support/microcontrollers/c2000/f/c2000-microcontrollers-forum/951697/faq-flash-frequently-asked-questions)
- Repo: docs/12, 36, 61, 64, 70, 71, 72, 74
