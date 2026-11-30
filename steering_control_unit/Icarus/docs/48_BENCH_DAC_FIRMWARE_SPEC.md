# 48: Bench DAC-rig firmware: what exists, and a requirements list

Research and a repo check, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bench safety for docs/14 phases 2–4. **Doesn't change Δmax or the FTTI**; the requirements below are for the user's review before the rig is powered.

## 1. What exists

- **No DAC-rig firmware in the repo**, locally or on `origin/feature/c2000-f280049c-port` (fetched 2026-11-19): only `eps_bench_nep`, `eps_logger` and `oled_test`. The laptop-session brief (the "MVP" message) asked for one; it hasn't been pushed.
- The hardware bound (docs/14 §5.3: 10 k series, 4.02 k to Vcc2, 4.75 k to ground per line) is what keeps the rig safe whatever the firmware does. The firmware is the second layer.

## 2. Findings that matter for the firmware

| # | Source | Finding |
|---|---|---|
| F1 | Microchip DAC reset documentation (a related Microchip DAC family) | A device reset **disables the DAC and removes its output from the pin** (the pin floats). Check the SAMD51 datasheet's reset section to confirm for this part |
| F2 | Other MCUs (LPC1768, Particle Photon) | Some DAC pins **float or go high** during reset and power-up; a resistor to a defined level fixes it |
| F3 | Arduino Stack Exchange, Feather M4 DAC | The SAMD51 DAC **takes time to settle** and steps oddly between codes (datasheet §47.6.2.4); the Adafruit core runs it at 12 MHz with the CC100K current setting. Limited to about 1 MSPS |

**With F1/F2, the docs/14 §5.3 network is exactly the right fix:** a floating DAC pin leaves each EPS line at 2.2–2.7 V (inside or at the edge of the dead band). Without the network, a reset could put the line anywhere.

## 3. Requirements for `eps_bench_dac` (proposed)

| # | Requirement | Why |
|---|---|---|
| R1 | At boot, before anything else: load both DACs with the per-line centre codes from the trim (docs/14 §5.3) | Lines at centre before the EPS ever sees them |
| R2 | Same offset Δ on both lines; Δ clamped in firmware to ±0.30 V of centre **at the EPS** (convert through the network gain 0.179) | In phase (docs/14); the firmware clamp sits inside the resistor bound |
| R3 | Slew limit: ≥ 1 s from 0 to full (docs/45), configurable down only by an explicit test mode | Production-grade ramp |
| R4 | Dead-man: Δ ramps to 0 unless a keep-alive arrives every 0.5 s (serial or button held) | Hands-free hang protection (docs/14 H2) |
| R5 | Watchdog (Adafruit SleepyDog or the SAMD51 WDT), timeout ~250 ms, served only from the end of a complete loop | A hung sketch resets; the network then holds the lines near centre (F1) |
| R6 | SAS cage: Δ → 0 outside ±90° or above 200°/s; SAS invalid (checksum, 40 ms timeout, frozen; docs/31) → Δ → 0 | Second layer only (docs/31 §3) |
| R7 | Log line per change and at 100 Hz while Δ ≠ 0: `V,<us>,<vt3_code>,<vt6_code>,<delta_mV>` alongside the existing N/A/S/C lines | Merge with the Hantek like today |
| R8 | Keep NEP, CAN dump, sync and the rpm time guard from `eps_bench_nep` | One sketch for the whole bench |
| R9 | Refuse to start offsets until the user confirms on serial that the network is fitted and trimmed | Process step from docs/14 §5.4 |

## Sources

- Microchip, [effects of a reset on the DAC](https://onlinedocs.microchip.com/g/GUID-120FC00A-E156-441E-9ACB-58D957CEBABE-en-US-20/GUID-90772CE3-18F9-4AFB-8B06-ED65CDE7FDFF.html), [DAC output on pin](https://onlinedocs.microchip.com/oxy/GUID-8FC17F92-806A-426E-8A7C-60D2F975DE7F-en-US-3/GUID-06226CF1-B7E4-4F09-9CE5-6C305D51DC89.html)
- [mbed: LPC1768 DAC behaviour during reset](https://os.mbed.com/questions/80812/lpc1768-DAC-behaviour-during-reset/); [Particle: DAC1 pin during reset](https://community.particle.io/t/dac1-pin-goes-high-during-a-reset-reboot/30524)
- [Arduino Stack Exchange: extra steps on the SAMD51 DAC output](https://backiee.wasmer.app/http_arduino_stackexchange_com/questions/98818/why-are-there-extra-steps-on-dac-output); [Arduino forum: SAMD51 DAC with DMA](https://forum.arduino.cc/t/using-dma-dac-on-samd51/1270729.md)
- Repo: `steering_control_unit/data_capture/firmware/` (local and `origin/feature/c2000-f280049c-port`)
