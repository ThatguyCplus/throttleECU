# 31: How far Icarus can trust the Toyota steering-angle sensor

Research and a check of the bench CAN logs, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Doesn't change Δmax or the FTTI**, as long as the SAS stays a plausibility input and never a safety limit (see §3).

## 1. Findings

| # | Source | Finding |
|---|---|---|
| A1 | openpilot Toyota/Lexus wiki | Most TSS-P Toyotas "have a bad angle sensor", giving jerky, imprecise steering; the **Prius is named the worst**; some owners add a separate "ZSS" sensor |
| A2 | Owner reports (PriusChat, Tacoma4G, diag.net) | Failure signatures: angle **stuck at ±1044° or −3072°** and not changing with the wheel; a zero point drifted to hundreds of degrees; failures after a battery dies or a bus is badly terminated. Zero-point calibration after service |
| A3 | comma.ai blog (docs/21 P1) | The steering-angle sensor isn't designed for safety-critical use and can glitch or fail: don't build a safety limit on it |
| A4 | **Bench CAN logs, 2026-11-15** (17,213 frames of 0x25, all four sessions) | Byte 7 is a **checksum**: (0x25 + length + sum of bytes 0–6) mod 256 matched **every** frame. There is **no rolling counter**. Period **11.9 ms median (84 Hz), 12.9 ms worst gap**. Angle comes in 1.5° steps plus a 0.1° fraction field (decoder in `toyota_sas/feather_sas_oled`) |

## 2. What this means for Icarus

- **The SAS can detect a corrupt frame (checksum) and a dead sender (timeout), but not a frozen one.** With no counter, a sensor that keeps sending the same valid frame looks healthy. A2's stuck-at-±1044° failure is exactly that.
- **Checks Icarus can run on it cheaply (firmware only):**
  1. checksum on every frame;
  2. timeout: no frame for 3 periods (~40 ms) → SAS invalid;
  3. range: |angle| ≤ 620° (the bench lock-to-lock was −596° to +616°); anything near ±1044° or −3072° → invalid;
  4. frozen-value check: driver torque clearly applied (sensor side, docs/25) while the angle hasn't changed by even 0.1° for a second at speed → suspect;
  5. rate: |rate| ≤ a physical limit (the bench peak was ~800°/s).
- **Use:** the SAS stays a plausibility and logging input (SW-02, the derating detection idea in docs/28). **No Icarus safety mechanism may depend on it**: that's already the case, keep it that way.

## 3. For the record

If a later design wants the angle for a safety function (for example an angle-rate cage like the bench rig's ±90° / 200°/s, docs/14 §5.1 H2), it needs a second, independent angle source. The bench cage is fine as an extra layer on top of the resistor bound, not as the bound itself.

## Sources

- openpilot, [Toyota/Lexus wiki](https://github.com/commaai/openpilot/wiki/Toyota-Lexus/8339029d22874b1556325a04a677125b5983dbfb)
- PriusChat: [Gen 4 SAS calibration](https://priuschat.com/goto/post?id=3412029), [damaged SAS errors](https://www.priuschat.com/threads/potentially-damaged-sas-and-seeking-feedback-on-errors.259846/), [traction control activating](https://www.priuschat.com/goto/post?id=3294008); [Tacoma4G SAS failure](https://www.tacoma4g.com/forum/threads/steering-angle-sensor-gone-bad-takes-out-a-lot-of-the-electronic-systems.11076/latest); [diag.net Tacoma SAS after battery died](https://diag.net/discussion/sgrjyfuxsz85wakbbufjv1tkfy); [go-parts C1433](https://www.go-parts.com/garage/obd-c1433)
- comma.ai, [Safer control of steering](https://blog.comma.ai/safer-control-of-steering/)
- Bench logs: `data_capture/bench_data/2026-11-15/*/can.csv`
