# 112: The SAS's own rate signal as a plausibility check, tested on the bench data

Offline analysis of all four bench sessions plus a scaling check, 2026-11-20 (research loop; follows docs/100 S2, docs/31). The 1st-gen Insight has no yaw sensor, so docs/100 proposed checking the Toyota SAS's **rate** field against its **angle**. The bench `can.csv` files hold every 0x25 frame, so the check can be tested now. **Doesn't change Δmax or the FTTI**; the SAS stays a functional input. The thresholds in §3 are for the user's review.

## 1. Scaling and framing

| Field | Decoding (bench firmware) | Check |
|---|---|---|
| Angle | signed 12-bit × 1.5° (byte 0 low nibble, byte 1) + signed 4-bit × 0.1° (byte 4 high nibble) | opendbc: STEER_ANGLE factor 1.5 (DeepWiki summary of the DBC) |
| Rate | signed 12-bit (byte 4 low nibble, byte 5) | opendbc: **STEER_RATE factor 1, deg/s, range ±2000** |
| Byte 7 | checksum | **(sum of bytes 0–6 + 0x25 + 8) & 0xFF = byte 7 on every frame checked: 13,520 / 13,520** in sessions 224602, 224026 and 221920 (222842 not checked) (the formula matches the ID + length + data-sum style seen elsewhere; Toyota's own code wasn't checked) |

Frame timing: **83.8 Hz** in every session, 99th-percentile gap 12.0 ms, **longest gap 12.9 ms**: no dropped frames on the bench.

## 2. Rate vs angle derivative

Derivative of the decoded angle over a centred ±4-frame window (≈ ±48 ms), compared with the rate field:

| Session | Correlation | Fitted slope (°/s per LSB) | Lag | Residual rms | p99 | max |
|---|---|---|---|---|---|---|
| 224602 (lock to lock, end stops) | 0.999 | 0.999 | rate leads by 1 frame (12 ms) | 7.9 °/s | 23 °/s | 207 °/s |
| 224026 (free, fast) | 0.998 | 0.992 | 1 frame | 11.6 °/s | 44 °/s | 128 °/s |
| 221920 (gentle) | 0.998 | 0.989 | 1 frame | 5.4 °/s | 26 °/s | 53 °/s |
| 222842 (steps) | — | — | 1 frame | 4.1 °/s | 18 °/s | 43 °/s |
| **All** | | | | **8.3 °/s** | p99.9 **74 °/s** | **207 °/s** |

- The rate field is **1 °/s per LSB**, confirmed by the data (slope 0.99–1.00) and consistent with opendbc.
- Peak steering rates on the bench reached about **±780 °/s**, well inside the field's range.
- The largest residuals are single frames at **end-stop hits**, where the angle stops abruptly and a ±48 ms difference window smears it.

## 3. Proposed check (for the user's review)

Each SAS frame, in both channels:

1. **Checksum** (§1) and **frame timeout**: no valid 0x25 frame for **> 50 ms** (4 frames) → SAS invalid.
2. **Rate–angle residual:** |rate − d(angle)/dt| > **100 °/s** for **≥ 3 consecutive frames** → SAS implausible. A single-frame limit would need about 250 °/s to tolerate end-stop hits; the persistence rule keeps the threshold lower. Use the same 1-frame alignment.
3. **Frozen check:** angle and rate both unchanged for a long time **while** driver torque varies strongly → suspect (docs/31's stuck-angle signatures).
4. **Consequence:** SAS invalid or implausible → the angle-dependent functions (docs/92 kickback discriminator, docs/97 angle window, zero learning) fall back to their angle-free versions, and engagement is refused if the planner needs the angle.

Re-check the thresholds on V0 road data (vibration, kickback) before relying on them.

## Sources

- Data: `data_capture/bench_data/2026-11-15/*/can.csv` (all 0x25 frames), decoding in `data_capture/firmware/eps_bench_nep/eps_bench_nep.ino`
- opendbc: [DeepWiki, CAN communication and DBC processing](https://deepwiki.com/commaai/opendbc/2.2-can-communication-and-dbc-processing), [opendbc README](https://raw.githubusercontent.com/commaai/opendbc/master/README.md), [opendbc](https://github.com/commaai/opendbc?files=1); [Strym, cross-checking steering data](https://jmscslgroup.github.io/strym/Steering.html); [comma Toyota docs](https://docs.comma.ai/selfdrive.car.toyota.html); [Link ECU forum, checksum example](https://forums.linkecu.com/topic/20509-transmitting-can-data-to-oem-modules/); [Brake & Front End, SAS diagnostics](https://www.brakeandfrontend.com/steering-angle-sensor-diagnostics/)
- Repo: docs/31, 92, 97, 100
