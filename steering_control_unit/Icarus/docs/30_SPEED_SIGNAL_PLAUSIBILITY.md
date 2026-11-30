# 30: Icarus's own speed signal: VSP scaling and plausibility

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SW-02 (engage envelope: VSP and CAN speed agree within ±10 %) and on any speed-dependent Δ table (FSR-17). **Affects how Δmax is scheduled with speed, so the user should review §3.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| S1 | Insight manual, *Fuel & Emissions*, p. 95 | The VSS is **driven by the differential** and pulls a 5 V input low in pulses; pulse rate rises with road speed |
| S2 | Insight manual, *Advanced Diagnostics* (CVT), pp. 134–135 | The ECM's own speed plausibility: **P0502** sets when the CVT speed sensor reads ≥ 13 mph while the **VSS reads ≤ 1.2 mph for 10 s**; a range check sets when **VSS < 0.53 × the CVT sensor's speed for 10 s**. Production practice: two independent speed sources, a ratio window, a 10 s debounce |
| S3 | EPS manual, p. 3 / p. 30 (docs/18) | The EPS's own speed/rpm checks: ≥ 2,000 rpm at ≤ 1 mph for 6 min; ≤ 280 rpm at ≥ 6.2 mph for 3 s; an "excessive change" of VSS sets DTC 22 |
| S4 | `data_capture/EPS_PINOUT.md` | **Inconsistent:** the pin table says "4 pulses per rev", the scaling table says 5 pulses per tyre rev and ~4,450 pulses/mile (EcoModder, quoting Insight Central), marked unverified. No Honda source for the count was found online (S1 gives none) |
| S5 | Toyota/Lexus VSS service text; EcoModder calibration post | Other makes use 4 pulses per sensor-rotor revolution; pulses per km = 1000 / (tyre circumference / teeth). Not Insight data |

## 2. What this means for Icarus

- **The pulse count is still unverified**, and the repo contradicts itself (S4). Until a roll test or GPS run fixes it, any speed threshold in Icarus (engage window, speed table) can be off by ±25 %.
- **A 10 s debounce (S2) is far too slow for Icarus.** The ECM can wait 10 s to light a lamp; Icarus must refuse or end engagement within its own reaction budget when the speed source is implausible.
- **Independent speed sources Icarus can use**, in order of independence:
  1. VSP (B4, differential-driven), already tapped.
  2. NEP with the gear ratio: on the 5-speed manual, rpm/speed must sit near one of five ratios with the clutch engaged; it doesn't help with the clutch in or on the CVT.
  3. Planner speed over CAN (SW-02 already uses it).
  4. Optionally an ABS wheel-speed sensor tap (not in the design).
  The SW-02 rule (VSP and CAN agree within ±10 %) is a sensible version of S2's ratio check, with a much shorter debounce.
- **Relation to docs/18:** the EPS itself stops assist on a sudden VSP loss (DTC 22). Icarus sees the same VSP line, so a VSP fault ends both: Icarus should disengage on VSP-vs-CAN disagreement, not wait for the EPS lamp.

## 3. For the user's review

- Fix the pulse count: one GPS-logged drive at steady 30 and 60 mph with the logger on B4 (or a measured wheel roll on the bench). Then correct `EPS_PINOUT.md` and `config.h`.
- SW-02 debounce: proposed ≤ 100 ms for VSP-vs-CAN disagreement while engaged (the FTTI budget), with a 10 % window as today. A design value, so the user decides.

## Sources

- Honda, *2000–06 Insight Fuel & Emissions* p. 95, *Advanced Diagnostics* pp. 134–135, *Electrical Power Steering* pp. 3, 30: local copies in `Desktop/Honda-Insight-2000-2006/`
- EcoModder, [Insight VSS pulses quoted from Insight Central](https://ecomodder.com/forum/268041-post24.html); [Civic speed calibration formula](https://ecomodder.com/forum/461131-post70.html)
- Toyota/Lexus VSS description: [ClubLexus P0500 PDF](https://www.clublexus.com/forums/attachments/ls-3rd-gen-2001-2006/480758d1596594431-vss-speed-sensor-tap-location-p0500.pdf)
- Insight VSS part listings (no pulse data): [Honda Parts Now](https://hondapartsnow.com/oem-honda-insight-speed_sensor.html)
