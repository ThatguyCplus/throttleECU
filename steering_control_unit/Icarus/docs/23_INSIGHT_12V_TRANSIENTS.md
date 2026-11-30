# 23: 12 V supply transients on the Insight, and the PMIC's 40 V rating

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on docs/13 finding **D1** (load dump vs the TPS65381A-Q1's 40 V absolute maximum). **Doesn't affect Δmax or the FTTI.** It needs the user's review before the input-protection design is frozen.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| L1 | Insight owner's manual, *DC-DC converter* (p. 65) | **The Insight has no alternator.** A DC-DC converter turns the 144 V IMA pack (or the motor/generator) into 12 V for the battery and the 12 V system. The PGM-FI ECM sets its output to the 12 V load. The MCM shuts it down on some IMA faults or overtemperature, and the charge lamp comes on |
| L2 | Owner forums (EcoModder) | A dead 12 V battery can drag the system low enough that the IMA shuts down, which stops the converter too. A weak 12 V battery "strains" the IMA system |
| L3 | ISO 16750-2 as summarised by Analog Devices, MCC and Littelfuse | **Load dump test B** (centrally clamped alternator, pulse 5b) peaks at **35 V**, up to **400 ms** in 12 V systems, source resistance 0.5–4 Ω. Test A (unclamped) goes far higher. Both describe an **alternator** whose field current keeps driving after the battery lets go |

## 2. What this means

- **The classic load dump is an alternator effect.** The Insight's 12 V comes from a regulated, ECM-controlled DC-DC converter. A switching converter stops pushing current within its control loop's response (typically well under a millisecond), so a battery-disconnect transient should be far shorter and lower than a 400 ms, 35 V alternator dump. **Inference: no Honda data on the converter's overshoot was found.**
- **The real 12 V risks on this car are different:**
  1. a converter regulation fault (overvoltage held for as long as the fault lasts);
  2. the 12 V battery disconnecting with the converter running (short overshoot, size unknown);
  3. **jump starts** (a 24 V jump stays possible on any car, docs/13 D1, F20);
  4. **undervoltage**: a weak 12 V battery can pull the IMA and converter down (L2). Icarus's 9 V engagement floor (docs/12 M8) and the relay drop-out cover that safely: low voltage means pass-through.
- **For D1:** sizing the TVS for a full ISO test-B dump (35 V, 400 ms) is conservative here. Doing that leaves under 1 V of margin to the PMIC's 40 V rating (docs/13). The car's actual worst case is likely lower, but unmeasured. Two options, for the user:
  - **(a)** keep the conservative ISO design: add series limiting (resistor or PTC ahead of the TVS) so the clamp stays near 30 V;
  - **(b)** measure the Insight's 12 V bus with the Hantek during battery-disconnect, IMA-fault and jump tests, then size for the measured worst case plus margin.
  
  (a) is the safe default; (b) can only relax it later.

## 3. Bench and car measurement (optional, for option b)

Hantek on +B (A2) through a 10:1 probe, roll mode or single-shot trigger at 16 V: key on, engine running with IMA active; then (1) unplug the 12 V battery's positive briefly with the engine running (only if the user accepts the risk to the car's electronics); (2) jump from another 12 V car; (3) note any converter fault lamp events. Record the peak and duration.

## Sources

- Honda Insight owner's manual, DC-DC converter: [ManualsLib p. 65](https://www.manualslib.com/manual/69227/Honda-Insight.html?page=65), [ManualsDir](https://www.manualsdir.com/manuals/93585/honda-insight.html?page=65)
- IMA service manual section: [laboratoryb.org](https://downloads.laboratoryb.org/insight/ima_swystem.pdf)
- Forums: [EcoModder post](https://ecomodder.com/forum/564150-post5.html), [EV Forums 12 V battery thread](https://electricvehicleforums.com/forums/hch-i-specific-discussions-50/12-volt-battery-question-30061/)
- Load dump: [Analog Devices, LTC4380 surge stopper](https://www.analog.com/en/resources/technical-articles/low-quiescent-current-surge-stopper-robust-automotive-supply-protection.html), [MCC AN0005](https://solutions.mccsemi.com/hubfs/AN0005%20Load%20Dump%20Part%201%20PDF%20June%202026_v002.pdf), [Littelfuse TVS load-dump note](https://m.littelfuse.com/~/media/electronics/application_notes/littelfuse_tvs_diode_meet_automotive_load_dump_standard_application_note.pdf.pdf?la=en), [MPS primer](https://media.monolithicpower.com/mps_cms_document/2/0/2022-aip-from-cold-crank-to-load-dump-a-primer_r1.0.pdf)
- Honda Technical Review on the IMA system (not read): [21-1](https://global.honda/en/technical-review/PDF/021-1/21-1_90e.pdf)
