# 71: Bench capture replay harness: feeding recorded data through the safety functions

Research plus a spec, 2026-11-19 (research loop, last Open item of `RESEARCH_QUEUE.md`; docs/36 F1). **Doesn't change Δmax or the FTTI.** The harness is how those limits get checked offline; its pass criteria reuse docs/14 R1–R4 and docs/58 and need the user's review once the thresholds are set.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| H1 | openpilot `process_replay` (docs.comma.ai) | Replays a recorded segment through single processes and **compares the outputs with a known-good reference log**; `--update-refs` regenerates references from the current commit, and the reference commit is stored in the repo. Per-process ignore lists and tolerances keep the diff meaningful |
| H2 | dSPACE data-replay pages; EE World *data-driven road* FAQ | Replay of recorded real-world data is used for regression, **back-to-back** and release tests, and must be **deterministic and reproducible**; it runs as SIL, HIL or in the cloud |
| H3 | MathWorks, Reactis, PikeTec (back-to-back testing) | ISO 26262-6 recommends **back-to-back comparison** of model and code (vendors cite 9.4.2 / 10.4.2; check against the standard). Same inputs, two implementations, outputs equal within a tolerance |
| H4 | Applied Intuition, *closed-loop log replay* | Open-loop replay can't show how the plant would react to a changed output; closed-loop re-simulation needs a plant model. For **monitors** (detect and disengage), open loop is enough |

## 2. What the bench captures give

Four sessions from 2026-11-15, **801 Sa/s, 34–64 s each** (27 k–51 k rows), columns `time_s, CH1_VT3_V, CH2_VT6_V, CH3_NEP_V, CH4_SYNC_V, sas_deg, sas_dps, sas_zeroed_deg, nep_rpm`. Feather data is already mapped onto the scope clock (sync residual 0.4–1.0 ms rms, in the header line).

Missing for a full SW-01…SW-05 run: Vcc2, VSP, IG1, WLP, RT+, the EPS-side readbacks and the CAN command. The harness fills them with **declared defaults** (Vcc2 = 5.00 V, IG1/RT+ on, lamp off, readback = raw + commanded Δ) and records which signals were real and which were synthetic in every result, so a pass on synthetic data is never mistaken for a pass on measured data. The V0 logger (docs/61) records most of the missing lines.

## 3. Proposed harness

1. **One implementation of the safety logic.** The firmware's SW-02, SW-03 and SW-05 decision code is plain C with no hardware access (inputs in a struct, outputs in a struct), compiled into the F280049C/TMS570 builds **and** into a host library. The harness calls the host build, so it tests the code that ships (H3), not a Python copy. Until the firmware exists, a Python reference model is the first implementation and later becomes the back-to-back partner.
2. **Resampling.** The 1 kHz firmware tick reads inputs by **sample-and-hold** at the latest capture sample (no interpolation; that would invent smoothness the ADC wouldn't see). The ADC's quantisation and the docs/43 error budget can be added as a seeded noise term.
3. **Fault overlays** (docs/58 in software): at a chosen time, modify the recorded inputs, e.g. open sensor wire (docs/69 runaway model), one line offset (SDIF), slow common drift (docs/32), a frozen line, a Vcc2 sag, a step in the commanded Δ. Each overlay has a fixed seed and a name.
4. **Outputs per tick** to a CSV or Parquet log: state, Δ applied, override flag, each monitor's flag and the reason code. A summary JSON per run: first trip time per monitor, reaction time from fault onset, max |Δ applied|, false trips on clean data.
5. **Pass/fail rules:**
   - Clean data: **no trips** except the override flag where the driver really applied torque (docs/70); any other trip is a false positive and fails.
   - With a fault overlay: the expected monitor trips and pass-through is commanded within the reaction budget (≈ 13 ms, docs/46); |Δ applied| never exceeds Δmax + tolerance (R1).
   - Regression: outputs equal to the stored reference within per-field tolerances (H1); a reference only changes by an explicit `--update-refs` with the reason in the commit message.
6. **Layout (suggested):** `Icarus/sim/replay/` with `run_replay.py`, `overlays.py`, `refs/<session>_<overlay>.json`, and a matrix runner (4 sessions × N overlays). Run it before each bench session and before stage V2 (docs/36).

## 4. Limits

- Open loop only (H4): fine for detection and disengagement, not for judging how the car would steer with Δ applied; that needs the vehicle model of docs/22.
- Bench data has no road noise or aligning torque (docs/70 caveat); add V0 car logs as they come.
- Synthetic channels are labelled but still assumptions; the readback model in particular hides real summer errors.

## Sources

- comma.ai, [process replay](https://docs.comma.ai/selfdrive/test/process_replay/README.html); [test_processes summary (qodo)](https://tests.qodo.ai/repos/commaai/openpilot/test/4250)
- dSPACE, [entry-level replay system](https://www.dspace.com/en/ltd/home/applicationfields/portfolio/driver_assistance_systems/data_driven_development/data_replay/entry-level-replay-system.cfm), [ADAS/AD platforms](https://www.dspace.com/en/inc/home/applicationfields/portfolio/driver_assistance_systems/data_driven_development/data_replay/adas-ad_platforms.cfm); EE World, [data-driven road to automated driving](https://www.eeworldonline.com/the-data-driven-roadto-automated-driving-faq/); eeNews, [testing safety ECUs early](https://www.eenewseurope.com/en/safety-first-how-safety-ecus-can-be-tested-at-an-early-stage/)
- Back-to-back: [MathWorks](https://www.mathworks.com/help/slcheck/ug/back-to-back-status.html), [Reactis](https://reactive-systems.com/reactis-back-to-back-testing.msp), [Reactis safety manual](https://reactive-systems.com/reactis-safety-manual/use-cases.html), [PikeTec](https://piketec.com/mil-test-back-to-back/)
- Applied Intuition, [closed-loop log replay](https://www.appliedintuition.com/blog/closed-loop-log-replay); SAE 2026-01-0082, [record, replay and simulation](https://saemobilus.sae.org/papers/simulate-validate-repeat-streamlining-testing-record-replay-simulation-2026-01-0082)
- Repo: `data_capture/bench_data/2026-11-15/*/merged.csv`; docs/14, 22, 32, 36, 43, 46, 58, 61, 69, 70
