# 65: What `bench_design_numbers.py` needs for the DAC-rig phases

Internal spec, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). No web sources: this reads the existing tool and the planned log format (docs/48 R7). **Doesn't change Δmax or the FTTI**; the curves it would produce are what sets them, at gates G1–G2.

## 1. What the script does today

`data_capture/tools/bench_design_numbers.py` reads each session's `merged.csv` (scope VT3/VT6/NEP/sync + Feather SAS and rpm) and prints: VT3/VT6 gain and difference, rest levels, noise, slew, extremes, the true NEP rate, and the **supply-sag assist proxy** binned against the torque signal. It assumes the real sensor drives the EPS (phase 1 data).

## 2. What phases 2–4 add, and what the script must handle

| Need | Source in the log | Change |
|---|---|---|
| Commanded offset Δ and DAC codes | New `V,<us>,<vt3_code>,<vt6_code>,<delta_mV>` lines (docs/48 R7) | `merge_hantek_feather.py`: carry `delta_mV` onto the scope timeline as a column, like `nep_rpm` |
| Speed | New VSP command lines (docs/52) | Same: a `vsp_mph` column |
| Motor current | A Hantek channel from the HSTS016L clamp (docs/61), 12.5 mV/A via the divider | Read it as a named channel; subtract the zero taken with the relay open |
| Assist vs Δ | — | New analysis: for each steady Δ step (Δ constant ≥ 1 s, wheel still or rack clamped), median current; plot **current against Δ per speed**; mark the dead band (current < 1 A) and the 60 %-of-max point |
| EPS-side check | VT3/VT6 now measured at B10/B8 | Report commanded vs measured EPS-side level per line (DAC network accuracy, docs/14 §5.3) and their difference (ε_diff) |
| Lamp / DTC | WLP channel or the Feather's lamp input | Flag any lamp-on interval in the report |
| Response time (phase 4) | Δ steps and current at ≥ 1 kHz | Time from the Δ edge to 63 % of the current change; needs the logger at 1 kHz or a fast Hantek capture, not 800 Sa/s roll |

## 3. Output for the docs

One table per session: speed, Δ (mV and, after G1, N·m), median current (A), share of full current, EPS-side VT3/VT6, difference, lamp. One plot: current against Δ, one curve per speed, with the dead band and the ±0.30 V rig bound marked. These feed docs/26 (hands-off a_y), docs/40 (assist vs speed) and the Δmax decision.

## 4. Not done here

The code changes themselves (tool edits, not research). Suggested as a follow-up task once the DAC-rig firmware (docs/48) exists, so the log format is fixed first.

## Sources

- Repo: `data_capture/tools/bench_design_numbers.py`, `merge_hantek_feather.py`; docs/14, 26, 40, 48, 52, 61
