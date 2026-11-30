# 33: Y-harness and splice reliability on the torque lines

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on SG3 (Icarus must not cause loss of assist) and the bypass plug (docs/11 §6). **Doesn't affect Δmax or the FTTI.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| W1 | IPC/WHMA-A-620 as discussed by Telewire; fleet maintenance guidance (TMC RP 186) | **Crimp, don't solder,** in vibration-loaded harness: solder wicks up the strands and the wire fatigues and breaks at the edge of the stiff section. Seal splices with **adhesive-lined heat-shrink** against moisture and salt |
| W2 | Telewire, *7 common wire harness failures* | Intermittents usually come from **contact fretting** (micro-motion) or a high-resistance crimp, not a broken wire |
| W3 | Auto Training Centre, UK decision guide | Strain relief at every splice and connector; heat-shrink butt splices acceptable for low-current circuits if sealed |
| W4 | I-CAR; Honda workshop pages | **Honda dealers sell terminal repair kits** (terminals, seals, splice connectors) per connector family; give the dealer the connector (EPS connector B, 14P green) and VIN for the matching kit. No terminal part number for the Insight's 14P was found online |

## 2. What this means for Icarus

- **A torque line is a µA, few-mV-matters analog signal** (docs/14: the healthy pair agrees within ±13 mV). A few tens of ohms of fretting contact resistance in series with the EPS input is invisible on a 1 MΩ-class input but not if the EPS input is low-impedance (docs/24: unmeasured). Gold contacts on the AMPSEAL, as docs/11 §6 already recommends, plus crimped and sealed splices.
- **Best harness: no splices at all.** Build the Y-harness from **genuine connector-B halves** (one male, one female, from a dealer kit or a breaker's harness) with new crimped terminals, so the stock path is plug-to-plug and the bypass plug restores it exactly. That's better than cutting and splicing the car's own VT3/VT6 wires.
- **Cabin location helps:** connector B sits behind the right kick panel (dry), which avoids most water ingress; keep every splice and the AMPSEAL inside the cabin.
- **Icarus already watches for a bad contact:** SEAT_N (docs/12 M5) for a half-seated plug, the VT6 − VT3 difference check for a one-line resistance change, and T41 (OVL taps vs EPS side) for contact resistance in the relays. A fretting splice upstream of Icarus (sensor side) shows up as noise or a step on RAW3/RAW6 that the difference check catches.

## 3. Action for the user (no design change)

Ask a Honda dealer parts counter for the terminal repair kit and the connector halves for "EPS control unit connector B, 14P green, 2000 Insight", or source a used EPS sub-harness, before building the in-car Y-harness.

## Sources

- Telewire: [Crimping vs soldering](https://www.telewiretech.com/uk/blogs/technical-resources/crimping-vs-soldering-which-connection-is-more-reliable-for-wire-harness), [solder wicking and vibration](https://www.telewiretech.com/blogs/news/solder-wicking-and-vibration-failures-the-engineers-guide-to-crimping-vs-soldering), [7 common harness failures](https://www.telewiretech.com/blogs/technical-resources/7-common-wire-harness-failures-and-how-to-prevent-them)
- Fleet Maintenance, [Wired for success](https://www.fleetmaintenance.com/in-the-bay/diagnostic-and-repair/article/55358207/wired-for-success-spotlight-on-wire-repair)
- Auto Training Centre, [Wire repair best practices](https://www.autotrainingcentre.com/blog/automotive-wire-harness-repair-best-practices/); Auto Connectors UK, [Crimp, solder or butt-splice?](https://auto-connectors.co.uk/blogs/news/crimp-solder-or-butt-splice-a-uk-mechanics-decision-guide)
- I-CAR, [Honda/Acura terminal repair kits](https://rts.i-car.com/crn-971.html); Honda workshop, [junction connector repair procedures](https://workshop-manuals.com/honda/ridgeline/v6-3.5l/power_and_ground_distribution/multiple_junction_connector/component_information/service_and_repair/procedures/)
