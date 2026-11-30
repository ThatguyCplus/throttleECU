# 29: ISO 26262 confirmation measures for a one-person project

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Doesn't affect Δmax or the FTTI.** It bears on gate G4 (independent review before the board order, docs/14 §6) and on docs/11 §2's missing safety plan. **Needs the user's decision on who reviews.**

## 1. What the standard asks

| # | Source | Finding |
|---|---|---|
| C1 | Synopsys, *Confirmation measures in ISO 26262*; ZVEI best-practice guideline | Confirmation measures are **confirmation reviews** (of work products), a **functional safety audit** (of the process) and a **functional safety assessment** (of the item). They're scheduled in the safety plan, and their independence is graded by ASIL. "Full compliance … is based on an accepted safety case and, for higher ASILs, functional safety assessment" (ZVEI) |
| C2 | ISO 26262-2:2018, Table 1 (from my reading of the standard; the readable web summaries disagree with each other, so **check the table in the standard itself**) | Independence levels: **I0** recommended only; **I1** by a person other than the author; **I2** by a person from a different team, not reporting to the same direct superior; **I3** by a person from a different department or organisation, independent of the item's management and release authority. For ASIL D the confirmation reviews of the HARA, the safety plan and the safety case, the audit and the **functional safety assessment need I3**; the review of the safety analyses also needs a high level |
| C3 | Embedded notebook page (secondary, informal) | Gives a different I1–I4 mapping and suggests a different company is "preferred" for ASIL D. Treat it as unreliable; it's listed only because it's what a casual search finds |
| C4 | DNV, *Automotive verification and validation support*; TÜV and exida offer the same | Independent confirmation reviews and assessments are sold as a service. No prices published |

## 2. What this means for Icarus

- **One person can't meet I1 for their own work, let alone I3.** Every Icarus document says the safety plan, the review and the assessment are the missing pieces (docs/00, docs/11 §2). This confirms it: the engineering can be done alone, the confirmation can't.
- **I'm not independent either.** These documents were written with Claude's help, so a Claude review is a review by an author. It's useful as a checklist pass, not as a confirmation measure.
- **Options for gate G4, cheapest first:**
  1. **Peer reviewer** (I1–I2 level): another engineer with automotive or functional-safety background, outside this project, reviews the HARA, docs/03/04 and the FMEDA against a checklist. A university lab, a former colleague, or a functional-safety community (for example the openpilot or rusEFI communities have engineers with this background). Free to cheap; not I3.
  2. **University project or thesis partner:** a functional-safety course or a supervisor at a vehicle-engineering department can act as a different-organisation reviewer. Closer to I3 in independence, not in authority.
  3. **Paid assessor** (true I3): DNV, TÜV SÜD/Rheinland, exida, SGS. Quote needed; expect a scope negotiation, since they assess a process, not just documents.
- **Recommendation for the user to decide:** option 1 or 2 before the board order (G4), recorded in a short safety plan that names the reviewer and the work products they reviewed. Option 3 only if Icarus is ever meant for anyone but its owner, on private ground. The docs should keep stating that, without option 3, Icarus is "developed toward" ISO 26262, not compliant.

## Sources

- Synopsys, [Confirmation measures in ISO 26262 functional safety products](https://www.synopsys.com/resources/confirmation-measures-iso26262-functional-safety.html)
- ZVEI, [Best practice guideline: software for safety-related automotive systems](https://www.zvei.org/fileadmin/user_upload/Presse_und_Medien/Publikationen/2020/Dezember/Best_Practice_Guideline_Software_for_Safety-Related_Automotive_Systems/Best-Practice-Guideline-Software-for-Safety-Related-Automotive-Systems.pdf)
- [Embedded notebook, functional safety assessment](https://notebook-dg9.pages.dev/kb/embedded/asil/functional-safety-assessment/) (informal, see C3)
- [42how on confirmation measures](https://en.42how.com/?p=4404)
- DNV, [Automotive verification and validation support](https://www.dnv.com/services/automotive-verification-and-validation-support/)
- ISO 26262-2:2018, Table 1 (not read online; verify)
