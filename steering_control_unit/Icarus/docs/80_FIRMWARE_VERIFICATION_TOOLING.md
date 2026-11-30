# 80: Verifying the firmware: MISRA, static analysis, unit tests and coverage

Desk research, 2026-11-20 (research loop; queue empty). docs/12 and 34 cover run-time self-tests and TI's safety libraries; docs/71 covers replay tests. This doc covers how the **code itself** gets verified before it runs. **Doesn't change Δmax or the FTTI.** Coverage targets are a process decision for the user.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| V1 | Parasoft, LDRA, Verifysoft, Keyence, LHPES summaries of ISO 26262-6 (unit-test structural coverage table) | **Branch coverage:** recommended at ASIL A, **highly recommended at B–D**. **MC/DC:** recommended A–C, **highly recommended at D**. Statement coverage: sources conflict (HR at A/B in one, at C/D in another); check the table in the standard. Clause numbers cited vary (9.4.4 / 9.4.5) |
| V2 | Verifysoft / Parasoft (Part 6 unit verification methods) | **Static code analysis** is highly recommended at ASIL B–D. Where coverage is incomplete, **add tests or give a rationale**. The standard doesn't require any particular tool |
| V3 | LDRA blog, *function and call coverage* | At integration level the standard asks for **function** and **call** coverage (every function called, every call executed) |
| V4 | TI compiler user guides: C2000 (SPRU514, SPRUI04), ARM/TMS570 (SPNU151), MSP430 (SLAU132) | TI's compilers have a built-in **MISRA C:2004 checker**: `--check_misra={all|required|advisory|none|rulespec}`, with `--misra_required` / `--misra_advisory` to set severity, and `CHECK_MISRA` / `RESET_MISRA` pragmas for local exceptions (the option must be on for the pragmas to work). The ARM guide has the same pragma pages. **Only MISRA C:2004**, not 2012/2023. One fixed bug: rule 14.10 produced an unrelated warning in some versions |
| V5 | arXiv 1509.04587 (coverage in safety standards) | Coverage measures **how thoroughly the tests exercise the code**, not whether the code is right: a complement to requirements-based tests, not a substitute |

## 2. What applies to Icarus

- The safety software is decomposed **B(D) + B(D)** across the two MCUs (docs/11). At ASIL B that means: **requirements-based unit tests, branch coverage (HR), MC/DC (R), static analysis (HR)**, and function/call coverage at integration (V1–V3).
- The decision code is already planned as **plain C with no hardware access** (docs/71 §3), so it can be unit-tested **on the PC** with host tools, and the same code runs in the replay harness. The hardware layer (ADC, DAC, GPIO, relays) is tested on the bench with fault injection (docs/58).

## 3. Proposed toolchain (no purchases needed; for review)

| Step | Tool | Notes |
|---|---|---|
| Coding rules | **MISRA C:2012** as the target, with the TI compiler's `--check_misra=required` (2004 rules) on every build as a free first pass | Record each deviation with a reason (MISRA's deviation process) |
| Static analysis | **cppcheck with its MISRA addon** on the host build (C:2012 rules; needs the user's own copy of the rule texts), plus GCC/Clang `-Wall -Wextra -Wconversion` | Run in a script beside the replay harness |
| Unit tests | A small C framework (Unity or similar) on the host, one test file per SW function (SW-01…SW-05), tests traced to the FSR/TSR IDs | Each test names the requirement it checks |
| Coverage | **gcov/lcov** on the host build: branch coverage target **100 % of the safety decision code**, or a written rationale per gap; MC/DC on the few compound conditions in the engage envelope (SW-02) and override (SW-03), done by hand-listed test cases | Coverage on host, not target; note that in the safety case |
| Back-to-back | Same tests compiled for the target and run on the LaunchPad (or the board) at least once per release; outputs compared with the host run | Catches compiler and integer-width differences (C2000 has 16-bit `char`) |
| Tool confidence | Write a short tool-confidence note per tool (ISO 26262-8 tool qualification): what an error in the tool could hide, and what catches it (e.g. the replay harness and bench tests catch a gcov miscount) | Keeps open-source tools defensible |

## 4. C2000-specific traps worth a test each

- `char` is **16 bits** on C2000 (no 8-bit type): byte packing for the CAN frame (docs/44) and CRC code must be tested on the target, not only on the host.
- `int` is 16 bits on C2000 and 32 bits on the TMS570 and the host: **use fixed-width types** everywhere, and test the overflow cases (Δ arithmetic, timers) on both targets.
- The two channels compile with **different compilers** (C28x vs ARM): the SW-04 cross-check is exactly where a type difference would show up, so give it its own back-to-back test.

## Sources

- Coverage and ISO 26262-6: [Parasoft, ISO 26262 code coverage](https://www.parasoft.com/learning-center/iso-26262/code-coverage/), [Parasoft overview](https://www.parasoft.com/?p=9848), [LDRA MC/DC](https://ldra.com/capabilities/mc-dc), [LDRA function and call coverage](https://ldra.com/ldra-blog/the-iso-26262-dilemma-function-coverage-and-call-coverage￼/), [Verifysoft ISO 26262](https://www.verifysoft.com/en_ISO_26262_Road_Vehicles_Functional_Safety.html), [Verifysoft automotive](https://verifysoft.com/en_automotive_transport.html), [Keyence test coverage criteria](https://www.keyence.com/ss/general/embedded-software/software-testing/test-coverage-standards.jsp), [LHPES coverage closure](https://www.lhpes.com/blog/coverage-closure-metrics-field-defects), [Qt Coco coverage analysis](https://doc.qt.io/coco/code-coverage-analysis.html), [arXiv 1509.04587](https://ar5iv.labs.arxiv.org/html/1509.04587)
- TI MISRA checking: [C2000 useful options (SPRU514)](https://downloads.ti.com/docs/esd/SPRU514/miscellaneous-useful-options-idmiscopt.html), [CHECK_MISRA pragma (SPRUI04)](https://downloads.ti.com/docs/esd/SPRUI04/the-check-misra-pragma-stdz0552259.html), [ARM CHECK_MISRA pragma (SPNU151)](https://downloads.ti.com/docs/esd/SPNU151/the-check-misra-pragma-stdz0552259.html), [ARM: using MISRA C 2004](https://downloads.ti.com/docs/esd/SPNU151/using-misra-c-2004-stdz055431.html), [bug EXT_EP-9211](https://sir.ext.ti.com/jira/browse/EXT_EP-9211), [bug EXT_EP-8251](https://sir.ext.ti.com/jira/browse/EXT_EP-8251), [E2E: MISRA with C2000 code](https://e2e.ti.com/support/tools/code-composer-studio-group/ccs/f/code-composer-studio-forum/653271/compiler-misra-support-for-c2000-support-package-in-matlab-simulink)
- Repo: docs/11, 12, 34, 44, 58, 64, 71
