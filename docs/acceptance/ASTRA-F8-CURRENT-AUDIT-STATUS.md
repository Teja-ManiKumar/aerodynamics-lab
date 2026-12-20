# Aerodynamics Lab audit and remediation status

**Restricted engineering evaluation.** The original independent audit deliverables exist and their archived identities have been verified. Subsequent local repairs have additional scoped verification. The current source has no exact-source remote CI or new packaged acceptance receipt. There are zero independent physical acceptances.

## Original 34-section assignment

The original audit examined repository `71618ed48e9fb174e21effa4b7d88483a60500ca` and frozen package source `ceec0e34245b709c4cb5fd7d98413334630baf47`. The original `dist/AerodynamicsLab-RC-win64.zip` still matches the requested size of 1,214,678,076 bytes and SHA-256 `1ab644016277feb99f2e0628095092a85a4f44ed0870b480c6d6d961d1ee4d46`.

All original named deliverables are in `.local/results/independent-71618ed-1215/Aerodynamics-Lab-Independent-Audit-71618ed.zip`. The archive contains 931 entries and passed a complete ZIP integrity check. Its SHA-256 is `2f74a2b6314f3cb4efed1bddb88a6bcab8b173cbd5f77a2d058561052938e7ac`. The eight named report, CSV, JSON and assignment-index files match their preserved local copies byte-for-byte. The index covers all 34 assignment sections, the main report contains all 29 requested report sections, and the archive contains screenshots, logs and test projects.

The first audit recorded 685 interface sites, with 72 exercised and explicit classifications for the remainder. It reported 19 confirmed defects, two improvement findings and three suspected findings. The [current consolidated defect register](ASTRA_COMPLETE_DEFECT_REGISTER_CURRENT.json) embeds the original 24 finding records under their own IDs and preserves their reproduction steps, confidence, application identity and original evidence locators.

## Current local remediation evidence

| Register disposition | Findings |
| --- | ---: |
| Fixed and regression-verified | 115 |
| Partially repaired | 13 |
| Detected and restricted | 10 |
| Historical retest did not reproduce failure | 21 |
| Total across the expanded audit | 159 |

The 115 verified fixes represent 72.3% of the expanded defect register. Of the 24 original findings, 19 have verified repairs, three retain the later audit's `NOT_REPRODUCED` disposition, and two remain partial. The register measures remediation of recorded findings. Physical validity and product scope have separate acceptance records.

Recent verified local changes include recovery pointer and asset identity (`A99`), saved-study HTML lineage (`A100`), repeated solver handle use (`A101`), complete Boolean-cut failure diagnostics (`A102`), feature-wide failure diagnostics (`A103`), clearing terminal worker status on project replacement (`A104`), preserving stale study status when earlier settings return (`A105`), and withdrawing analysis authority from the previous exact geometry during a rebuild (`A106`). The circular-cut replay verified S02 across the four applicable desktop solver commands. The latest production source with targeted verification is `b6bd39fe5b1fdce4d407f3925dfed4c5749bb894`. The latest packaged evaluation candidate remains the RC23 archive from `1e3850d6b04d5dde69d40645c6bc2ce2c2541bd8`.

- [RC23 package, offline and regression verification](ASTRA-F8-RC23-REMAINING.md)
- [Recovery identity and study lineage](ASTRA-F8-RECOVERY-LINEAGE.md)
- [Study report export](ASTRA-F8-STUDY-REPORT.md)
- [Solver endurance and historical documents, including full Windows and WSL native regression](ASTRA-F8-SOLVER-ENDURANCE.md)
- [CAD failure diagnostics, Windows and WSL worker evidence](ASTRA-F8-CAD-FAILURE-DIAGNOSTICS.md)
- [CAD feature diagnostics and UI08 disposition](ASTRA-F8-CAD-FEATURE-DIAGNOSTICS.md)
- [Seven original worker findings replayed against the frozen package and current source](ASTRA-F8-ORIGINAL-WORKER-REPLAY.md)
- [Seven original desktop findings and the worker status repair](ASTRA-F8-ORIGINAL-NATIVE-REPLAY.md)
- [Study history status and original native solver replay](ASTRA-F8-STUDY-STATUS.md)
- [CAD rebuild authority, failed cut replay and quad solver limits](ASTRA-F8-CAD-AUTHORITY.md)

## Open requirements

| Findings | Remaining evidence or capability |
| --- | --- |
| S01, UI02 | Additional Windows accounts, hosts and driver configurations for the historical second-instance exception. |
| N02, N09, A22 | Matched hardware and measured propulsion, controller and flight-condition evidence, plus broader flight input qualification. |
| N03, UI14, A30 | Further exact topology/edit combinations, material and mesh comparisons, and validated analysis of arbitrary geometries. |
| D01, D15 | Explicit material and participation assignments for the default and legacy quad, and support for the quad's split cut cells. |
| N06, F8-04 | Additional historical versions, larger coupled geometries, export variants, longer sessions and other target environments. |
| UI12 | Further dense-panel and display-scaling coverage. |
| A33 | Actual target-controller behavior and independent MISRA-C/MC/DC assessment. |

The ten restricted items retain their model or evidence constraints. Source, hardware, external experiment custody, prospective threshold and qualified review receipts remain necessary for physical qualification. Additional physical PC tiers, native macOS, release-system tests and signing remain open. All 20 measured campaigns retain DEVELOPMENT status. The original audit's limitations and the later source-specific verification records provide the evidence for these dispositions.
