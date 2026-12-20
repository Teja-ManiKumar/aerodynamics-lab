# Astra F8 final local audit verdict

**Restricted engineering evaluation.** RC21 is the strongest locally tested candidate in this audit. Independent physical acceptance and full release qualification remain open.

The original F8 build was rejected after a second-instance access violation, incorrect rounded-plate STEP geometry and unsupported convergence reporting were reproduced. The corrected Windows candidate was built from clean production source `5b03013350da7db895fd41f358413db7822c4ae7`. Its executable SHA-256 is `8bd8322330e6d3711499f618fc3ecf6ced084b1dd91d4496b3d36a299bc4c023`. Subsequent commits record qualification evidence and the optional diagnostic replay procedure.

## Audit coverage

| Inventory | Recorded | Exercised or evaluated |
| --- | ---: | ---: |
| Product entry sites | 2,100 | 2,054 |
| Distinct named product entry sites | 2,077 | 2,032 |
| Interface records | 753 | 749 |
| Interface action candidates excluding two display-only entries | 751 | 749 |
| Scientific matrix rows | 655 | 653 distinct |
| Independent comparison cases | 34 | 33 successful |
| Owner prompt section dispositions | 145 | 145 recorded |

The broad product and interface exercise was recorded principally on RC18 and RC20. RC21 directly exercised the modified recovery, persistence, asset and packaging paths, plus the extracted runtime's 48 replay commands. The inventory describes scoped exercises and limitations. The two transient controls lack a supported frame producer. The empty version menu and tooltip swatch are display-only. The legacy geometry-import stub remains unsupported. Forty-one entries fall outside the active product scope.

The [combined RC21 defect register](ASTRA_COMPLETE_DEFECT_REGISTER_RC21.json) contains 145 records: 54 historical and 91 audit findings. The historical baseline records four reproduced identifiers across three distinct observations. The combined disposition counts are 80 fixed with regression evidence, 17 partially repaired, 10 detected with restrictions and 38 historical claims for which the audit's direct retests did not establish reproduction.

## Engineering and product findings

- CAD volume and uniform-density mass agree with the independent analytic rounded-plate reference within floating-point precision for the two bundled construction paths. The former rectangular substitution was corrected. The two extracted paths produced valid seven-face B-reps.
- The scoped independent comparison failures and modeling limitations are preserved. The conformal coupled study retained PARTIAL and NOT_CONVERGED when it reached its iteration limit. The unsupported overlapping 57-solid assembly remains outside the solver's verified domain.
- The detector's historical exact publisher result was reproduced twice through the documented emulated Skylake Server environment. All 19 opt-in P0A-011 tests passed. The native X86_V3 replay remains different in the last digits of five fitted thresholds. The controlled BLAS override reproduces the mismatch. Two healthy false alarms and all frozen acceptance limitations remain recorded.
- The Windows workbench rendered all 14 presets and 10 graphics feature combinations in the RC21 graphics regression. The 60-frame measurements averaged 60.00 FPS for 200 parts and 57.12 FPS for 2,000 parts, under the tested display configuration and host workload.
- The extracted Windows version-restore walkthrough returned the earlier 250 mm dimension, preserved the newer 255 mm primary until Save, and prompted on exit. Save & Continue updated the primary while retaining the immutable snapshot and exited normally. All 132 process response samples were positive. The separate recovery walkthrough was interrupted by the user's Escape key. The targeted Windows and WSL recovery tests passed.
- Ubuntu WSL executed the exact-source native build and local worker inside a fresh network namespace with only loopback and zero IPv4 routes. The project, repeated solve and DEVELOPMENT report succeeded. The bundled Windows runtime passed 26 archived operations and 22 expected refusals, matching the RC20 return codes and request-source hashes.

## Software and package verification

| Suite | Observed result |
| --- | --- |
| Windows native CTest | 18 passed |
| Ubuntu WSL native and core CTest | 17 passed |
| Locked Python regression, including its isolated graphics case | 1,698 passed, 33 skipped |
| Locked CAD and project subset | 77 passed |
| Worker subset | 36 passed |
| Additional CAD-dependent acceptance | 5 passed |
| P0A-011 opt-in suite in the reproduced environment | 19 passed |
| Governance | 5 commands passed |
| Python dependency audits | Backend and CAD passed |

These suites overlap. Their totals are reported independently. The Windows ZIP contains 12,707 entries. All 12,705 listed payload SHA-256 checks and 354 packaged source comparisons passed. The ZIP is unsigned.

The original RC20 records include the historical broader UI and stability runs, legacy web and package regression, independent numerical experiments, emitter and HIL limitations, supported domains and all retained restrictions. Those observations keep their original source and environment identity. RC21 does not establish a full rerun of all interface states.

## External and remaining requirements

Exact-source remote CI requires publishing the applicable source to an authorized remote. The six jobs are `macos-native`, `desktop-foundation`, `packaged-app`, `python-tests`, `web-build` and `windows-worker`. The user's local-only instruction remains in effect.

The independent experiment and custody receipts, qualified engineering review, prospective threshold approval, physical HIL, additional physical PC tiers, interactive native macOS, system uninstall qualification and Windows/Apple signing or notarization remain open. Native cross-CPU numerical portability remains a stated A82 restriction. All 20 campaigns remain DEVELOPMENT with zero independent physical acceptances.

## Deliverables

- [Preserved primary audit reports and capability matrices](../review/astra-f8-rc20/README.md)
- [Final combined defect register](ASTRA_COMPLETE_DEFECT_REGISTER_RC21.json)
- [RC21 initial qualification report](ASTRA-F8-FOLLOWUP.md)
- [Full WSL and isolated network verification](ASTRA-F8-RC21-LOCAL-CHECKS.md)
- [Exact detector replay and extracted worker checks](ASTRA-F8-RC21-REPLAY.md)
- [Verified archive receipt](ASTRA-F8-RC21-REPLAY.json)

The local Windows distribution is `dist/AerodynamicsLab-F8-Astra-RC21-5b030133-win64.zip` with SHA-256 `8ca43d3f7d7e396d17f66a29335245de29fe1a8c013fc59646a18c7bffbd5b5f`. The consolidated evidence ZIP is `.local/results/astra-f8-followup/ASTRA_EVIDENCE_RC21_FINAL_5b030133.zip` with SHA-256 `75b11d1ac559bbda61761abd2ec02693c0f8115701ce294771af74068a5ade91`. It contains the preserved historical audit, RC21 evidence, WSL supplement and exact replay observations.
