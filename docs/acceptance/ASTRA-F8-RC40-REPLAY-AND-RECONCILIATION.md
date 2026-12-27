# RC40 package recheck and current source inventory

## Windows package

`dist/AerodynamicsLab-F8-Astra-RC40-ae2de38b-win64.zip` contains the standalone Windows build from `ae2de38b9f2c98515ab831834fcabed727ce68b4`. The 346,959,097-byte archive has SHA-256 `7acb4e01c4dd623d5a60af1f77f06fd13d4f554464c515226e9ea28663e85c15`. The native executable has SHA-256 `db815e1c184bf8929162c2934341576239357927996db38645f3586bd1f2e8fe`. The unsigned archive contains 12,707 entries and 12,705 manifest payloads. An independent extraction verified their hashes, all ZIP CRCs and 354 source-matched payloads.

Eight separate invocations of the extracted bundled worker exercised vault creation, checkout and check-in, ECO creation, sync export, reopen and a second vault. The expected competing checkout was refused with an unchanged lock owner. Revision B, one ECO, the quoted reviewer and the revision hash survived the reopen. The second vault started at revision A. This exercises persistence, refusal and packaging using the extracted interpreter.

The extracted application smoke test passed. The stripped-profile worker built exact CAD at 1.1560278772782064 kg, matching the analytic plate mass, and exported STEP and DXF. The six-study replay retained the saved mesh and result identities and assigned four stale and two current dispositions after the recorded input changes. The generated report retained its Development classification.

The exact Windows build passed its focused planing CTest. The full native and repository regression runs have separate live receipts. The qualification remains restricted engineering evaluation.

## Current source census

The recomputed source inventory at `68cb173d294d6c091ff6578aef0cb86489c55a4a` counts 2,123 product sites, 769 controls and 653 scientific capabilities represented by 655 verification rows. The rebuilt Windows executable has SHA-256 `c29a0fa381d654184cd730036a5ccccb142570cc49c388c4fbe5a3fcc9392cdd`. Exact-build workbench replays verified the reflowed vault export, the updated planing presentation and three reference workflows in the coupled engineering panel.

The coupled fixture displayed 41.3 N rigid lift and 41.7 N elastic lift in four iterations. The mechanism sweep reported 36 stations. The environment panel displayed four named case outputs. These are execution and presentation observations from Development fixtures.

| Inventory | Discovered | Scoped evidence | Awaiting scope-matched execution |
| --- | ---: | ---: | ---: |
| Product sites | 2,123 | 390 | 1,689 |
| UI controls | 769 | 352 | 417 |
| Scientific verification rows | 655 | 40 | 615 |

The product inventory also contains 44 frozen sites with a separate not-applicable disposition. The reconciliation preserves the observed source per row.

The current Windows build passed three focused native tests for activation, planing and the enterprise suite. The current exact-source Ubuntu WSL build passed its focused native mass-properties and planing CTests. Its standalone package validation is separate from the verified RC37 runtime overlay. A fresh check of the advisory and PyPI on December 27 found that Pillow 13.0.0 remains the latest published version and the advisory has no patched version. [GitHub advisory](https://github.com/advisories/GHSA-rr9w-vmjp-9cg9) · [PyPI release metadata](https://pypi.org/project/pillow/)

The latest evidence checkpoint is `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_68cb173d_AUDIT_CHECKPOINT_REV2.zip`. The archive has SHA-256 `e8fe2fb692a070fd6b5e1f64d10beb41fecee1e7977a58753b6b74411d7b25c7`. All 57 ZIP entries passed CRC verification and all 55 indexed payloads matched their hashes. The archive contains the current reconciled matrices, RC40 evidence and the preceding consolidated checkpoint.
