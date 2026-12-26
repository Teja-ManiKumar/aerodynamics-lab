# Astra F8 RC37 evidence index

The Windows RC37 package is a restricted engineering evaluation candidate. The original F8 assignment has open requirements. This checkpoint binds the package to production source `bf0ae7e5683d4d69f1a977de814036f38e96b66a`, the observed native binary and independently checked archives.

| Artifact in the workspace | SHA-256 |
| --- | --- |
| `dist/AerodynamicsLab-F8-Astra-RC37-bf0ae7e5-win64.zip` | `4de6e1c4d05677c55ff3d3a958a69ba6dfaf5e5cf07d9d80e5c1243aa2412564` |
| `dist/AerodynamicsLab-F8-Astra-RC37-bf0ae7e5-linux-x64.tar.gz` | `aab98b364108b3322213863b613515ca57f45b37ecfd48f41ddb0a90d6e892de` |
| `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_bf0ae7e5_RC37_AUDIT.zip` | `fc63b08c5137e5ef4d5c40fd920370f83385b42cf793c55e4eabfed81a66584d` |

The evidence ZIP contains 3,201 entries. It passed CRC and SHA-256 verification for every payload. It contains the named baseline, defect register, current matrices, architecture analysis, raw results, remediation and acceptance reports, reproduction guide, Windows and Linux graphical evidence, fixture inputs and validation scripts. Package binaries and source-controlled notes remain separate. The Linux AppDir has a verified WSLg native smoke path. Its bundled CAD path and native Linux installation remain open.

The current register has 184 findings. There are 166 verified repairs, six partial repairs and 12 restrictions. The RC37 inventory logged scoped exercise of 311 out of 769 controls, plus scientific evidence for 35 out of 655 rows. Those counts apply to the recorded inventory and test criteria. The revised backend fixture and isolated worker receipts are complete. The full repository regression at `4351506` was active at seal time. The exact RC37 backend run had one synthetic fixture failure, which is preserved beside the passed targeted retest. Remote CI, the required CAD audit, additional platforms and physical acceptance remain open.

Read the [assignment map](ASTRA-F8-ASSIGNMENT-COVERAGE.md), [Windows package receipt](ASTRA-F8-RC37-OFFLINE-RECHECK.md), [platform and regression follow-up](ASTRA-F8-RC37-PLATFORM-AND-FIXTURE.md), [dependency audit](ASTRA-F8-RC37-DEPENDENCY-AUDIT.md) and [current defect register](ASTRA_COMPLETE_DEFECT_REGISTER_CURRENT.json).

## Revised evidence

The second ZIP includes 30 additional workflow input replays, the full exact eight-recording calibration replay under the documented emulated AVX-512 environment, and the regenerated scientific dossier recheck. It contains 3,517 entries and passed ZIP integrity and payload SHA-256 checks.

The revised archive is `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_bf0ae7e5_RC37_AUDIT_REV2.zip`, SHA-256 `448e87d3d454d0161dc1b179ad794631447bc94a6c5d48cc6921521f2b398a69`. The snapshot above is retained. Current distinct findings are 167 verified repairs, six partial repairs and 11 restrictions. The 341 exercised controls represent scoped evidence against 769 inventoried controls. Both scientist-facing and owner-facing reports retain the remaining scientific and qualification gates. [Extended replay and dossier recheck](ASTRA-F8-RC37-EXTENDED-REPLAY.md)
