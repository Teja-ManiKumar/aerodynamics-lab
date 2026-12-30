# Local vault action and thermal clearance verification

## A133 local vault requests

The source-bound Windows workbench fixture replayed the same Class-A & PDM Vault inputs against the RC36 and corrected executables' workbench libraries. In the baseline, `Avery QA Chen` completed Init / Inspect. The paired input `Avery "QA" Chen` made the worker exit with status 2. The request builder inserted the reviewer, project title and path directly into JSON text.

Commit `b955e63619305f3b7f52cc181b8a13fa5ee8aabc` uses the existing JSON writer and encodes the filesystem path in UTF-8. The Windows release executable built from this revision has SHA-256 `4c3a9ce41103c940f23e1da245a76f264382cd6f9cb861d48260233743015025`.

In the corrected fixture, Init / Inspect completed with the quoted name. A second replay used a state directory containing `Ω` and completed Init / Inspect, Check Out Lock, Check In New Rev, Emit ECO Diff and Sync Pack. Every captured request round-tripped the quoted name and exact Unicode path. The vault stored the quoted author in revision B and recorded one ECO. The offline `.aeropdm` export contained revision B and that ECO. These are local workbench and worker results tied to the tested source. Independent Windows package and full native regression receipts are tracked separately.

## Bundled thermal and continuous rotor clearance

The [RC37 Windows archive](ASTRA-F8-RC37-OFFLINE-RECHECK.md) was exercised through its extracted Python runtime on a declared two-rotor Development fixture. The verifier checked the interpreter and both loaded module paths against the extracted package. Independent reference distances came from 3–4–5 radial sections and the centers' declared maximum closing distance. The heated case adds diameter, height and mounting-center growth from fixed coefficients and a declared temperature increase.

| Case | Expected minimum interval bound (m) | Observed (m) | Analytical screen at 0.04 m |
| --- | ---: | ---: | --- |
| Stationary | 0.32 | 0.31999999999999995 | Pass |
| Declared bounded motion | 0.02 | 0.019999999999999907 | Insufficient clearance evidence |
| Heated stationary | 0.245 | 0.2450000000000001 | Pass |
| Heated with declared bounded motion | 0 | 0 | Insufficient clearance evidence |

The 16 numerical comparisons passed an absolute bound of `1e-14 m`, with a maximum error of `1.11e-16 m`. The clearance result changed on either side of the static bound using offsets of `±1e-12 m`. The functions rejected a trajectory inconsistent with its declared speed bound and a negative absolute temperature bound. All exercised reports denied physical validation or flight release. The focused source regression passed **24 tests** at `b955e63619305f3b7f52cc181b8a13fa5ee8aabc`. Actual material expansion, motion and rotor clearance require independent measurements.

## Coverage

The scoped matrices now credit **346 of 769 UI controls**, **382 of 2,123 product entry sites**, and **38 of 655 scientific fixture rows**. The inventoried counts are unchanged. These additions cover five previously unexercised vault controls, their product sites, and three independently measured source-function rows. The three clearance implementations were exercised using the exact RC37 payload. The vault controls were exercised from the corrected development source.

The local `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_b955e636_VAULT_AND_CLEARANCE.zip` addendum contains 56 entries. Every payload passed the archive CRC and SHA-256 checks. The archive SHA-256 is `b007ae1e66c25443a19b0400ced4c4d982988a7c3c186b31ecb420b7a4e3181d`. It contains the raw requests, persisted and exported vault data, graphical input traces, numerical comparisons, regression receipt, reproduction scripts and updated matrices. The earlier RC37 evidence archive remains the source of the historical snapshot used by these matrices.
