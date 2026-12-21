# Native CAD flow boundary refusal

Baseline `483885e` published a conformal RANS result after accepting inlet and outlet picks on the surfaces of a closed solid. The open-flow domain surrounds the solid. The face picker addressed the solid walls. The potential prepass applied the picks during matrix assembly, while its recovery and flux calculations used the generated boundary patches. RANS also used those generated patches.

## Paired replay

The workbench built an exact 420 × 240 × 120 mm rounded plate, used 18 m/s and selected CAD faces 3 and 4. Both face IDs mapped to wall faces in the conformal fluid mesh.

| Observation | Baseline | Repaired |
| --- | --- | --- |
| Run with saved CAD inlet and outlet picks | Published a second study | Refused before solving |
| RANS pressure with CAD picks | All 948 cell pressures identical to the default run | No new pressure field |
| Saved study with the matching input | Recorded as a normal conformal study | Boundary unverified in Results and HTML |
| Default external-flow case after clearing the picks | Available | Reproduced the first default run's exact pressure vector |

The repaired workbench refuses conformal CFD/FEA, native viscous CFD and Python VLM screening when the project carries saved CAD inlet/outlet picks. The native potential solver also rejects legacy override lists. Simulation Setup clears the saved CFD selections as an undoable edit. Structural face selection remains available. Saving and reopening an older project preserves its recorded boundary inputs and study history.

## Verification

Production source `35aabfc2fa7c39ff13d6137c6965ec648cd7acf2` passed four Windows native CTests, 30 Python SDK, report and document tests, a desktop smoke run and repository consistency checks. The rebuilt Windows desktop showed the refusal, the historical warning, and the restored farfield workflow through its normal controls. Ubuntu WSL reran the exact CAD fixture, the saved Windows project import, the three CFD actions and HTML rendering. The default run remained development screening and reached the RANS iteration limit.

CAD ports and internal flow require modeled fluid-domain openings. This change verifies that unsupported picks are refused and records with those inputs are flagged. RC26 predates the repair. Exact-head remote CI and physical acceptance remain open.

The local evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_35aabfc_CAD_FACE_BOUNDARIES.zip` contains 24 entries. ZIP integrity and all entry digests passed. SHA-256 `92f3904cc9bae7ea5ffe324894b5a4d58f9b29adba62f1b7d35ea26c9bfafb54`.
