# Cross-platform mesh identity for sampled aircraft assemblies

The Windows and Ubuntu WSL workbenches reopened the same stock quad, fixed wing, VTOL and quad with a rotated catalogue motor. The fixed wing matched exactly. The other three used identical triangle connectivity, face IDs and solid IDs but produced different analysis mesh digests.

| Fixture | Coordinate values that differed | Maximum absolute difference |
| --- | ---: | ---: |
| Stock quad | 324 | 1.49 × 10⁻⁷ m |
| Fixed wing | 0 | 0 m |
| VTOL | 1 | 1.16 × 10⁻¹⁰ m |
| Quad with inserted motor | 324 | 1.49 × 10⁻⁷ m |

The quad discrepancy first appeared at the fourth arm and propagated into that station's mounted components. The single VTOL discrepancy was on a propeller blade. Running the same generated-geometry calculations with double-precision sine and cosine, rounded once to mesh precision, removed the discrepancies. The repair uses those evaluations for the radial rotor positions, yaw rotations, and propeller chord and twist. Mesh digests still use the actual native coordinates and ordered connectivity.

The verification matrix covers the four initial assemblies, the 2-, 3-, 6- and 8-rotor layouts, and a 27° tilted VTOL at a different blade pitch. Windows and Ubuntu WSL reproduced every native coordinate bit pattern, face ID, solid ID and triangle index for those fixtures. The cross-platform reopen used the Windows-authored project files.

A new Windows still-air Fine stock-quad conformal study reopened CURRENT on Ubuntu WSL with the saved study ID, mesh digest, result digest and convergence. The older Windows record retained its original digest and reopened STALE where the rebuilt coordinates differed. This check covers recorded lineage and the still-air numerical control. Independent physical qualification and converged nonzero-speed stock-quad flow remain open.

Source `7970158448c4d7d54ee7b1b1ea54dfe2aa92710f` passed three Windows native CTests in 256.33 seconds and the Ubuntu WSL core CTest in 5.20 seconds. The new study is `47bab004-6811-4f4f-81f0-ddf202ab501b`, with mesh `53ab72a111bd99a5338a4e3213cb6e45bca9eb83d36ac0916816aaef2839984f` and result `6da9947d6f5f479790ba1aeb318534e84f6462a56c38e3b5ad138c459b5e4569` on both platforms. RC30 predates this repair.

The local 58-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7970158_ASSEMBLY_MESH.zip` passed ZIP integrity and per-entry digest checks. SHA-256 `ff5d82f3717e1f8861e2fc64bebb9cafd2fc58d941291078a63be9c24bdb71eb`.
