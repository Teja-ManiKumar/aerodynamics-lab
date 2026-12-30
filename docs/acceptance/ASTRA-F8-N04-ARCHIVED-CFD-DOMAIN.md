# Original N04 quad geometry and CFD refusal

The independent December 15 retest archive includes the original `medium.obj` analysis surface, per-component diagnostics, intersection witnesses and solver history. The replay read those files directly from the checksum-verified archive and ran the RC57 viscous core on the original coordinates, triangles and CAD solid IDs. This is the 57-component, 3,676-triangle quad. The separate five-box fixture covers a different geometry. [Ten-shape fixture scope](ASTRA-F8-TEN-SHAPE-CFD-AUDIT.md)

## Independent volume comparison

Summing oriented tetrahedral volumes from the recorded surface triangles independently reproduced the archived volume for each solid ID. The largest solid occupies 0.000266065444438 m³. It is a lower bound on the assembly's union volume, since component intersections prevent treating the sum as the union. The retest preserved 81 intersection witnesses. The original 32 × 18 × 14 grid represented 0.000000935163135 m³. Its deficit is at least **99.6485%** against the largest solid alone. The archived solve nevertheless reported convergence after 210 iterations and published lift and drag coefficients.

The archived OBJ serializes triangles in solid-group order and stores decimal coordinates. The replay restores the serialized coordinates to native float precision. The archived ordered mesh hash identifies the original dispatch and is recorded separately. The current replay uses the original surface and grouping, with current solver defaults for flow values and budgets. The historical residual history remains separately attributable to the original engine.

## Clean RC57 replay

| Configuration | Represented volume (m³) | Wall area (m²) | Unresolved components | Split bricks | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
| Historical Medium resolution, unaligned | 0.000000935163135 | 0.001284212393 | 49 | 0 | Severe solid-volume underrepresentation |
| Current Coarse | 0.000006449135024 | 0.002862569091 | 55 | 0 | Severe solid-volume underrepresentation |
| Current Medium, aligned | 0.000198047609783 | 0.067639166033 | 48 | 6 | Multiple fluid fragments per brick |
| Current Fine, aligned | 0.000346039482337 | 0.091392691426 | 38 | 22 | Multiple fluid fragments per brick |
| Refined 96 × 64 × 64, aligned | 0.001248707085455 | 0.290204471586 | 0 | 63 | Multiple fluid fragments per brick |

The current unaligned Medium run reproduced the archived represented volume and wall area to the precision recorded in both receipts. All five RC57 results reported false for validity, convergence, numerical admission and domain resolution. The unaligned attempts retained internal force and residual diagnostics. The workbench's normal final-result path withholds a field and study when admission fails. The aligned attempts refused before flow iteration. The finest grid reduced the mesher's volume error to 13.7531% while its wall-area error remained 25.6856%. Sampling every component still left multiple disconnected fluid fragments in individual Cartesian bricks.

The workbench already offers a conformal partitioned route for this quad. Prior runs resolved its split topology for pressure screening, with unresolved convergence and load drift on the tested stationary geometry. The native single-state-per-brick viscous path for this assembly remains restricted. The original discrepancy and the current refusal are reproduced on the actual archived geometry. Scientific-force qualification remains open under N04 and D15. [Original workbench refusal replay](ASTRA-F8-QUAD-VISCOUS-MESH-DIAGNOSTICS.md) · [Conformal flow comparison](ASTRA-F8-QUAD-RANS-CONVERGENCE.md)

The RC57 receipt, paired archived measurements, compiled replay and SHA-256 identities are in `.local/results/astra-f8-remaining/rc57-current/`. Run `replay-n04.py` from the repository root using the locked backend interpreter and the clean RC57 Windows build. It reads the historical archive without editing it and cleans the temporary executable and extracted OBJ.
