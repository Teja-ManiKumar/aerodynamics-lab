# Reproducible ordering of standalone exact CAD meshes

The preceding [study recheck](ASTRA-F8-EXACT-STUDY-MESH-RECHECK.md) measured the same 432 oriented triangles and source face IDs on Windows and Ubuntu WSL, with different triangle ordering in the Open CASCADE payloads. The ordered native mesh fingerprints consequently differed even though the triangles matched at native float precision.

The native analysis builder now chooses a reproducible triangle sequence for standalone exact parts, preserving winding and face ownership. Welding runs in that sequence. The new mesh identity includes the ordered coordinates, indices, face IDs and solid IDs. The presentation mesh uses the same triangle order, with an explicit mapping to the welded analysis triangles so dropped degenerate triangles cannot shift field values. Decorative overlays remain outside the mapped surface.

## Paired Windows and WSL workflow

The Windows workbench reopened the five-study archived rounded-plate project and rebuilt its exact solid. The original exact study remained current using its recorded legacy mesh identity. A new nonlinear structural solve produced a sixth study with the new ordered mesh digest. A separate interactive desktop run rendered the von Mises field and saved a sixth study whose result content matched the headless result. Both new solves remained development screening results with the safety factor withheld.

| Case | Ordered mesh SHA-256 prefix | Result |
| --- | --- | --- |
| Original Windows exact mesh | `3c73ae7d` | Original mesh identity retained |
| Original Ubuntu WSL exact mesh | `38e0f7b5` | Original Windows result stayed stale |
| Repaired Windows exact mesh | `1ffd7794` | New study current |
| Repaired Ubuntu WSL exact mesh | `1ffd7794` | Windows-authored new study current after rebuild |

WSL opened the Windows-authored six-study file, rebuilt the exact geometry with its local CAD worker and saved a copy. The sixth study returned to current with the same study ID, result digest, analysis mesh and recorded convergence. The older exact study stayed stale because its legacy order differed, and the previous four historical records remained stale. No live field or new solve was needed to recheck the new record. Windows and WSL HTML exports retained the recorded identity and the corresponding effective statuses.

## Permutation and field checks

The archived Windows and WSL plate payloads, two propellers and one tapered shell were each subjected to 16 independently shuffled vertex and triangle sequences with cyclic triangle rotations. All 80 trials on each of Windows MinGW and Ubuntu WSL reproduced their corresponding repaired mesh identity, welded connectivity, face and solid IDs, and triangle mapping. The five reported identities matched across the two builds. The native regression also changes a face ID and a vertex position as negative controls.

A synthetic exact-mesh field regression assigns distinct stress values to two retained triangles around a discarded degenerate triangle. It verifies the correct presentation mapping on a shuffled payload, including with a decorative Gordon surface enabled.

N06 and F8-04 gain cross-platform ordered mesh and study-history evidence for the tested rounded plate. This result covers standalone exact parts whose worker tessellations have the same native coordinates and labels. Different tessellations, other assembly meshes, older solver results with different ordered meshes, broader platform coverage and physical qualification remain open.

## Verification record

The final Windows native CAD suite passed in 155.18 seconds. An earlier final-source attempt encountered a save-and-recovery assertion in the existing autosave test. A rerun with isolated state and temporary directories passed. The Windows desktop render smoke, Windows and WSL permutation probes, paired archive replay, and five repository consistency checks passed. The initial WSL replay failed to resolve its Python runtime, and a subsequent run using the verified executable completed the CAD rebuild and HTML export.

Verified production source `bd4941b2ae5f866e76a4d3b72b35017878e6b37c`, paired baseline `7844174`. Local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_bd4941b_PORTABLE_EXACT_MESH.zip` contains 43 entries. Archive integrity and all file digests passed. SHA-256 `ff5c8ab285a807720258840a2f93eb0b044daf027610dbf54ce81eaea5e52bb9`.
