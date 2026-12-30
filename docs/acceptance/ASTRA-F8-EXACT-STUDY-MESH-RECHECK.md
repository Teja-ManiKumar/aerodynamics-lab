# Rechecking exact CAD studies after opening a project

The Windows baseline opened a saved 420 × 240 × 120 mm rounded plate with five studies. The latest nonlinear structural study was current when saved against the exact Open CASCADE mesh. Opening the file regenerated the procedural mesh and changed the study status to `STALE`. Rebuilding the exact geometry then reproduced the recorded analysis mesh and engineering input digests, but the study remained stale.

The repaired workbench marks the study stale while its recorded mesh is unavailable. Results & Lineage and the HTML report explain that an exact CAD rebuild can check the mesh. This pending check survives Save and Open, version restore and crash recovery. An exact rebuild returns the study to `CURRENT` only when the authoritative analysis mesh and engineering inputs match the original record. A design edit clears the pending check. Historical stale records remain stale.

## Paired Windows replay

| Step | Baseline | Repaired |
| --- | --- | --- |
| Open the saved five-study project | Exact study became stale. | Exact study became stale and showed the rebuild instruction. |
| Save a copy and reopen before rebuilding | Exact study stayed stale. | Exact study stayed stale and retained the pending check. |
| Rebuild the exact Open CASCADE solid | Exact study stayed stale after the mesh matched. | The same study returned to current with its recorded convergence and result digest. |
| Inspect the other four studies | They stayed stale. | They stayed stale and retained their pressure-source records. |

Computer Use performed File > Open, checked Results & Lineage, selected **Build OCCT B-Rep**, and saved the disposable copy. The study stayed in history throughout. It returned to current without launching a structural solve or restoring a live field. The two headless workbench exports independently verified the stale report warning before rebuild and the original study record after rebuild.

The native regression checks a mismatched rebuilt mesh, exact matching, a historically stale control with the same mesh digest, and a design edit followed by a return to the old inputs.

## Ubuntu WSL replay

A new WSL-authored exact study returned to current after saving, reopening and rebuilding its recorded mesh. WSL also opened the archived Windows project and kept its exact study stale after rebuilding a different ordered mesh from the same engineering inputs.

An independent comparison of the two Open CASCADE worker payloads found 442 vertices and 432 triangles in each. All 432 oriented triangles and their source face IDs matched at native float precision after sorting the triangles by their vertices. The index arrays differed in order. The study check uses the ordered mesh identity used by the original solver, so the Windows result kept its stale status on WSL. The evidence does not establish that solver fields indexed by triangle are portable between those orders.

N06 and F8-04 remain partial. Additional source versions, CAD geometries, cross-platform exact mesh identity and broader platforms remain open.

## Verification record

The Windows native CAD CTest passed in 298.04 seconds. The desktop smoke test and 26 Python document and asset tests passed. The Python document validator accepted the saved pending record. The contract, registry, master plan, scientific dossier and capability matrix checks passed.

Verified source `23c2cf97d0a4448c4f175e5d05ace87eb675f09c`, paired baseline `d579d9b`. The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_23c2cf9_EXACT_STUDY_MESH_RECHECK.zip` contains 48 entries. Archive integrity and all entry digests passed. Archive SHA-256 `d64428aefd413b7b6180217d738b8d73d646c2f91f091c606a8f22e1bde583a3`.
