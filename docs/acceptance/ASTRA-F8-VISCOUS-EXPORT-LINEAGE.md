# Viscous CFD export lineage

Baseline `1d93261` produced a 4,032-sample viscous volume from a 400 × 240 × 120 mm rounded plate at 18 m/s. The standalone VTK and VTS files contained convergence and development labels. Neither carried the study occurrence, its engineering input digest, or the result digest. The PVD index recorded an input and result digest, but opening its referenced VTS by itself lost both.

Native source `854b4099f2dceac74aed31946e0853931adef12e` binds each of the three files to the exact saved CFD study. The shared workbench check matches the retained field to the project, current engineering inputs, analysis mesh, and recorded result. The legacy VTK header and XML comments carry the occurrence UUID, input SHA-256 and result SHA-256. Each export writes to its own directory.

| Production replay | Result |
| --- | --- |
| Export immediately after viscous CFD | All three files identify the source study and preserve `DEVELOPMENT / unvalidated / NOT CONVERGED`. |
| Export after pressure-fed nonlinear FEA | The legacy VTK file is byte-identical to the first export. Its occurrence remains the CFD parent. |
| Alter the recorded CFD result digest | Export is refused. |
| Edit airspeed before or after geometry rebuild | Export is refused until a new field is solved. |
| Save and reopen the two-study project | The saved source link is intact. Export is refused because the live field is cleared. |

The Windows desktop used the original PVD and volumetric VTK buttons. The three files it created match the newest CFD occurrence displayed in Results & Lineage. VTK 9.6.2 opened the two standalone grid formats and returned identical coordinates and all six arrays across the baseline and repaired files. The PVD XML references a single existing VTS without a fabricated timestep.

Windows and Ubuntu WSL passed the focused workbench replay. The Windows native CAD, industrial extensions, arbitrary 3D solver and engineering-document CTests passed in 256.03 seconds. Eight Python export and packaging tests, the rebuild's render smoke and repository consistency checks also passed.

This verifies export lineage for the retained viscous snapshot. Transient volume export, broader historical migration and independent physical qualification remain open.

The local evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_854b409_VISCOUS_EXPORT_LINEAGE.zip` contains 32 entries. ZIP integrity and every entry digest passed. SHA-256 `501f866a7284b7d30335f5e28ee38ec313bb52e6d6c30700d0c8058a5c2af68d`.

## Archived project replay

The same source opened, saved, and reopened eight disposable project files from RC1, RC14, RC18, and RC20 in Windows and WSL. The files contained 13 study records and included a copy and a fork. All study IDs, recorded inputs, available result and mesh digests, and development states survived. No study history restored a live CFD or structural field. The report request retained every study ID and available result digest.

Two rows stayed current on Windows. The RC1 trainer also stayed current on WSL. The RC14 coupled study's input digest matched on WSL, where the different reconstructed mesh marked it stale. Eight historical part rows carried matching input digests and a different analysis mesh on both platforms, and the desktop indicated an exact-CAD mesh recheck. The other three rows already carried stale inputs. These outcomes preserve the recorded history and show where an older solved mesh cannot yet be confirmed by a new build.

The 57-entry local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_854b409_HISTORICAL_STUDY_REPLAY.zip` passed ZIP integrity and per-entry digest checks. SHA-256 `b1628ec5808f16854565b8f9265b52ac082baf64ef8ec452a54129e7fbdfdab4`.
