# Study status after a change in analysis mesh

## A112 studies from a replaced mesh appeared current

The Windows workbench ran Conformal 3D and a pressure-fed nonlinear structural study on a 400 × 240 × 120 mm aluminium rounded plate. The coupled record was `NOT_CONVERGED`. The structural child reported `CONVERGED` and retained the exact study ID and result digest of its upstream pressure source. Both were development results.

The local Open CASCADE worker then built the same preset with the same engineering input digest. Its delivered analysis mesh had a different digest from the procedural mesh. In the baseline, the workbench cleared its live fields but continued to label both procedural studies `CURRENT` in study history, the project file and the HTML engineering report. A third, pressure-free structural study ran on the new mesh and also appeared current. Opening its saved project regenerated the procedural mesh, and all three records still appeared current.

The native workbench now checks each current study's recorded analysis mesh during rebuild, including rebuilds with no live fields. The same saved status feeds Results and HTML reports. Older records without a mesh digest continue to use the engineering input identity.

| Stage | Repaired project and HTML status |
| --- | --- |
| Two studies on the procedural mesh | Both current |
| Adopt the exact Open CASCADE mesh | Both stale |
| Run structural analysis on the exact mesh | Two stale, new exact study current |
| Reopen the saved project and regenerate the procedural mesh | All three stale |

The paired runs produced identical scientific result digests for all three studies. The two historical procedural records retained their upstream link and numerical convergence states. The exact-mesh record had no upstream pressure link. N06 and F8-04 gain one larger, source-bound workflow with a mesh transition. Additional historical versions, longer sessions and broader geometry and platform coverage remain open.


## Verification record

Windows native CTest passed 1 of 1 in 111.13 seconds on source commit `2cad58d35d606cb4901149f8d27ad8f3362ef636`. The regression covers a mismatched saved mesh with no live field and a matching saved mesh in the same project. The first build also changed a legacy no-digest status during a presentation-only rebuild. The final build covers the mesh transition and preserves that legacy behavior. The ten report renderer and SDK tests passed, the rebuilt desktop smoke test exited successfully, and all five repository consistency checks passed. A separate full run failed at the F6 save/open check. Isolated F6 save/open passed with both temporary path lengths, and the final full suite passed from the shorter workspace path.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_2cad58d_STUDY_MESH_IDENTITY.zip` contains 42 entries. Its SHA-256 is `f3b796b0bc542564007203d2f873b714b279d1320647ba7154f29d817e745fdf`. ZIP integrity and individual file hashes were verified. The archive contains the paired workbench runs, saved projects, worker-generated HTML and test receipts. Remote CI and a packaged-candidate replay for this source remain open.

## RC57 scientific content controls

The clean RC57 core and workbench libraries passed 25 linked fixture controls. The 23 scientific changes each altered the appropriate content identity. They cover interior mesh position and connectivity, displacement, stress, strain, flow velocity and temperature, boundary conditions, material properties, model parameters, timestep, field units and support, upstream pressure provenance, and trajectory timestamps, position, quaternion, velocity, angular velocity, battery histories and termination. The fixtures change one field at a time and preserve unrelated sample counts and extrema. Repeating the same study content in a new cache and changing only playback state each preserved the content identity.

The exact RC57 Windows native suite also exercised removal of a stale result after an interior mesh edit, retained engineering identity through presentation changes, and preserved saved request, mesh, boundary and result identities after reopening. This closes the Section 30 controls at the tested boundaries. Section 29's broader completeness review across scientific outputs and historical formats remains open.

The eight-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_12ae2844_SCIENTIFIC_CONTENT_CONTROLS.zip` contains the compiled-driver source, raw identities, Windows native test receipt and numbered ledger. Its verified SHA-256 is `fdfbc5df9b038abfdd4a951c71a41840858f2a12d6dca0821aeffe11b812a7c1`.
