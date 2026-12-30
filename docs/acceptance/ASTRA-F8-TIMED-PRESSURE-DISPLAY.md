# A124 · Saved transient pressure in the desktop

Engineering source `77141214cdce3053a2bc281cb61e96eb76631bf8`. Sections 90–92 and 119. The two historical Transient observations in the RC20 control matrix refer to the retired slider and fallback. The replacement uses a single time selector in Results and in the CAE workflow.

## Reproduce and compare

1. Open an isolated copy of `original.json`. Build the exact rounded plate with the local OCCT worker. The reproduced surface has seven faces and 296 display triangles.
2. Open Results and replay the saved timed study. Wait for the current completed timed record. RC34 offered a transient export but disabled playback and reported “No Transient Data.” The archived screen and text capture that conflict.
3. Select each retained time. Step 4 showed a Cp range of −3.72 to 3.87, step 8 showed −6.78 to 7.08 and step 12 showed −9.27 to 9.68. The post-processor and Results reflected the same step. Final-state overlays disappeared for earlier samples and returned with Final result.
4. Export while viewing step 4. Compare the PVD and three VTU files with the prior RC32 export. Each file matched byte for byte. The independent VTK reader confirmed 2,184 cells per step, the original study and field identities, times and unvalidated status. The export is the full retained sequence.

The development desktop executable SHA-256 was `2e37b3a6fd20f59c023522341475226d43cb278ee41c4bf5b438fa1a8eae8298`. The fixture digest was `88d8c32e8393893cc7e7b8dbd70d1e1fd7b058a0e2c7a67af5f62b21f342f5e6`. All ten changed compilation inputs matched the committed files after Git line-ending normalization.

## Numerical scope and regression

Each analysis triangle retains its wall-adjacent cell. The display computes Cp from that cell's pressure minus the reference pressure, divided by the solver’s reference dynamic pressure. It uses the CAD presentation correspondence and vertex averaging. The independent test compares the first mapped coefficient with a calculation from the raw pressure, reference density and speed to an absolute tolerance of 0.00001. It checks that scalar bounds and colored vertices change, rejects bad indices and stale inputs, restores the final field, preserves history, and compares repeated exports. The same coefficient representation is used for the last retained step and the final timed field. Bounded panel values used for loads and the saved result digest are preserved.

The focused Windows and Ubuntu WSL CTest pairs passed `native_cad_tests` and `engineering_arbitrary_3d_solvers`. The screen evidence belongs to the Windows development executable. This verifies software presentation on a short stationary calculation. Mesh convergence, wall-pressure accuracy, longer runs, moving geometry and independent physical qualification require separate evidence.

The scoped evidence archive is `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_77141214_TIMED_PRESSURE.zip`. ZIP integrity and all 42 payload digests passed. SHA-256 `a2d73de7604f782e568caa638521d0d7d7153853baf0f0954fb02377afeb6d98`. The RC34 backend XML in this archive applies to the earlier package source.
