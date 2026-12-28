# RC57 Windows project creation and exact CAD rebuild

The clean Windows native executable at `12ae2844cfb0687d11e6574c6db4f90f8010b2ac` ran in a disposable profile. Its SHA-256 was `6d86069782c8cb99520ca7dcfda8ead177f9e437fdf0d7db30fd2a023c4ac79a`. The application provided the template picker, engineering controls and native Windows file dialogs used in the replay.

1. Ctrl+N opened the five-card picker. Blank / Custom OCCT Part created a 240 mm rounded plate. The inspector's length step changed it to 245 mm and advanced the project to revision 2.
2. Build OCCT Solid produced one valid B-Rep solid with seven faces and 296 display triangles. The CAD worker reported `0.20579961515866632 kg` using the CFRP catalogue density of `1550 kg/m³` and labeled the result `UNVALIDATED_CUSTOM`.
3. Ctrl+S opened Save As. Saving as `RC57 Plate Ω.json` retained the original project ID and revision 2. The document contains the dimensions, rounded-plate selection and material. Returning to the picker and choosing Fixed-Wing Aircraft displayed a separate Fixed-Wing Trainer project.
4. Ctrl+O reopened the saved rounded plate with the same project ID, revision, dimensions and material. The viewport initially drew the parametric representation. Build OCCT Solid restored the exact representation, again with seven faces and 296 display triangles. The workbench displayed the same rounded mass of 0.206 kg.

The rebuilt STEP reimported as one valid solid spanning 245 × 48 × 12 mm. The nominal stadium volume after subtracting the 8 mm radius bore is `0.00013277394526365572 m³`. The reimported volume differs by `1.06e-18 m³` from that reference and by `4.80e-12 m³` from the analytic calculation using the serialized float dimensions. The DXF contains a circle and the expected section and end markers. Its dimensional interchange was outside this replay.

The six application screenshots, saved project, rebuilt STEP and DXF and file hashes are in `.local/results/astra-f8-remaining/rc57-current/foreground-evidence/`. `foreground-cad.json` includes the initial worker values read before exit. The app retired the transient worker JSON files at shutdown. The scratch profile was removed after the process exited. `foreground-cleanup.json` records that check.

This supplies scoped evidence for assignment §§38, 82–83 and 129–130. The replay exercised two picker cards, one engineering parameter, the three project shortcuts, a Unicode path and one end-to-end CAD workflow. The remaining template activations, input and command matrices, workflows and visual coverage are open.
