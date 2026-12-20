# Editable tapered shell and exact CAD

An existing Custom Body Shell opens with its original preview. To author exact geometry, open it as a standalone part and select **Create Tapered Shell Sketch** in the inspector. The tool uses the entered length, maximum diameter, and radial wall thickness to make an editable axial section with two open ends. **Build OCCT Solid** revolves that section about the body X axis. The older preview's length and diameter multipliers are absent from the new sketch. Conversion is explicit and supports Undo and Redo.

The section defines three tapered spans with matching inner and outer stations. Radial thickness is held constant at each station. Minimum dimensions and the radius at the narrow end are checked before conversion. The feature reads the working sketch, so edits change subsequent exact rebuilds. The project saves the authored section and revolve feature. Reopening the project allows that exact solid to be rebuilt from the saved geometry.

| Windows workbench replay | Exact volume (m³) | Exact mass (kg) |
| --- | ---: | ---: |
| 240 mm length, 120 mm maximum diameter, 8 mm radial wall, aluminum | 0.000594282767 | 1.60456347 |
| Saved and reopened, same section and material | 0.000594282767 | 1.60456347 |
| Inner section edited to 12 mm radial wall, catalog CFRP | 0.000855233003 | 1.32561116 |

The locked Open CASCADE worker returned one valid solid for each request. The native workbench mesh was closed and connected. The independently reimported STEP files preserved the analytical volume and center of mass and measured 240 × 120 × 120 mm. Interior, exterior and wall point tests confirmed the open axis and the presence of shell material near both ends. The standalone assembly uses the worker's center of mass and the bounds of the exact mesh, including the actual external diameter.

The edited shell entered the nonlinear structural solver and published a numerically converged screening field. The background mesh integrated 4.308552 kg for the 1.325611 kg solid. The workbench reported `MASS_MISMATCH` and withheld the factor of safety. N03 and UI14 gain exact shell coverage. Exact propeller CAD, broader shell shapes, and qualified structural analysis remain open.

## Verification record

The Windows native CTest passed 1 of 1 in 119.45 seconds on source `04e8f5e3b02c06a3729723668d87159ce7dab466`. All 79 locked CAD and project-assets tests passed. The Windows desktop smoke and five repository consistency checks passed. The interactive inspector was checked through its production ImGui draw path, and the authoring helper, native document lifecycle, worker, STEP reader, and structural solver ran in the headless workbench replay.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_04e8f5e_TAPERED_SHELL.zip` contains 29 entries. Its SHA-256 is `f822686d9d8220e1cf2dc9940f0bb31b47fc3ffa70d512c0d17bbedc05f7c7c1`. ZIP integrity and file manifest hashes passed. Remote CI and a new packaged candidate remain open.
