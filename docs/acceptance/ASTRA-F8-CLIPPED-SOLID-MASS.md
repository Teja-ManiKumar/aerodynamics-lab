# Structural mass and gravity for exact single solids

## Failure and repair

Reopening the archived four-blade propeller and running **Nonlinear C3D8 FEA** on the rebuilt B-rep reproduced a mesh mass of 0.720486293 kg for a CAD mass of 0.111410502 kg. The surface triangles represented 0.111205449 kg at the assigned density. The workbench's coarse grid counted cells crossed by the surface at their full volume. The same mechanism had produced 4.308552 kg for the previous 12 mm tapered-shell run, whose exact CAD mass was 1.325611155 kg.

The elastic screening solver now integrates the eight trilinear shape functions over the material inside each background cell of a supported exact single solid. It clips the surface facets to the cell columns and height bounds. The signed projected area integrates the vertical primitives, including opposing contributions from internal void surfaces. The resulting nodal masses conserve the integrated gravity resultant and first moment. The computational mesh digest records the nodal masses. The solver compares the integrated result with independent CAD mass and withholds the factor of safety for cut-cell stiffness.

## Windows workbench replay

| Saved project | Density (kg/m³) | Exact CAD mass (kg) | Integrated mesh mass (kg) | Difference from exact CAD |
| --- | ---: | ---: | ---: | ---: |
| Four-blade fixed-pitch propeller | 1,550 | 0.111410502 | 0.111205449 | −0.1841% |
| Tapered shell, 12 mm radial wall | 1,550 | 1.325611155 | 1.322023604 | −0.2706% |
| Two-blade fixed-pitch propeller with shaft bore | 2,700 | 0.167050867 | 0.166663730 | −0.2317% |

The workbench opened the existing projects, rebuilt the exact geometry, ran the solver, saved a study, and reopened it. An independent signed-tetrahedra calculation using the worker's unrounded tessellation reproduced each mass within 5 × 10⁻⁷ relative and each center of mass within 2 nm. The recorded net vertical load agreed with the sum of 4.5-g gravity and the workbench's assumed elliptical lift. The separate lift assumption remains exploratory. All three study records retained their computational mesh digest, DEVELOPMENT state, and unvalidated physical status.

The sloped tetrahedron regression failed before the repair at 25.390625 kg, compared with its analytical 10.416666667 kg. After the repair, both 4 × 4 × 4 and 7 × 7 × 7 grids matched mass, centroid, and all three components of gravity force and moment. A separate run with the reference mass deliberately increased by 20% preserved the integrated mass and failed the mass-consistency check.

The background stiffness, stress, load transfer, and physical validity remain open. This replay verifies mass and gravity for the stated solids, materials, and solver mode.

## Verification record

The Windows native CAD suite and the engineering AMR and sparse suite passed in 113.22 and 2.00 seconds on source `a56cd3fe1f55546fac90c733dc96006ff483a5a3`. The desktop smoke and five repository consistency checks passed. The first workbench replay still used the full-cell path because the dispatcher included an assumed lift load. The final implementation selects mass integration independently of the eligible elastic study's load source. The original and intermediate outputs remain in the evidence bundle.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_a56cd3f_CLIPPED_SOLID_MASS.zip` contains 32 entries. Its SHA-256 is `947feb1ba2f821301ca481b8aad4a85fec36588f35ceff143d42d82c4a44eb82`. ZIP integrity and manifest hashes passed. Exact-source remote CI and a new packaged candidate remain open.
