# Quad frame component mass and gravity integration

## N08 component mass

The earlier Windows desktop workbench counted active background hexahedra at full volume. Its default quad frame screen reported 6.169447 kg and assigned all of that mass to CFRP. The same CAD input contains 26 participating components, including four aluminum standoffs.

An independent Open CASCADE check reconstructed the 26 closed components from the workbench's submitted analysis triangles. The component mass sum was 1.10913520380977 kg, including 0.01789396825435 kg of aluminum. The components intersected in 60 pairs, 20 of those across different materials. This establishes a sum of the authored component masses. A physical assembly would need resolved intersections and joints.

For supported structural subsets, the native solver now clips each closed vertical extrusion into the background grid. The horizontal calculation integrates the existing bilinear cap weights and the vertical calculation integrates the linear weights between the clipped heights. The solver uses the resulting nodal masses and explicit component densities for gravity, including in cut cells whose centers lie in void. It records those weights in the computational mesh identity. The numerical method sums overlapping component mass contributions and caps the background stiffness volume at one cell volume. This remains a screening model.

| Effective grid | Baseline mass | Repaired mass | Repaired displacement |
| --- | ---: | ---: | ---: |
| 6 × 12 × 3 | 6.169447 kg | 1.109135 kg | 0.002327 mm |
| 12 × 24 × 6 | 2.930488 kg | 1.109135 kg | 0.004542 mm |
| 16 × 24 × 10 | 2.244137 kg | 1.109135 kg | 0.005503 mm |

The UI and saved study label the calculation as summed component mass. At a 4.5-g load factor, the three-dimensional node loads reproduced the workbench's −48.94605336 N gravity resultant and the independent centroid. A two-material analytical fixture checks mass, first moments, and all three components of gravity force and moment at two grids. The archived quad again returned identical result digests in assembled, exploded, and reassembled views. Save and reopen retained those records.

The displacement varies across all three grids. Stiffness, overlapping CAD, material estimates, joints, and carried loads still limit the result to frame screening. The solver withholds the factor of safety and the assembly surface stress map. Arbitrary topology, mixed-material assembly loading, and physical qualification remain open under N08 and A30.

## Verification record

The evidence is bound to source `126626b0e4f266c8516f561ee78ac4164c4d626f`. Windows CTest passed the native workbench suite in 228.73 seconds and the engineering AMR and sparse suite in 2.84 seconds. The first integration attempt fell back at the finest grid when the old occupancy test missed a partially filled cell. The final path activates cells from clipped component volume, and the capped-grid replay and the analytical regression both pass. Ten report and SDK tests, the desktop smoke and startup frame run, and all five repository consistency checks passed.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_126626b_QUAD_COMPONENT_MASS.zip` contains 36 entries. Its SHA-256 is `7950f0df917750ebcd3618cffa8adbe1488e93e3ae7c04f23018bd7e28c10e07`. ZIP integrity and all manifest file hashes were checked. Remote CI and a new packaged candidate remain open.
