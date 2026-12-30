# Quad frame screening and presentation invariance

## D01 archived quad replay

The Windows workbench reopened the audit's original `Quad sample 2.json`. The baseline reproduced the 57-solid assembly, including 47 solids without explicit assignments. Assembled, exploded, and reassembled views retained one input digest and one analysis mesh digest. All three nonlinear FEA requests refused with `INCOMPLETE_STRUCTURAL_PARTICIPATION_MAP`. The earlier source could only verify geometry invariance on this quad because it produced no structural result.

The multirotor template now classifies each generated solid at its point of construction. The stock quad has 26 participating plates, standoffs, and arm solids. Its other 31 solids are outside the frame screen, including fastener heads, battery, strap, avionics, speed controllers, motor components, and propellers. Frame members use the selected catalog material and standoffs use catalog 6061-T6. The participating material values are estimates. Unassigned added structural solids still block the run.

The nonlinear frame workflow applies scaled body gravity and uniform thermal loading with the default root support. It withholds joint reactions, carried-component forces, rotor loads, pressure transfer, assembly surface stress, and factors of safety. The startup quad and new multirotor projects select Total Lagrangian elasticity. For the archived project, the replay explicitly selected that law in Simulation Setup because the archived composite damage law is unsupported for this mixed-material frame. Conformal 3D retains its exploratory fluid result on the tested input and reports the structural participant as unavailable.

On the repaired source, the archived quad completed 6-DoF replay before the trajectory was cleared. The three presentation states then produced identical engineering input and analysis mesh digests and the same structural result digest `26fb4f6e0b51b8c60f96c3fbf6dfcbe881e2958ce0d1c113b6571f5fc9613a71`. All three runs used 120 elements and reported 0.0023330494486415 mm maximum displacement and 0.1279882299635 MPa peak von Mises stress. Save and reopen preserved all three result records. The actual Simulation Setup panel displayed the frame scope and material caveat. A fresh quad produced the same numerical values under its own engineering input identity.

## Mass and applicability

The stock frame screen integrated 6.169447 kg versus a 1.109135 kg geometric reference. The lumped assembly design mass was 3.512 kg. The screen reported `GROSS_MESH_MASS_MISMATCH_UNQUALIFIED`, and the absolute stress and displacement values are unsuitable for engineering decisions. The frame loads were confirmed to equal the integrated mesh mass times the configured acceleration.

A separate core probe increased the grid from 6 × 12 × 3 to 12 × 24 × 6 and then to the effective cap of 16 × 24 × 10. Integrated masses decreased from 6.169447 to 2.930488 to 2.244137 kg. The capped grid still integrated 2.02 times the reference mass. N08 remains restricted for mass representation and assembly loading. The earlier D15 viscous mesh refusals remain open.

## Verification record

Windows native CTest passed 1 of 1 in 110.45 seconds on source `86b9b81f076fd504c3a57bc97ed901c679e3ad12`. The earlier regression identified the need to preserve fluid-only Conformal output. The final suite verifies that behavior alongside the frame screening. The rebuilt desktop smoke test passed. A separate startup smoke test ran the default nonlinear command and persisted one converged frame screening record with the factor of safety unavailable. Contract export, registry, master plan, scientific dossier, and capability matrix checks passed.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_86b9b81_QUAD_FRAME_SCREENING.zip` contains 28 entries. Its SHA-256 is `927ed4e9249ecf0c112c8a75bae1cfb7325fab36e0750513da3b4f37508bab94`. ZIP integrity and the file manifest were independently checked. Remote CI and new packaged-candidate verification remain open.
