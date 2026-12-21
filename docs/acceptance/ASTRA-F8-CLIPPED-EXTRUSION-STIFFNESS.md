# Elastic stiffness over clipped extrusion cells

The nonlinear elastic solver already used the occupied volume of each clipped extrusion cell to assemble gravity. It multiplied full-cell stiffness and internal force by the volume fraction. That approximation spread the material over the cell and changed the response to bending and shear. A gravity-loaded triangular extrusion isolated the difference by using the same H8 mesh, material and supported nodes in a separate SciPy assembly that integrated over the occupied triangles.

## Numerical comparison

| Material and background grid | Baseline displacement error | Repaired displacement error |
| --- | ---: | ---: |
| 68.9 GPa, 3 × 3 × 2 | −52.30% | 4.30 × 10⁻⁹ relative |
| 68.9 GPa, 6 × 6 × 2 | −18.86% | 1.85 × 10⁻⁸ relative |
| 68.9 GPa, 9 × 9 × 2 | −11.57% | 1.29 × 10⁻⁸ relative |
| 200 GPa, 3 × 3 × 2 | −53.72% | 4.38 × 10⁻⁹ relative |
| 200 GPa, 6 × 6 × 2 | −18.96% | 1.92 × 10⁻⁸ relative |
| 200 GPa, 9 × 9 × 2 | −11.62% | 1.34 × 10⁻⁸ relative |

Strain energy differed from the independent reference by up to 16.36% on the baseline and 2.42 × 10⁻¹⁰ relative after the repair. Both builds integrated the correct masses of 84.375 kg and 245.3125 kg, with total vertical gravity loads of −843.75 N and −2,453.125 N. The support changes with grid spacing under the standard root fixture, so the table compares each grid with its own reference.

The repaired Total Lagrangian elastic path integrates the tangent stiffness, internal force, and energy over the clipped cap triangles and the occupied extrusion height. Full cells in this path use three-point Gauss integration along each axis. Each new study records a computational mesh digest that incorporates the cut-cell quadrature. The independent reference uses small-strain elasticity at displacements small enough for the finite-strain correction to be negligible in this comparison.

## Desktop replay

The Windows desktop opened a disposable copy of the archived aluminum plate, built its exact Open CASCADE solid and ran **Native Nonlinear C3D8 FEA**. Results & Lineage showed a completed and converged study and the rendered stress field. The result banner showed `UNQUALIFIED` and `FoS=Unavail`.

A headless replay of the workbench's normal CAD-worker and solver entry points independently saved and reopened the same exact-solid case. It preserved all five study occurrences and identified the new study as `C3D8_TotalLagrangian_ClippedExtrusion` in the exported HTML. The new study integrated 28.56972644 kg and reported a peak stress of 0.02709696 MPa. The reopened project restored the study record with no live stress field.

Two exact propellers and a tapered shell served as non-extruded controls. Each retained its prior eight-point stiffness rule and occupied-volume mass integration. The three cases reproduced their tessellated masses and their 4.5-g body loads, and each saved and reopened its screening result.

A30, N03 and UI14 remain partial. The new elastic integration covers recognized straight extrusions. General curved solids and assembly boundaries still use screening stiffness, and physical stress and displacement validation remain open.

## Verification record

The Windows MinGW native CAD and engineering AMR and sparse CTests passed in 254.85 and 2.26 seconds. The engineering AMR and sparse CTest also passed on Windows MSVC in 5.03 seconds and Ubuntu WSL in 1.74 seconds. The first final-source Windows CAD run stopped at a legacy material project save-and-reopen assertion. The rerun with a fresh isolated state and temporary directory passed. The Windows desktop smoke test and the contract, registry, master plan, scientific dossier and capability matrix checks passed.

The paired baseline was `6a5e7e2`. Verified production source `e1cce63fad50ddf91dd97973b165531690f270e2`. The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_e1cce63_CLIPPED_EXTRUSION_STIFFNESS.zip` contains 41 entries. Archive integrity and every entry digest passed. Archive SHA-256 `178b2e2f31e001e430c46efab19b42e9ce9e11b4fbeed9b7562bf1bb2d7f23c9`.
