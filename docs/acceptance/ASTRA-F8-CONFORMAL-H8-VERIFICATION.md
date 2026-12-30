# Native conformal H8 element verification

This closes the bounded Section 28 verification of the native conformal linear solid formulation. The independent driver compiled the relevant source entry points and linked the RC55 Release core from `810dda00cd4b0a9d4ee67be035f641c41aa108aa`. The element, material admission, and Phase 6A fixture source files match production candidate `2cdbdc583e7b9344fc663e779133285bef5fb132`. This receipt covers the compiled native operators and the Phase 6A replay.

## Formulation and checks

The native conformal element uses eight trilinear corner nodes, 24 external displacement degrees of freedom, and nine element-local incompatible modes. Each principal natural-coordinate direction contributes one quadratic mode per displacement component. The derivative in the natural direction is proportional to that coordinate. The native mapping uses the centroid inverse Jacobian and the ratio of centroid to quadrature-point determinant for the incompatible gradients. This makes their volume integral zero in the tested elements. This orthogonality gives the constant-strain patch its consistency. The independent reference implements the elastic law as symmetric strain and stress tensors and assembles the corresponding 33-degree-of-freedom stiffness by quadrature. [Taylor, Beresford and Wilson](https://doi.org/10.1002/nme.1620100602) · [Simo and Rifai](https://doi.org/10.1002/nme.1620290802)

The local nine-mode block was positive definite in all five admitted cases. Independent condensation with `Kuu − Kua solve(Kaa, Kau)` matched the assembled native stiffness. All five condensed matrices were symmetric with rank 18, six rigid-body modes, and no additional zero-energy modes at the declared spectral tolerance. The uncondensed rank was 27. Comparing the two bases accounts for the scaling of the quadratic-mode derivatives. Stress recovery uses the negative of the static recovery operator applied to the nodal displacements. The independent reference matched peak von Mises stress, von Mises stress of the volume-averaged tensor, elastic strain energy, and the reported thermal-work contribution. Prescribed free expansion yielded at most `4.65 × 10⁻⁷ Pa` residual von Mises stress in the tested elements.

The native Jacobian admission checks the mapping over the element. The independent fixture check samples an 11×11×11 grid, compares the minimum Gauss-point determinant and confirms rejection of both an inverted orientation and a folded corner. The row-summed translational mass matched a separately integrated four-point-per-axis reference for total mass, all three directional weights and the first mass moment. A displaced and rotated version of the warped element matched the stiffness covariance under the corresponding Cartesian displacement rotation to a relative error of `1.82 × 10⁻¹⁵`.

| Fixture | Stiffness difference from two-point reference | Condition number over nonrigid modes | Element mass (kg) |
| --- | ---: | ---: | ---: |
| Rectangular, ν = 0.33 | 3.43 × 10⁻¹⁶ | 178.52 | 8.748 |
| Affine skew, ν = 0.33 | 4.93 × 10⁻¹⁶ | 202.20 | 8.775 |
| Warped, ν = 0.33 | 4.32 × 10⁻¹⁶ | 267.61 | 8.310492 |
| Warped, ν = 0.498 | 4.89 × 10⁻¹⁶ | 21,135.64 | 8.310492 |
| Rotated warped, ν = 0.33 | 1.99 × 10⁻¹⁵ | 267.61 | 8.310492 |

## Historical fixtures and scope

The production Phase 6A replay gives the Timoshenko cantilever displacement errors `2.2622412366%`, `1.2480023188%` and `0.8335032053%` on the original three grids. The distorted affine patch maximum displacement error is `6.5052130349 × 10⁻¹⁹ m`. All 14 existing refusal and boundary controls passed. [Earlier paired historical replay](ASTRA-F8-STRUCTURAL-ADMISSION-AND-BEAM.md)

Four-point-per-axis integration changed the stiffness of the tested ν = 0.33 warped element by about `0.139%` in matrix norm. This measures quadrature sensitivity on one geometry. Near-incompressible conditioning worsened substantially, and the material guard rejected ν = 0.499 and ν = 0.5. The verified linear thermoelastic formulation uses elementwise uniform thermal strain. Its nine principal modes differ from the Abaqus C3D8I implementation, which also has four volumetric enhancement modes. CalculiX deck export uses the external solver's element designation. The nonlinear voxel C3D8 and clipped-extrusion C3D8 variants use their own formulations and labels. [Abaqus formulation reference](https://docs.software.vt.edu/abaqusv2025/English/SIMACAETHERefMap/simathe-c-incompatible.htm) · [CalculiX element reference](https://www.dhondt.de/ccx_2.20.pdf#page=94)

The receipt supports the stated numerical checks on the native linear conformal element. Broader distortion, convergence, dynamic or near-incompressible performance and physical structural validation remain separately qualified.

## Evidence

The replay sources, raw operator arrays and numerical comparisons are under `.local/results/astra-f8-remaining/rc56-current/`. The numerical receipt `h8-reference-results.json` has SHA-256 `c3c1771eee141ac542ee6272e9014a6df09c64ac1376fc2532081dec779d605f`. The hash-linked source and build receipt is `native-h8-operator-identity.json`. To reproduce, run `replay-h8-operators.ps1` with the matching clean source and Windows Release build, then run `verify-h8-operators.py` with the locked backend interpreter and one BLAS thread.
