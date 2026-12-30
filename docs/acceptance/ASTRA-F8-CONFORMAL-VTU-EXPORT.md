# Conformal RANS volume export

After running Conformal 3D, open **Results** and select **Export Conformal Flow (.vtu)**. The action writes one volume snapshot from the current RANS study. VTU field data carries the original CFD study occurrence, engineering input, result and mesh digests, pressure reference, and fluid convergence and qualification states. The result can be opened in a VTK reader without the project file.

Baseline `74a1de8` retained the conformal result locally but offered no workbench action for the volume. Its existing VTU writer produced a file for a 948-cell rounded plate, rounded the pressure values to Float32 and dropped a size-mismatched pressure array while returning success. The rounded plate's maximum pressure round-trip difference was 0.0039041 Pa.

Source `6ead1e6dc64846eb0c45fd840965fd496588347f` exports the retained double-precision absolute pressure, velocity, density, temperature, Mach, solver cell volume and volume fraction. The file retains the solver's hexahedral and polyhedral connectivity. The workbench resolves the original CFD occurrence if a later pressure-fed structural study still retains its field.

## Paired and independent verification

| Windows and Ubuntu WSL case | Cells | Polyhedral cells | Exact round-trip field error |
| --- | ---: | ---: | ---: |
| Coarse rounded plate | 948 | 170 | 0 |
| Fine stock quad | 387,104 | 12,852 | 0 |

The stock quad resolved 188 partitioned background bricks. VTK 9.6 read every field value and recovered the recorded study, result and mesh identities on both platforms. The independent oriented-face check found no unmatched edges or nonpositive polyhedral volumes in either case. Its maximum relative difference against the retained solver volume was 0.000237% on the plate and 0.0454% on the Windows quad. The WSL quad's maximum was 0.0148%.

VTK's Volume filter returned different values on some cut cells. For a Fine cell with a solver volume of 2.25 × 10⁻⁸ m³, it reported 5.02 × 10⁻⁸ m³. Use the exported `CellVolume_m3` for integrals based on this solver's control volumes. The direct export continues to carry each solver volume exactly. Both flow cases reached the iteration limit and the outputs identify their development and unvalidated status.

The Windows Results action wrote a readable snapshot for the occurrence visible in Study History. The native probe exported byte-identical files before and after pressure-fed FEA. It refused short or nonfinite arrays, an invalid face index, edited engineering inputs and a project reopened with history alone. Seven Windows CTests passed in 298.14 seconds. Windows desktop smoke and repository consistency checks passed.

The Windows Fine VTU is `.local/results/astra-f8-remaining/conformal-vtu-export/after-fine/field.vtu` (118,489,063 bytes), SHA-256 `1b2d77b67d73de8d2d8e4e50482f4156af37e39f3cc67de07a64fe77733f72bf`. The WSL file is in the corresponding `wsl-fine` directory, SHA-256 `fe9b9d86b6133b234d69274ab5bef5cc85a39d4071c2b7c2481ec4bfcadc0557`.

The local evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_6ead1e6_CONFORMAL_VTU.zip` contains 43 entries. ZIP integrity and all entry digests passed. SHA-256 `9672e24da3f91c64f5280cf2edbf67231c996d686e02d48a94701cbdb6e50558`.

The export covers a retained Conformal RANS volume. Transient and potential-only volume exports, converged stock-quad flow, broader assembly portability, exact-head remote CI and independent physical acceptance remain open. RC27 predates this change.
