# Stock quad RANS convergence diagnosis and small-cell integration

The stock Fine (96 × 64 × 64) stationary quad mesh has 387,104 fluid cells. Its smallest volume is 3.46035 × 10⁻¹⁴ m³ and 26 cells have volumes below 10⁻¹² m³. The analysis geometry digest, cell count and volume summary matched across the five controlled solver runs. The runs used Mach 0.0520008 and the existing SST and MUSCL configuration, two OpenMP threads, and unchanged convergence tolerances of 0.001 for mass and momentum and 0.005 for energy.

## Controlled solver observations

| Source and solver | Iterations | Normalized mass | Momentum | Energy | State clamps | Verdict |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline, LU-SGS, CFL 1.15 | 192 | 0.002418 | 0.003477 | 0.000606 | 0 | Iteration limit |
| Baseline, point implicit, CFL 1.15 | 192 | 0.001127 | 0.001949 | 0.000282 | 0 | Iteration limit |
| Baseline, LU-SGS, CFL 3.5 | 91 | — | — | — | 169,902 | Nonfinite abort |
| Exact volumes, LU-SGS, CFL 1.15 | 192 | 0.002418 | 0.003477 | 0.000606 | 0 | Iteration limit |
| Exact volumes, point implicit, CFL 1.15 | 192 | 0.001127 | 0.001949 | 0.000282 | 0 | Iteration limit |
| Corrected point-768 | 768 | 0.0168362 | 0.0228391 | 0.00421887 | 0 | ITERATION_LIMIT |
| Corrected overlap-384 | 384 | 0.0426949 | 0.0611618 | 0.0106966 | 0 | ITERATION_LIMIT |

Lift and drag coefficients also continued changing. In the corrected LU-SGS case the last-five-iteration coefficient differences were 0.06447 for CL and 0.00566 for CD. In the corrected point-implicit case they were 0.00719 and 0.00680. The core results are unqualified diagnostic outputs. The stock workbench retains its partial pressure-screening verdict. Higher CFL produced a nonfinite abort, and neither solver met the fixed residual targets. Correcting the volumes changed the matched normalized residuals by less than 10⁻¹⁰. This rules out the volume floor as the principal cause of the observed plateau in these runs. At 768 iterations, point implicit had larger mass and momentum residuals than at iteration 192. The first-order overlap-weighted redistribution trial at 384 iterations likewise exhibited residual growth. Extending the budget or using either of these stabilization alternatives failed the original convergence targets.

## Verified integration repair

In source `4c2d5170fc9c7fb03a106980f69d4a8b7085be5d`, the RANS assembly substituted 10⁻¹² m³ for smaller positive volumes. This inflated integrated volumetric sources and the volume used in the time update, and reduced Green–Gauss gradients. The regression builds a closed symmetry cube with side 50 µm, volume 1.25 × 10⁻¹³ m³ and a uniform mass source of 2 kg m⁻³ s⁻¹. The exact integrated residual is 2.5 × 10⁻¹³ kg/s. The pre-repair test failed the integrated-source assertion. The corrected test passes for both point implicit and LU-SGS, and confirms the density increase for a fixed 10⁻⁸ s time step. The solver now uses the validated geometric volume in gradients, sources and time advancement, consistently with conservative redistribution.

## Verification record

The fully rebuilt Windows native CTest suite passed all 18 tests in 952.44 seconds, including the native CAD suite (111.88 seconds), MMS and arbitrary 3D solver regression. Desktop smoke and the five repository consistency checks passed on source `6eb9141496fa9b38d6556c70b5154ae58b7d3d28`. The initial Computer Use kernel failed at asset initialization on both attempts. The alternate desktop control interface successfully opened the rebuilt application, chose the Fine conformal mesh, ran and displayed its pressure field, and verified the visible CURRENT / PARTIAL / NON-CONV and DEVELOPMENT labels. Saving and reopening retained the same study ID and status. The live pressure field was no longer present on reopen. The saved evidence has 387,104 fluid cells, 188 partitioned bricks and explicit UNVALIDATED status. Its result digest is `c04907ab620921d717974a8effe8a29f8a27c40054e9da85599d5ca068288f91`. The additional hardware and physical qualification requirements remain open for D15, N04 and A08.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_6eb9141_QUAD_RANS_CONVERGENCE.zip` contains 22 entries. SHA-256 `72efc2a4782e0541ad920a4baff7cf15fb4624956d16d4da4ca8a2937b086deb`. ZIP integrity and every entry hash passed. Exact-source remote CI and a new packaged candidate remain open.
