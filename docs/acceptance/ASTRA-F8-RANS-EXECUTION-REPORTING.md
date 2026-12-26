# RANS execution reporting and stock-quad controls

The execution-reporting repair is in source `0d6bf05591394bf76cb526055397689f6a3332d4`. The baseline C++ probe linked `402774f` and exited 4 on the three expected behavior checks. Its otherwise identical repaired probe exited 0.

| Probe | Baseline | Repaired |
| --- | --- | --- |
| Request GMRES on the analytical test fixture | Returned a valid LU-SGS solution, with pressure and velocity identical to an explicit LU-SGS request | Refused before iterating, with `UNSUPPORTED_RANS_LINEAR_SOLVER` and empty pressure field |
| Turn off interior-face flux verification | Reported the check as verified | Reports the check as unverified. Turning the check off leaves the computed pressure and velocity arrays exactly equal to those of the checked run. |
| Turn off cut-cell redistribution | Reported 64 redistributed cells despite zero redistributed update | Reports zero redistributed cells and a zero redistributed update |
| Four global steps at a fixed 10 ns, with sampling disabled | Reported `CONVERGED` | Reports `TIME_WINDOW_COMPLETED` at 40 ns, with `converged=false` |

The `Gmres` enum value is reserved to preserve existing serialized identities. An invalid value follows the same refusal. A global clock now refuses nonfinite or negative fixed time steps as well as values below the supported update floor or above the existing elapsed-time guard. Completed sampled global studies retain the same status and fields. A current-source replay of the saved 948-cell RC32 case on both Windows and Ubuntu WSL reproduced all four original file contents, the study occurrence and the complete evidence record. Restart, the retained sample arrays, cancellation and default solver behaviors are covered by the selected tests.

## Stock-quad control

The 18 m/s Fine stationary quad had 387,104 fluid cells and the same analysis mesh digest `53ab72a111bd99a5338a4e3213cb6e45bca9eb83d36ac0916816aaef2839984f` as the preceding corrected-mesh replay. The first-order control used LU-SGS, the default CFL of 1.15 and 360 iterations. The diagnostic enforced a stricter stop threshold, 10⁻⁴ for each residual, to retain the history past the original thresholds. The score applies the original thresholds of 0.001 mass, 0.001 momentum and 0.005 energy to every recorded row.

The last 73 first-order steps satisfied all three original thresholds. The final mass, momentum and energy residuals were 0.00035859, 0.00075662 and 0.00008967. Over the last 48 steps CL ranged from 0.12283 to 0.14454 and CD from 0.17702 to 0.19110. These histories establish a residual improvement with first-order reconstruction and continuing changes in integrated forces. Force convergence at nonzero airspeed, mesh independence, rotating geometry and the separate structured viscous refusal remain open under D15.

A two-stage diagnostic reproduced the first-order residual and force trace byte-for-byte. It reconstructed the seven conserved state values from the final pressure, density, velocity and SST fields and initialized a second-order run on the same mesh. In the next 240 iterations, only 51 met the original residual thresholds, with no passing step in the final 48. Final mass, momentum and energy residuals were 0.07107, 0.10322 and 0.01790. The solution remained finite. The warm start did not stabilize the second-order case. These two controls narrow the observed sensitivity to the reconstruction change while leaving the cause of growth unresolved. The desktop retains its existing nonconverged screening disposition for the stock quad.

On 330,814 full cells with full interior neighbours, a linear scalar field with exact gradient `(2, -3, 5)` tested the cell-centred Green–Gauss stencil in isolation. The production midpoint face value gave relative gradient RMS error 2.65760, with 84,220 cells exceeding 1%. Normal-distance interpolation gave relative RMS error 5.52 × 10⁻⁶ and no cells exceeding 1%. Supplying the exact scalar value at each face centroid reduced the error to the range of floating-point roundoff. This isolates an interpolation defect on the selected stretched-mesh cells. The scalar stencil experiment alone cannot predict convergence of the coupled flow solver.

The distance-weighted face interpolation was then linked into a diagnostic build and run on the same quad at 18 m/s, with second-order reconstruction, CFL 1.15 and a 360-iteration budget. No iteration met all three original residual limits. Final mass, momentum and energy residuals were 0.03474, 0.04651 and 0.00870. The lift coefficient still oscillated. The scalar-stencil improvement therefore does not establish a coupled-flow fix, and RC33 retains the production discretization.

The final Windows activation, native CAD, arbitrary 3D and MMS verification tests passed. Ubuntu WSL passed the arbitrary 3D solver suite. The Windows renderer smoke completed. The local 47-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_0d6bf05_RANS_REPORTING.zip` passed complete CRC and per-entry SHA-256 checks. SHA-256 `d2ea81029609bb8ac3530a9fcd99f4feb002e27010a9341dbaecf3de1dd0f99b`.
