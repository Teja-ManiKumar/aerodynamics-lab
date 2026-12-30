# Stock quad conformal flow with separate cut-cell fragments

In **Simulation Setup**, choose **Fine (96x64x64)** under **Conformal Mesh Budget**, then select **Run Conformal 3D Flow**. This runs compressible RANS around the stationary CAD surfaces. The workbench saves a pressure screening study and identifies whether the solve reached its convergence criteria. The results exclude rotor actuator forcing and structural load transfer.

## Mesh repair

The structured viscous solver stores one fluid state per background brick. Medium still refused the stock quad at six split bricks. The conformal solver stores a separate cell and state for each reconstructed fluid fragment. Its mesher partitions the open-face groups, closes each fragment with its own wall faces, and shares each open-face polygon only with its neighboring fragment. It checks fragment volume, summed brick volume, wall intersections and global mesh closure. The separate structured solver still rejects split bricks.

A plane through an oblique synthetic plate divided one brick into two known fluid volumes. Each reconstructed fragment matched its analytical 0.0028125 m³ volume and its vertical centroid. The fragments shared no interior face. The full mesh retained a single connected farfield, and the represented solid volume agreed with the combined-cell calculation.

## Windows workflow

| Check | Fresh stock quad and archived quad shown exploded |
| --- | ---: |
| Background grid | 96 × 64 × 64 |
| Partitioned background bricks | 188 |
| Unresolved components | 0 of 57 |
| Fluid cells | 387,104 |
| Relative solid-volume error | 2.28% |
| Relative wall-area error | 12.47% |
| Maximum relative area-vector closure error | 1.22 × 10⁻¹⁶ |
| Pressure samples | 3,676 |
| RANS iterations and state clamps | 24 iterations, 0 clamps |

Both projects produced identical analysis mesh, computational mesh and solver-output digests. The two saved studies reopened with their partial execution status, nonconverged iteration status and original result digests. The workbench exposes the pressure screening field and withholds integrated coefficients unless its residual and conservation checks pass.

The separate 96-iteration run also reached its iteration limit. Its lift and drag coefficients varied materially between 24, 48, 72 and 96 iterations, with no state clamps. The observed mass, momentum and energy residuals at 96 iterations were 0.00151, 0.00244 and 0.000378. The longer replay supports retaining the screening label. Numerical convergence, grid independence, rotational flow and physical qualification remain open under D15 and N04.

## Verification record

The Windows native CAD suite passed in 108.91 seconds on source `a0378c82d7a1f6733c6c9266eb658364434a3f91`. The engineering AMR and arbitrary 3D solver suites, desktop smoke, and five repository consistency checks passed. The first native run stopped at an existing historical-project save assertion. The sequential rerun completed. The workbench result, independent lineage comparison and reopen replay all use the final source.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_a0378c8_QUAD_CONFORMAL_FLOW.zip` contains 43 entries. Its SHA-256 is `c6daf92f7b1a334f790c683bd062ad2433f5713111c1800e7e1165c520852257`. ZIP integrity and all entry hashes passed. Exact-source remote CI, further host classes and a new packaged candidate remain open.
