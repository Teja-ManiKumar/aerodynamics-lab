# Stock quad viscous refusal and conformal pressure screening

On local Windows source `d0118275c73f46edc260aef4b4dee69e33f83fa4`, the structured viscous refusal in **Simulation Setup** offers **Run Fine Conformal Flow (stationary CAD)** for multirotor analysis geometry. The action selects the Fine conformal budget as an undoable setting and runs the existing fragment-partitioning solver. It preserves the structured viscous settings and the assembled geometry. The panel explains the scope of the stationary pressure screen and shows the structured solver's cell coordinates and geometry diagnostics below the action.

## Windows verification

The preceding source `4564123` refused six split cells on the stock Medium viscous mesh and lacked the contextual action. The rebuilt desktop replay ran 6-DoF flight, selected four views, pressed F4, ran structural screening and pressed F4 again. Both F4 calls displayed the six-cell refusal, and the action was visible without scrolling on the tested 1523 × 906 window. Selecting it meshed 387,104 fluid cells with 188 partitioned background bricks and produced the stationary pressure screen. Results & Lineage showed `CURRENT | PARTIAL | NON-CONV` and `DEVELOPMENT`. The structured settings preserved Medium and the requested rotor actuator disks. The conformal screen excludes actuator forcing and structural load transfer.

The GUI saved and reopened the two-study project with a current pressure-screening record and a stale structural record from the prior revision. Reopening displayed both records and cleared the live pressure field. An independent workbench probe activated the same ImGui button, verified unchanged mesh and project identities, checked that integrated lift and drag were absent, and matched the saved result digest to the desktop run (`c04907ab620921d717974a8effe8a29f8a27c40054e9da85599d5ca068288f91`). The final native CAD CTest passed in 236.73 seconds. The preceding GUI-layout pass also passed the AMR/Sparse and arbitrary 3D solver CTests. Native render smoke and all five repository consistency checks passed.

## Convergence investigation

The core probe used the same 387,104-cell mesh, freestream and SST parameters as the earlier [convergence diagnosis](ASTRA-F8-QUAD-RANS-CONVERGENCE.md). It ran first-order spatial reconstruction and then restarted with the existing second-order reconstruction from the saved 288-iteration state. The longer diagnostic pass used a stricter stop criterion of 10⁻⁴ for all three residuals to observe the evolution beyond the first crossing. These are standalone diagnostic runs.

| Case | Final iteration | Normalized mass | Momentum | Energy | Absolute CL / CD change over the final five iterations |
| --- | ---: | ---: | ---: | ---: | --- |
| First-order, short | 192 | 0.0004404 | 0.0011682 | 0.0001101 | 0.005948 / 0.003829 |
| First-order, extended | 288 | 0.0003717 | 0.0009983 | 0.00009267 | 0.0007773 / 0.001373 |
| Second-order restart, existing residual tolerances | 300 | 0.0004190 | 0.0009875 | 0.0001047 | 0.01644 / 0.02537 |
| Second-order restart, longer observation | 576 | 0.1903 | 0.2677 | 0.04825 | 0.000005030 / 0.00002695 |

The two early stops met the configured residual thresholds. The longer run shows that the second-order threshold crossing was transient. Small force changes near the end also coincided with large residuals. The evidence supports retaining the restricted pressure-screening workflow. D15 remains partial for the original structured viscous solver and for sustained convergence of the stock geometry. Rotating-flow behavior, grid independence, and physical verification remain open.

With the same restart state and CFL reduced from 1.15 to 0.35, all 17 saved residual samples from iteration 336 through 720 passed the original residual limits. The largest sampled mass, momentum, and energy residuals in that interval were 0.0004234, 0.0009154, and 0.0001059. The force coefficients still drifted. From iteration 480 through 720 sampled CL ranged from 0.03751 to 0.05442 and CD from 0.01890 to 0.05110. This diagnostic still reached its 10⁻⁴ stop criterion's iteration limit. It isolates a step-size effect on the residual growth and leaves integrated loads unverified.

Local evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_d011827_VISCOUS_REPAIR_ACTION.zip` contains 27 entries. ZIP integrity and every entry digest passed. SHA-256 `74c608a39ea4bd3cc0179a17ba492570dad59a01a062c5767006121309e48aa3`. RC26 remains the latest independently verified package and predates this source change.

The reduced-CFL diagnostic and numerical check are in `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_d011827_LOW_CFL.zip`. ZIP integrity and the entry digests passed. SHA-256 `970f78b653630d077ad4f5cd99b6c672aa58d9bd471364ef9ae304740c513489`.
