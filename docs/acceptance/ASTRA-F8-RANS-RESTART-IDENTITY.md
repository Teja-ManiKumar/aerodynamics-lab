# RANS checkpoint identity and stock-quad convergence replay

Source `e368035` restored RANS state by comparing cell and face counts. A swept-prism control wrote a checkpoint at iteration 2 and continued to iteration 4. It also restored against a mesh with the same counts after a solver cell volume changed by 1%. The regression failed because the altered mesh should have been refused before publishing a field.

New checkpoints bind the retained state to the ordered solver mesh, source surface coordinates and connectivity, and numerical configuration. Same-input continuation can use a larger iteration budget, a different residual stopping threshold or another write cadence. Atomic replacement keeps a partially written snapshot from replacing the prior file. The file version, its source identities and the checkpoint state are checked before publishing resumed results. Version 1 checkpoints can still be inspected. Continuation from a version 1 file is refused because it lacks source identities. Checkpoint use with an initial-state or manufactured-source callback is refused because the callable's numerical behavior has no durable identity in this format.

The paired regression compares an uninterrupted run with a 2 + 2 iteration continuation. Pressure, velocity and density agree exactly. Refusal checks cover a cell-volume edit, a source-surface edit, a changed Mach number and a source callback. The parent canonical test also exercises a changed grid count and a corrupt file checksum. The archived 288-iteration stock-quad file remained readable for inspection. On the rebuilt 387,104-cell mesh the solver refused to restore it with `CHECKPOINT_IDENTITY_UNAVAILABLE` before executing an iteration.

A separate 128-cell Cartesian fixture wrote a checkpoint at iteration 10 on Windows. Windows and Ubuntu WSL both continued it to iteration 20, retaining the same mesh identity and matching every cell's pressure, velocity and density exactly. Each continuation also matched its platform's uninterrupted run. The check applies to the tested Windows and Ubuntu WSL builds and the identical mesh and numerical setup.

Source `4e66d55949f0857d6f0e8756e770da57bcafa7e0` passed all three selected Windows native CTests in 258.18 seconds and the Ubuntu WSL arbitrary 3D solver CTest in 6.70 seconds. The local 25-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_4e66d55_RANS_RESTART.zip` passed ZIP integrity and per-entry digest checks. SHA-256 `1573af7d50604ac7e3accde78b867d956be560212b7930e5e985329b2bb62fdf`.

## Fresh nonzero-speed stock-quad run

An independent diagnostic reused the normal Fine stationary quad geometry at 18 m/s. It started from the solver's ordinary initial conditions with second-order reconstruction and CFL 0.35. The corrected assembly mesh had 387,104 fluid cells, including 26 below 10⁻¹² m³. The output contains a sample every iteration. The diagnostic used stricter stopping limits of 10⁻⁴ so the history could be compared to the original thresholds throughout the 360-iteration budget.

| Quantity | Original residual limit | Final value | Range in the final 48 iterations |
| --- | ---: | ---: | ---: |
| Normalized mass residual | 0.001 | 0.00089456 | 0.00089456 to 0.00093109 |
| Normalized momentum residual | 0.001 | 0.00172910 | 0.00172910 to 0.00178117 |
| Normalized energy residual | 0.005 | 0.00022321 | 0.00022321 to 0.00023251 |
| Lift coefficient | | 0.00215 | −0.00434 to 0.14247 |
| Drag coefficient | | 0.09444 | 0.09444 to 0.16648 |

Zero iterations satisfied all three original residual thresholds. The force history continued to change over the final 48 iterations. This run isolates a fresh low-CFL start after the assembly-coordinate repair. It retains the nonconverged and unvalidated D15 result. Sustained convergence, mesh independence, rotating-flow behavior and matched physical data remain open.

A matched fresh control used default CFL 1.15 and ran 192 iterations. No iteration passed all three original residual limits. The final momentum residual was 0.00347663. The canonical verification executable later reported `restart_v=1 restart_r=1 neg=1` for the checkpoint checks and `all=0` for the dossier. The separate stretched-wing and swept-transonic convergence findings remain open in that report.
