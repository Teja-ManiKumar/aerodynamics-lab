# Timed conformal volume export

Source `319b8ca59ba4607784e00cd38e451a738b691984` adds **Run Conformal Transient Flow** in Simulation Setup and **Export Transient Flow (.pvd)** in Results. The standalone workbench advances the compressible RANS solver on an adaptive global clock and retains the actual states at steps 4, 8 and 12. The PVD collection indexes three unstructured VTU volumes. Each carries absolute pressure, density, temperature, Mach, velocity, cell volume, step, elapsed SI seconds and the original study, result, analysis mesh, computational mesh and time-series identities. The desktop records `COMPLETED` and `TIMED` for the elapsed window. The study, HTML and VTUs carry DEVELOPMENT and UNVALIDATED qualification, with steady convergence `NOT_APPLICABLE`.

The solver bounds retention at 64 samples and 64 MiB of sampled fields. The timed action uses stationary geometry and no structural solve. The exporter requires a current source record and rechecks the series hash. Exports from edited inputs, modified fields, cancelled runs, unsupported clock configurations and reopened metadata without retained arrays are refused. Completed output is published as one directory. A timed pressure frame cannot supply the standalone structural action as a steady load.

| Check | Observed |
| --- | --- |
| Windows and Ubuntu WSL workbench fixture | 948 cells, identical 4/8/12 arrays and PVD index, elapsed times `2.51764945594848e-6`, `5.0498078355322375e-6` and `7.592607283448256e-6` s. The largest first-to-last pressure change across cells was `2206.8390392679867` Pa. |
| Timed field and mesh SHA-256 on both platforms | `4b64e16b0cef44bb4a92617f4c277e8c5bc23675da50fa727390e5debf695587` |
| Result SHA-256 on both platforms | `25773dd3bc78b717d0e6d936da057df46128da82a08273d2add2bed498b36028` |
| PVD SHA-256 on both platforms | `c04dc52afa5aea94fb20e4662ff663684db0f6f0e3c3fe5db1efb091ec658cf7` |
| Independent VTK verification | Every field and time from each of the six paired VTUs matched its recorded solver array exactly. Both HTML reports retained the field digest. Reopening preserved study identity and withheld re-export. |
| Source-bound Windows desktop | The Results panel showed `CURRENT`, `COMPLETED`, and `TIMED`. The exact plate produced three readable 2,184-cell VTUs through the Results button. The last time, `6.911057495691606e-6` s, matched the project recovery record. |

The solver regression compares every sampled array against separate solves stopped at the respective step. It also covers a non-multiple final interval, altered field identity, cancellation, steady-clock refusal, budget and refusal to overwrite. Contract export, registry reconciliation and generated plan checks passed.

This addresses the bounded stationary time-series export portion of N06. Stored field arrays still require an active session for re-export. Longer runs, moving geometry and rotors, restart of a sampled history, other geometry and historical sessions, additional native platforms and scientific validation remain open. The timed startup is too short to establish converged quad loads.

The three Windows CTests passed in 301.00 seconds. The WSL native solver CTest passed in 4.10 seconds, followed by the linked workbench and VTK comparison. The 46-entry local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_319b8ca_TRANSIENT_VOLUME.zip` passed complete integrity and per-entry SHA-256 checks. SHA-256 `a3b9fda55a34183a6eec65f061ba0fd9b4041c15dd6640eaa09532ffe05be747`.
