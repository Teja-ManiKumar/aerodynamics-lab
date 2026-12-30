# Project thrust ceiling and static operating-point screening

The audit entries N02 and N09 exposed two reproducible errors on source `1c15dad0458d3c71eb4dbf9d821b2c4d52456aa2`. The declared project bench capacity of 89 N replaced the RPM-dependent thrust estimate at every positive selected RPM. The authoritative invention request separately assigned 89 N to each of four installed rotor effectors, allowing 356 N in aggregate. With a 10 N project declaration, the worker returned feasible hover trim and allocated 34.44 N.

Source `35c0b4adc9e6250a72890a95c845597079ec155c` limits the existing static estimate by the project declaration. The invention request carries the project limit separately from the individual catalogue or explicit component bounds. The reduced-order worker includes the shared inequality in trim and every subsequent control allocation, and reports the maximum sum of allocated rotor and jet thrust commands. Where the declared ceiling cannot be interpreted with the supported actuator model, the worker refuses the allocation. The declaration is a user-provided capacity ceiling. The selected-RPM static estimate remains an `UNVERIFIED_ESTIMATE`.

## Paired desktop and worker replay

| Multirotor RPM (89 N declaration) | Baseline thrust, N | Repaired estimated thrust, N | Repaired estimated power, W |
| ---: | ---: | ---: | ---: |
| 4800 | 89 | 75.246329 | 848.838877 |
| 2400 | 89 | 18.811582 | 106.104860 |
| 800 | 89 | 2.090176 | 3.929810 |
| 0 | unavailable | unavailable | unavailable |

The desktop-generated authoritative request retains four 24.5 N individual catalogue maxima and a separate project ceiling. The same requests were run through `scripts/lab_project.py invent-vehicle-sim` on Windows and Ubuntu WSL.

| Project ceiling, N | Baseline trim | Repaired trim | Repaired peak allocated thrust, N |
| ---: | --- | --- | ---: |
| 89 | unscored | feasible | 34.440954742 |
| 10 | feasible | infeasible | 10.000000000 |

The 10 N case allocated 2.5 N to each rotor during trim. Both platforms returned `UNVALIDATED` independent physical evidence. The Python regression covers 10, 40 and 89 N limits, invalid declarations and reversible thrust refusal. The native regression checks the separate aggregate limit, unchanged component limits, a missing component with a positive project declaration, RPM changes and static screening for wing-propeller families. A legacy assertion that bench inputs invariably improve sampled feasibility was replaced with the actual thrust-ceiling invariant.

The complete Windows `native_cad_tests` passed in 161.29 seconds and the corresponding Ubuntu WSL native regression passed in 977.20 seconds. The expanded Windows Python regression passed 26 tests, including the scientific-evidence tests, and three focused Ubuntu WSL tests passed. Five additional Windows acceptance and end-to-end tests passed. Contract, registry and master-plan consistency checks passed. An independent enumeration of the box and shared-ceiling active sets for a four-effector asymmetric wrench problem matched the allocator's minimum weighted residual at 5, 10, 20, 40 and 89 N.

Matched hardware operating maps, installed torque, complete controller qualification and measured flight-condition evidence remain outstanding. N02 and N09 retain their partial disposition because those requirements have no acceptance receipt.

Local evidence is under `.local/results/astra-f8-remaining/alternate-propulsion-operating-point/`, with the frozen observations in `after-baseline-final/` and the repaired requests, results, and desktop probe in `after-shared-ceiling/`.

The local 27-entry evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_35c0b4a_PROPULSION_CEILING.zip` passed ZIP integrity and per-entry digest checks. SHA-256 `c2e0b4527eb2e099b1098f8be4449cb6f3572fc1b8e5eb68bd4ac288d71acfbd`.
