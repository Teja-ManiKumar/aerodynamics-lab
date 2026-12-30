# Astra native solver endurance and historical lineage

The repair is in local source `2caf99118aa0a4be7f093e065e2abdb1b2ad8839`. This extends the [recovery and study lineage follow-up](ASTRA-F8-RECOVERY-LINEAGE.md) and the [saved study report verification](ASTRA-F8-STUDY-REPORT.md).

## A101 native solve handle retention

With MinGW GCC 16.2 and two OpenMP threads on Windows 11, 20 consecutive conformal CFD/FEA, pressure-fed nonlinear FEA, save, reopen and project replacement cycles raised the process handle count from 141 to 301. Every conformal solve added eight handles. The single-thread control held at 135 handles over eight complete cycles. A minimal Windows process reproduced the growth with a fresh C++ host thread for each OpenMP job. It showed bounded handle use when eight jobs shared one host thread. The control using fresh C++ threads without OpenMP had zero handle growth.

The workbench now keeps one native solver thread for its lifetime. Project replacement cancels and waits for active work before clearing pending results. Shutdown waits for completion and joins the thread. The native regression failed before the repair at 133 warmed handles and 165 after four more solves. On the final build it passed at 142 and 143. It also checked cancellation during project replacement and successful solver reuse afterward. The full Windows native workbench CTest passed in 205.12 s. The 20-test Python document compatibility suite and the contract, registry, master plan, scientific dossier and capability checks passed.

| Workload | Completed cycles | Observed handle counts |
| --- | ---: | --- |
| Baseline, two OpenMP threads | 20 | 141 at startup, 301 at final reset |
| Baseline, one OpenMP thread | 8 | 135 at startup and at every reset |
| Repaired, two OpenMP threads | 120 | 141 at startup, 158 after the first reset, and 162 during the last 74 resets |

The repaired probe ran for 146.99 s and reached a 44.6 MiB peak working set. Sampled private use peaked at 19.6 MiB. These are process measurements for one headless workload on the tested 12-core Intel Core Ultra 7 155U host. All 240 solves retained the expected status and result identities. Each child referred to its own upstream occurrence, and both result digests exactly matched the corresponding baseline results. Open and project replacement cleared live fields. The rebuilt Windows executable also completed a render smoke test. In its captured Results pane, the structural study displayed the upstream viscous CFD study that supplied its pressure loads.

Ubuntu WSL built the same source. Its separate native probe passed six two-thread cycles of conformal CFD/FEA, pressure-fed nonlinear FEA, save and reopen, cancellation during project replacement, and reuse of the same workbench. WSL result hashes repeated within that probe and differed from the Windows hashes. The full WSL native CTest subsequently passed in 838.77 s on the original source and worker inputs.

## Historical project compatibility

The current workbench opened and saved isolated copies of the original RC1 Trainer and aluminum-plate v2 projects. Their project and revision identities and all three complete evidence records survived save and reopen. Independent Python calculations matched the native engineering input digests for both the original and round-tripped files. The trainer's Python screening study remained `NOT_APPLICABLE` for iterative convergence. The plate's nonlinear structural and viscous CFD records retained their respective `CONVERGED` and `NOT_CONVERGED` statuses. No live field was reconstituted from the historical records, and the report payload retained all three study IDs and result digests.

## Evidence and remaining scope

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_2caf991_SOLVER_ENDURANCE.zip` contains 31 evidence files and a manifest. Its SHA-256 is `f1bdf6c1936ead30a7743818758436abc089da05d521749e6ca2c243228e8cdc`. Archive integrity and individual file digest checks passed. The archive includes the failing and passing native tests, sampled process measurements, historical inputs and round trips, and the source-bound Windows smoke frame.

The separate WSL probe archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_2caf991_SOLVER_WSL_PROBE.zip` contains seven evidence files and a manifest with SHA-256 checks. Its SHA-256 is `513c71aee67b89fd19166a75812699c2280c52479a1f2eb8e6655a31f844d1a2`.

The full WSL suite receipt `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_2caf991_SOLVER_WSL_CTEST.zip` contains the configure, build and test log, final CTest XML, source input hashes and test binary hash. Its SHA-256 is `9db725a1a976ebaf907412ed85ff7ad1048f1c4ae34c032f79836a13911b16dd`.

A101 is fixed and regression-verified. The local tally is now 93 verified fixes, 13 partial findings, 10 restrictions and 38 historical findings that retain their original reproduction disposition, across 154 audit records. N06 and F8-04 have additional exact lineage, endurance and historical compatibility evidence within the tested workflows. Larger geometries, longer sessions, additional historical versions and broader target environments remain open. Physical qualification, independent review and release approval remain open. The RC23 Windows ZIP still identifies its earlier production source `1e3850d6b04d5dde69d40645c6bc2ce2c2541bd8`.
