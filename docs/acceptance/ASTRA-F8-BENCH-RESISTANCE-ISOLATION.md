# Independent static propulsion and battery resistance declarations

After the shared propulsion ceiling repair, source `35c0b4adc9e6250a72890a95c845597079ec155c` still reduced the manufacturing resistance margin when any bench declaration was active. A maximum-thrust declaration changed calculated battery voltage and hover current even though the resistance declaration, RPM, geometry, mass, wind and load were unchanged.

Source `0f9094f09369f2ddd4cd66c5bb991d612204e419` selects the resistance margin from the presence of a finite positive resistance declaration above the existing input threshold. A thrust-only declaration leaves the resistance and electrical-demand calculation unchanged. The user-declared resistance retains its existing reduced manufacturing scatter heuristic.

## Paired native screening replay

The fixture is the multirotor at 4800 RPM, 12% manufacturing tolerance, nominal resistance 0.022 Ω and zero wind. All three cases report the same static thrust estimate, 69.701862868 N.

| Case | Baseline current, A | Baseline voltage, V | Repaired current, A | Repaired voltage, V |
| --- | ---: | ---: | ---: | ---: |
| No declaration | 15.059708736 | 22.709049963 | 15.059708736 | 22.709049963 |
| 89 N thrust declaration only | 15.026324198 | 22.759503496 | 15.059708736 | 22.709049963 |
| 0.022 Ω resistance declaration only | 15.026324198 | 22.759503496 | 15.026324198 | 22.759503496 |

The new native regression requires the baseline and thrust-only current and loaded voltage to agree, and confirms that the resistance-only declaration still changes the electrical estimate. Ubuntu WSL independently returned the same current and voltage values. These are local model-isolation checks. Physical calibration of the resistance margin and operating points remains unverified.

The first Windows suite reached the Phase 11 teardown and stalled in `std::filesystem::remove_all` while removing a nested Unicode fixture under an unusually long temporary directory. A debugger backtrace confirmed the cleanup location. The test was stopped after 506.34 seconds. The fixture now uses the existing project long-path-safe cleanup function. A separate generated 370-character Unicode file path was created and removed with that routine. The full Windows native regression then passed in 152.28 seconds with scratch state under `.local/tmp/r0`.

The before and after workbench probe results are retained in `.local/results/astra-f8-remaining/alternate-propulsion-operating-point/after-bench-resistance/probe.log` and `after-bench-resistance-fixed/probe.log` respectively. RC29 contains the shared thrust ceiling; this resistance-isolation correction is subsequent source work.

The local 13-entry evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_0f9094f_RESISTANCE_ISOLATION.zip` passed ZIP integrity and per-entry digest checks. SHA-256 `591d1d9fdb254e21ef178ddcdbb934dba9aceda9d84982830d60773990c27d53`.
