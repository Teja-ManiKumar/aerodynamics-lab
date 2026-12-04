# Updated repository assessment — 3 December 2026

## Scope

GitHub was checked through the GitHub connector. Remote main is `984b73624e9505ea0bec0eb6ad7647ca063651a5` (PR #196). PRs #188–#196 are merged. [Main CI run 46707711655](https://github.com/god88844-hub/aerodynamics-lab/actions/runs/46707711655) succeeded in all five jobs: python-tests, desktop-foundation, windows-worker, web-build, packaged-app. The last job exercises the legacy Docker/web application, not native installer acceptance. The GitHub Releases collection was empty at inspection.

The local checkout is `05f76e9f2869907a4c42baba257831cf5d59e318`, two commits beyond main, on `feat/cpp20-industry-engine`. This branch was absent from the remote branch inventory. The local-only diff is 144 files, 37,968 insertions and 342 deletions. Remote CI cannot be attributed to these additional changes.

This is a source/evidence review with focused executable probes. It is not an exhaustive proof of all code, a fresh complete build, an independent aircraft validation, or a GUI usability study. No application source or plan was changed. Reproduction programs were compiled in `.local/tmp/`.

## Improvements that deserve credit

The merged updates contain real implementation, not just plan entries: OCCT BRepCheck/ShapeFix, persistent face-reference handling, sketch/surfacing operations, XCAF assembly exchange, fastener and harness calculations, laminate calculations and CAM output, 3D VLM and conceptual sizing, finite-element stiffness/mass assembly and modal eigensolution, iterative two-way static FSI, nonlinear trim and CARE LQR, 15-state estimation, MAVLink codecs, revision/ECO/BOM workflows, autosave and packaging scripts. See [PR #189](https://github.com/god88844-hub/aerodynamics-lab/pull/189), [#190](https://github.com/god88844-hub/aerodynamics-lab/pull/190), [#191](https://github.com/god88844-hub/aerodynamics-lab/pull/191), [#192](https://github.com/god88844-hub/aerodynamics-lab/pull/192), [#193](https://github.com/god88844-hub/aerodynamics-lab/pull/193), [#194](https://github.com/god88844-hub/aerodynamics-lab/pull/194), [#195](https://github.com/god88844-hub/aerodynamics-lab/pull/195), and [#196](https://github.com/god88844-hub/aerodynamics-lab/pull/196).

An external OpenFOAM/CalculiX execution helper also exists in `embedded_3d_cfd_fea.py`, with an explicit missing-executable result. Therefore the older proxy in `rotorcraft_vtol.py` is not proof that the entire application lacks external execution. Each route needs its own accurate status.

## Confirmed remaining findings on remote main

### 1. Critical: physical acceptance can be granted to built-in sample data

`ingest_and_audit_physical_evidence` defaults to built-in CSV, `reported_physical_measurements`, and `holdout`. Any nonempty reviewer string can lead to physical acceptance. Reproduced using only `{'external_reviewer_signoff': 'arbitrary text'}`: 10 samples, `PASS_PHYSICALLY_VERIFIED_WITH_SIGNOFF`, `physical_validation_accepted=True`, blockers empty. No external measurement or receipt was supplied. Source is unchanged between main and local HEAD. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/physics/validation/physical_evidence_pipeline.py#L29)

### 2. Critical: acceptance can coexist with an error blocker

With ten samples, nine exact predictions and one error of 1.75 at tolerance 1.0, the same function reports 90% coverage and physical acceptance while retaining `max_abs_err 1.750 out of bounds` in blockers. The blocker uses a 1.5-times tolerance threshold, while the verdict branch rejects above 2.0 and otherwise allows 90% coverage plus a reviewer string. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/physics/validation/physical_evidence_pipeline.py#L94)

### 3. Critical: CAM drilling bypasses collision checks

Reproduced `contour_2_5d_g41` with a clamp at (70,45) mm, radius 3 mm, height 14 mm, and a hole at the same coordinates, depth 6 mm. Result: `collision_free=True`, `collision_alerts=[]`. Linear `_move` calls check clamps, but G83 is appended directly. G02 helices are likewise appended outside that checker. This is a demonstrated false-clear result for the drilling operation; machine-specific postprocessing and full tool/holder/fixture swept-volume verification remain separate requirements. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/geometry/cam_manufacturing.py#L219)

### 4. High: coupled-wing convergence does not establish mesh-independent loads

For `run_two_way_fsi_wing({'n_elem': n})`, changing only n gave:

| Elements | Elastic half-wing lift N | Reported converged |
|---|---:|---|
| 8 | 84.081 | true |
| 16 | 56.432 | true |
| 32 | 34.017 | true |

The change is about 60% from the first to last mesh. This demonstrates severe resolution sensitivity in this case, not which value is physically correct. The status describes fixed-point convergence, not discretization convergence. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/physics/structures/wingbox_fea_fsi.py#L433)

### 5. High: flutter results include an unqualified heuristic fallback

The named p-k routine uses one reduced-frequency estimate at each speed and a 0.55 aerodynamic matrix multiplier. When divergence was not located in the sweep, it bounds flutter using `div_speed_m_s * 0.88`. These estimates need explicit labeling and reference validation; they do not establish a general flutter clearance. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/physics/structures/wingbox_fea_fsi.py#L379)

### 6. High: the newer firmware co-simulation still does not run the named firmware

The newer routine has real plant integration, an estimator and MAVLink frame work. However, `firmware_kind` is read and returned, while the function calculates its own actuator commands and encodes/decodes frames internally. Serial-port enumeration and UDP loopback tests are not PX4/ArduPilot firmware execution. This is a software/transport simulation capability, with actual version-pinned firmware and hardware integration still to prove. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/physics/autonomy/gnc_autopilot_hil.py#L500)

### 7. High: one advertised aircraft CFD export remains a template

`export_openfoam_su2_cfd_cases` emits an SU2 mesh with four points and two triangles forming a rectangle; its bottom boundary is named `airfoil`. It does not mesh the aircraft/airfoil geometry. Its OpenFOAM path writes setup dictionaries but does not itself supply all geometry/mesh/solver files needed for a complete executable aircraft case. Other exporters exist; this finding is specific to this path. Tests check file existence and selected strings. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/physics/aerodynamics/aero_sizing_cfd.py#L612)

### 8. High: baseline percentages remain hardcoded

Main assigns 94.2/91.8/86.4 percent for multirotor/fixed-wing/helicopter baseline references. These assignments are not current-design residual calculations. DEV labeling limits the claim but does not supply a derivation. [Source](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/apps/native/src/cad_mesh_builder.cpp#L2481)

### 9. High: standalone release workflow remains incomplete

The inspected Windows builder copies the executable only if present; staging copies worker source and dependency locks, not an installed Python/OCCT runtime. The native worker falls back to a development venv or `python` on PATH. Installer-generation tests do not demonstrate a clean, disconnected machine performing the complete CAD/solver workflow. Main CI's packaged-app job uses Docker/web. This does not invalidate native builds, checksum tooling or source archive reproducibility; it limits the standalone installer claim. [Builder](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/scripts/build_windows_installer.py), [staging](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/packages/desktop_worker/windows_packaging.py), [CI](https://github.com/god88844-hub/aerodynamics-lab/blob/984b73624e9505ea0bec0eb6ad7647ca063651a5/.github/workflows/ci.yml)

### 10. Remaining acceptance and product gaps

Physical aircraft gates and prospective independent campaigns remain open in the plan. The historical battery/fault/flight failures remain historical evidence; without rerunning the newer model against their protocols they must not be presented as newly measured failure rates of every current solver. Independent review, calibrated mission uncertainty, real firmware/hardware receipts, multi-PC workloads, external exchange tests, accessibility journeys and reliable release distribution remain needed. PDM/ECO storage is implemented, but a reviewer string and digest-length check alone are not authenticated, content-bound approval evidence.

## Additional local-only issues at 05f76e9

These findings must not be attributed to the green main CI run.

- `verification_vv.cpp` uses fine-grid output as its own reference in named NASA/ONERA/structural comparisons. Separate scalar/axial MMS tests are not full production-solver verification.
- `cad_enterprise_nx.cpp` generates nominal-plus-offset FAI measurements and marks them passing without measurement input.
- The same file's watertightness check accepts a cube missing its entire top face. Previously compiled source reproduction returned `watertight=1`, `valid=1`; source has not changed.
- `control_compiler_pro.cpp` sets SIL verification from a token-based MISRA subset check, sets error zero, and computes its MC/DC metric from reference-evaluator branch labels. A fresh compiled probe returned `sil_verified=1`, `max_abs_sil_err=0`, `mcdc=100`; its generated PX4 wrapper then failed the C++ compiler with `stray '#' in program` at `extern "C" { #include ... }`. The separate Python controller path does perform compilation; that does not verify this C++ generator.
- `viscous_3d_cfd.py` labels its result `Viscous3D_FVM_*`, but this Python path combines 2D screening and finite-wing/correlation formulas. The independent C++ 3D solver exists; the route labels must distinguish them.
- `generate_capability_matrix.py` computes counts but writes many capability and software-verification claims as literal strings. Its `--check` verifies document consistency, not those claims' scientific or operational truth.

## Focused tests and industry comparison

On the local checkout, the following completed: `python -m pytest tests/physics/test_aero_sizing_cfd.py tests/autonomy/test_gnc_autopilot_hil.py tests/structures/test_fea_aeroelasticity_fsi.py tests/cad/test_composites_and_cam.py -q -o addopts=''` — **20 passed in 19.66 seconds**, using `.local/cad-venv/Scripts/python.exe`. This is not a full local suite or CI claim. The targeted counterexamples above show important behavior not guarded by those passing suites.

See [primary-source industry/community research](INDUSTRY_COMPARISON_2026_12_03.md). Added comparison: [MathWorks SIL](https://www.mathworks.com/help/ecoder/software-in-the-loop-sil-simulation.html) compiles and executes generated source, and [generated-code coverage](https://www.mathworks.com/help/ecoder/ug/coverage-for-models-in-sil-mode.html) measures that execution. No competitor was installed or directly performance-benchmarked. Commercial ownership does not automatically validate a model or certify a vehicle.

Priority recommendation: first remove false acceptance/clearance results and isolate demonstrations; then verify production numerical paths and external integrations; then establish a complete calibrated aircraft workflow and clean offline release journey. Broader specialist features should follow demonstrated reliability in that workflow.
