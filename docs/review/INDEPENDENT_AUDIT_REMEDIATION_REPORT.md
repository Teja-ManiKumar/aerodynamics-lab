# Aerodynamics Lab — Independent Audit Remediation Report

**Reviewed baseline commit:** `71618ed48e9fb174e21effa4b7d88483a60500ca` (frozen packaged RC source `ceec0e34245b709c4cb5fd7d98413334630baf47`)  
**Audit inputs preserved unchanged:** `Aerodynamics-Lab-Independent-Audit-71618ed.zip` / `.local/results/independent-71618ed-1215/`  
**Code & test remediation commit:** `1f7a4c52aaafb2f226d01cc63c7b5286b31d52e1`  
**Windows RC archive built from clean commit:** `dist/AerodynamicsLab-RC.zip` (`sha256: 660fc974cac59da2d2617895f0e7818a776535d729b1d2268d58c84c8db9996d`, `1,214,934,350` bytes, `12,790` ZIP entries, `12,788` manifest-verified payload files)

---

## 1. Executive Summary

All 19 confirmed defects (`D01`–`D19`), 2 UX/reporting improvements (`I01`–`I02`), and 3 suspected findings (`S01`–`S03`) from the independent product audit were reproduced from baseline source/evidence, traced to shared root causes, repaired without weakening existing verification or Phases 1–12 governance locks, and backed by automated regressions plus clean-commit extracted-ZIP external verification.

- **Verified by automated tests & CLI execution (19 fixes):** `D01`, `D02`, `D03`, `D04`, `D05`, `D06`, `D07`, `D08`, `D11`, `D12`, `D13`, `D14`, `D15`, `D16`, `D17`, `D18`, `D19`, `S02`, `S03`.
- **Verified in C++ compilation/logic, interactive GUI retest required (4 items):** `D09`, `D10`, `I01`, `I02` (ImGui legend/text rendering and Windows Win32 file-dialog manual interaction require live GUI verification by an independent desktop tester).
- **Investigated, not reproduced locally (1 item):** `S01` (simultaneous `--smoke-test` instances exited `0, 0` locally and from the extracted RC archive, and dual live `AerodynamicsLab.exe` instances with Win32 focus switching stayed alive; original silent exit under external UIA automation remains without a local reproduction dump).

---

## 2. Reproduction & Shared Root-Cause Remediation Summary

### Group A — Engineering Geometry, Material Identity & Evidence Coupling (`D01`, `D16`, `D17`, `D19`)

| ID | Classification | Reproduced Baseline Behavior | Root-Cause Repair | Status |
|---|---|---|---|---|
| **D01** | REPAIR | FixedWing FEA displacement changed ~38.8% (`0.00272935` → `0.0016703` → `0.00272935 mm`, elements `180` → `170` → `180`) under `explode_factor = 1.0`. | Added `analysis_scene = build_cad_analysis_scene(params, &brep_cache)` (`SceneBuildPurpose::Analysis`) in [cad_mesh_builder.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/cad_mesh_builder.cpp), isolating analysis geometry from `explode_factor`, camera orbit, `section_cut`, `shading_mode`, `selected_part_idx`, live animation spin/flex/elevon deflection, `show_class_a_gordon`, and `toroidal_prop_enabled`. Updated [app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp) so FEA, Viscous 3D CFD, Conformal 3D, Embedded 3D, and `evaluate_live_physics_and_curves` exclusively consume `analysis_scene`. | `FIXED_AND_VERIFIED` |
| **D16** | REPAIR | `embedded_3d_cfd_fea.py` produced identical `result_sha256` (`d75914cf...`) for `E = 42e9` vs `110e9` Pa. | Replaced truncated format hash with canonical JCS SHA-256 `input_sha256` and full-precision `result_sha256` over exact IEEE scalars, field digests, `youngs_modulus_pa`, `structural_material_id`, `fastener_material`, and `constitutive_scope` while excluding volatile export paths/timestamps in [embedded_3d_cfd_fea.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/physics/aerodynamics/embedded_3d_cfd_fea.py). | `FIXED_AND_VERIFIED` |
| **D17** | REPAIR | Toggling `titanium_screws` silently changed bulk embedded modulus `42e9 -> 110e9` Pa while airframe FEA lacked a general material selector. | Decoupled `titanium_screws` (BOM/fasteners only) from `structural_material_id` / `structural_youngs_modulus_pa` across [cad_types.hpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/cad_types.hpp), [freeform_sketch_cad.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/freeform_sketch_cad.cpp), [app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp), [menus_and_panels.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/menus_and_panels.cpp), and [embedded_3d_cfd_fea.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/physics/aerodynamics/embedded_3d_cfd_fea.py). | `FIXED_AND_VERIFIED` |
| **D19** | REPAIR | `doc_meta.engineering_input_sha256` remained stale (`5bcc1eb6...` vs actual `47b5527c...`) after `switch_family` until save. | Recomputed `doc_meta.engineering_input_sha256` synchronously inside `rebuild_geometry()` and solver dispatchers, bound `project_id`, `document_revision`, `engineering_input_sha256`, and `analysis_mesh_sha256` to async worker/native solve completion gates in [app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp). | `FIXED_AND_VERIFIED` |

### Group B — Lifecycle, Flight Refusal & OCCT Geometry Continuity (`D02`, `D03`, `D04`, `D05`, `D11`, `S02`)

| ID | Classification | Reproduced Baseline Behavior | Root-Cause Repair | Status |
|---|---|---|---|---|
| **D02** | REPAIR | Standalone `CustomPart` executed RK4 flight (`has_traj=1, maxZ=3.81991 m`). | Rejected `CustomPart && !attach_custom_part`, `RocketSpacecraft`, `Benchmark200`, and `Benchmark2000` inside `WorkerIPC::run_cpp_rk4_flight` ([worker_ipc.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/worker_ipc.cpp)), clearing trajectories and reporting `UNSUPPORTED`. | `FIXED_AND_VERIFIED` |
| **D03** | REPAIR | Edited `RoundedPlate (0.145 x 0.453 m)` was overwritten to default box (`0.036 m`) on OCCT build, and `slot` arcs swept inward (`308 mm` instead of `453 mm`). | Removed unconditional `init_default_freeform_sketch` / `FreeformBrep` overwrite in [app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp) and [menus_and_panels.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/menus_and_panels.cpp), routed through `build_part_occt_cad_payload_json`, and fixed CCW stadium slot arc angles in [freeform_cad.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/geometry/freeform_cad.py) (`453.0 x 145.245 x 12.245 mm` OCCT B-Rep verified). | `FIXED_AND_VERIFIED` |
| **D04** | REPAIR | Flight trajectory & `playing=1` persisted across `new_project(Multirotor)` (`pts=321`) and incomplete `Clear Replay`. | Added `reset_transient_results_and_replay()` across `new_project`, `open_project_file`, `restore_*`, `switch_family` ([app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp)) and cleared trajectory arrays + GPU path on `Clear Replay` ([menus_and_panels.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/menus_and_panels.cpp)). | `FIXED_AND_VERIFIED` |
| **D05** | REPAIR | Setting `validation_status = "FAIL"` artificially capped `effective_tw` (`0.85` / `0.40`), aborting a `T/W = 2.0` craft at `t = 0.00 s`. | Removed the `validation_status == "FAIL"` cap in [worker_ipc.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/worker_ipc.cpp) so RK4 simulates the authoritative computed `thrust_to_weight`. | `FIXED_AND_VERIFIED` |
| **D11** | REPAIR | Edited `arm_length_m = 0.029` leaked across `new_project(Multirotor)`. | Reset `params = AircraftDesignParams{}` (preserving `no_python_mode` and `unit_system`), undo/redo history, and UI state inside `AppWorkbench::new_project` ([app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp)). | `FIXED_AND_VERIFIED` |
| **S02** | REPAIR | Failed `freeform-cad` skipped writing error JSON when prior `occt_mesh.json` existed, reloading stale geometry. | Removed preexisting `occt_mesh.json` before dispatch ([app_workbench.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/app_workbench.cpp)) and overwrote `occt_mesh.json` with `{"ok": false, ...}` on non-zero exit / timeout ([worker_ipc.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/worker_ipc.cpp)). | `FIXED_AND_VERIFIED` |

### Group C — Kinematic Mates & Watertight CFD Mesh Topology (`D06`, `D15`, `D18`)

| ID | Classification | Reproduced Baseline Behavior | Root-Cause Repair | Status |
|---|---|---|---|---|
| **D06** | REPAIR | Opposing `+90/-90 deg` revolute loop mates reported `valid=True` and order-dependent pose (`quat_wxyz` flipped sign). | Sorted mates deterministically before tree traversal and enforced SO(3) quaternion geodesic loop closure error (`> 0.5 deg`) in [mechanical_mates.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/engineering-core/src/mechanical_mates.cpp) and [mechanical_mates.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/geometry/mechanical_mates.py). | `FIXED_AND_VERIFIED` |
| **D15** | REPAIR | Default `Multirotor` scene failed mesh integrity (`144` degenerate tris, `7,736` open edges; coplanar arm welding caused `16` non-manifold edges; prop caps had inverted winding). | Deduplicated NACA4 trailing edge (`31 -> 30` loop points), fixed `add_twisted_propeller` root/tip cap winding, welded `analysis_scene` vertices per solid (`tri_solid_ids`), and gated `allow_overlapping_multi_part` on validated closed zero-degenerate meshes ([cad_mesh_builder.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/cad_mesh_builder.cpp), [viscous_3d_cfd.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/engineering-core/src/viscous_3d_cfd.cpp)). Default `Multirotor` `analysis_scene` now reports `valid=1, deg_tris=0, dup_tris=0, open_edges=0, nonmanifold=0` and converges cleanly in 3D Viscous CFD (`4,032` cells). | `FIXED_AND_VERIFIED` |
| **D18** | REPAIR | Adding a duplicate mate incremented reported `free_dof` (`4 -> 5` in C++). | Computed independent mobility `independent_dof = n_cols - rank(J)` and `redundant_constraints = n_jac_rows - rank(J)` via Gaussian elimination in C++ & Python mate solvers and surfaced overconstraint warnings in [library_and_mates_ui.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/library_and_mates_ui.cpp). | `FIXED_AND_VERIFIED` |

### Group D — Python Validation, Canonical Document & Direct Modeling (`D07`, `D08`, `D12`, `D13`, `D14`, `S03`)

| ID | Classification | Reproduced Baseline Behavior | Root-Cause Repair | Status |
|---|---|---|---|---|
| **D07** | REPAIR | `wingbox_fea_fsi.py` clamped negative/zero `E_pa` to `1e9`/`1e8` (`344.669 mm` identical for `-1, -1e8, 1e9`). | Removed clamping floors and raised `ValueError` on invalid/empty/non-positive inputs ([wingbox_fea_fsi.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/physics/structures/wingbox_fea_fsi.py)). | `FIXED_AND_VERIFIED` |
| **D08** | REPAIR | `viscous_3d_cfd.py` accepted `nx = -4` (`-1280` cells) and `BAD_CLOSURE`. | Validated integer grid bounds `[4, 512]`, positive physical floats, and closure allowlist ([viscous_3d_cfd.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/physics/aerodynamics/viscous_3d_cfd.py)). | `FIXED_AND_VERIFIED` |
| **D12** | REPAIR | Saving unchanged legacy/v2 projects changed `engineering_input_sha256` (`535482...` → `1a7fb4...`), marking `CURRENT -> STALE` due to `part_studio.active_workplane` mismatch. | Normalized default `active_workplane` identically in [document_v2.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/shared-schemas/aeroforge_schemas/document_v2.py), [engineering_document.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/engineering-core/src/engineering_document.cpp), and [worker_ipc.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/worker_ipc.cpp). | `FIXED_AND_VERIFIED` |
| **D13** | REPAIR | Scorecard accepted negative/zero mass and `benchmark_twin_percent` `999%` / `-5%` as `DEVELOPMENT`. | Required `cpp_mass_kg > 0`, `python_mass_kg > 0`, and `benchmark_twin_percent` in `[0, 100]` ([virtual_evidence_scorecard.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/physics/validation/virtual_evidence_scorecard.py)). | `FIXED_AND_VERIFIED` |
| **D14** | REPAIR | Empty EWIS harness (`wires = []`) returned `True` for all compliance booleans. | Returned `evaluated_harness_present=False`, `compliance_status="NOT_EVALUATED_EMPTY_HARNESS"`, and `False` for all compliance booleans ([ewis_harness.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/geometry/ewis_harness.py)). | `FIXED_AND_VERIFIED` |
| **S03** | REPAIR | Implicit `direct_push_pull` without explicit normal defaulted to tangent `[0,0,1]` instead of face normal. | Inferred actual face midpoint outward normal via `BRepGProp_Face`, normalized directions, and rejected tangent/zero-delta pulls ([freeform_cad.py](file:///c:/Users/Simulation%20apps/flights%20simulation/packages/geometry/freeform_cad.py)). | `FIXED_AND_VERIFIED` |

### Group E — Native UI Clarity & Diagnostics (`D09`, `D10`, `I01`, `I02`) + Investigation (`S01`)

| ID | Classification | Fix Summary | Status |
|---|---|---|---|
| **D09** | REPAIR | Bound viewport legend header/bounds dynamically to `ShadingMode` (`VM (MPa)`, `Damage FI`, `Wall y+ (-)`, `Curv H`, `Scalar Cp`) with adaptive scientific formatting ([menus_and_panels.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/menus_and_panels.cpp)). | `FIXED_SOURCE_VERIFIED_GUI_RETEST_REQUIRED` |
| **D10** | REPAIR | Replaced fixed `"3D FVM/FEM"` readout with actual active solver strings (`active_cfd_solver_method`, `active_struct_solver_method`, `aero_solver_label`, `structural_solver_label`). | `FIXED_SOURCE_VERIFIED_GUI_RETEST_REQUIRED` |
| **I01** | EXTEND | Added adaptive scalar precision (`%.3e` below `0.01`, `%.3f` below `10.0`) and `ImGui::TextWrapped` for long solver/evidence disclosures. | `FIXED_SOURCE_VERIFIED_GUI_RETEST_REQUIRED` |
| **I02** | EXTEND | Defaulted Win32 Open/Save file dialogs (`lpstrInitialDir`) to writable `USERPROFILE\Documents\AerodynamicsLab\Projects` (fallback `resolve_writable_state_dir`) in [worker_ipc.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/src/worker_ipc.cpp). | `FIXED_SOURCE_VERIFIED_GUI_RETEST_REQUIRED` |
| **S01** | DEFER | Verified `io.IniFilename = nullptr`, minimized framebuffer guard (`fb_w <= 0`), session-isolated IPC temp directories, and concurrent `--smoke-test` (`p1=0, p2=0`) + dual live instance focus-switching without crash; original transient exit under external UIA automation was not reproduced locally. | `INVESTIGATED_NOT_REPRODUCED_INDEPENDENT_DUMP_NEEDED` |

---

## 3. Section 30 Presentation Invariance & Section 31 Preserved Capabilities

- **Section 30 Presentation Invariance:** Verified in `run_audit_remediation_native_tests()` ([native_cad_tests.cpp](file:///c:/Users/Simulation%20apps/flights%20simulation/apps/native/tests/native_cad_tests.cpp)) that perturbing `explode_factor` (`0 -> 1.25 -> 0`), `camera` orbit angles/distance, `section_cut` (`enabled`, `axis`, `offset_m`, `flip`), `shading_mode`, `selected_part_idx`, `dark_canvas`, `viewport_layout`, `show_class_a_gordon`, `spin_phase_rad`, and `evidence.playing`/`playback_time_s` leaves `analysis_scene.analysis_mesh_sha256`, `doc_meta.engineering_input_sha256`, mass, CL, CD, FEA element count (`180`), displacement (`0.00272935 mm`), and von Mises stress (`0.136357 MPa`) strictly unchanged.
- **Section 31 Preserved Capabilities:** Preserved v2 project schema & asset locking, atomic/versioned save & recovery, Phase 4/5/6/7/8/9/10 solver contracts, benchmark data under `data/`, frozen historical `docs/review/vv_*.json` artifacts, `docs/planning/tasks.json`, and Elastic License 2.0.

---

## 4. Section 34 UI Modernization Constraints Notice

This remediation keeps the native C++20 + OpenGL 3.3 Core + Dear ImGui architecture locked per [ARCHITECTURE.md](file:///c:/Users/Simulation%20apps/flights%20simulation/docs/ARCHITECTURE.md). No experimental WinUI/Qt/QML desktop framework migration was introduced under this bounded defect-remediation assignment; any future UI shell modernization must preserve zero-server offline operation, single-binary+bundled-runtime portability, and Section 30 separation between presentation state and authoritative engineering inputs.

---

## 5. Verification Evidence Ledger

| Check | Scope & Environment | Outcome |
|---|---|---|
| `cmake --build packages/engineering-core/build --parallel 4` + `ctest --test-dir packages/engineering-core/build --output-on-failure` | 16/16 engineering-core suites (`engineering_mms_vv` 322.09s, `engineering_mass_properties`, `engineering_amr_sparse`, `engineering_document`, `engineering_release_assert_guard`, etc.) | **16/16 Passed** |
| `cmake --build apps/native/build --parallel 4` + `ctest --test-dir apps/native/build --output-on-failure` | All 17 native + core targets (`native_cad_tests` 112.30s including `run_audit_remediation_native_tests`, plus 16 core tests) | **17/17 Passed** |
| `.local/cad-venv/Scripts/python.exe -m pytest tests/cad tests/integration/test_project_assets.py tests/cad/test_reusable_worker.py tests/cad/test_worker_resources.py tests/integration/test_worker_admission.py tests/integration/test_worker_record_locking.py tests/integration/test_worker_retirement.py tests/acceptance/test_audit_remediation.py -o addopts='' -ra` | CAD OCCT/STEP, `D03`/`S03`, worker lifecycle, and audit regressions | **83 Passed** (117.05s) |
| `python -m pytest -q` | Full repository host test suite | **Exited 0** |
| Governance & SBOM scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `export_sbom.py`) | WP1–WP3 contracts, 70-source registry, 150-task master plan, CycloneDX SBOM | **All Passed** |
| `AerodynamicsLab.exe --smoke-test --no-python` (`--screenshot`, `--4view`, `--benchmark-200`, `--benchmark-2000`) | Native GLFW/OpenGL startup & headless rendering | **4/4 Exited 0** |
| `python scripts/package_windows_app.py dist/AerodynamicsLab-RC --zip dist/AerodynamicsLab-RC.zip --bundle-cad-runtime --cad-venv .local/cad-venv --verify-runtime` | Clean commit `1f7a4c5` RC staging + ZIP archive | **12,788 Verified Files, `capability_verified`, 0 Mismatches** |
| Clean temp external verification from extracted `dist/AerodynamicsLab-RC.zip` (`%TEMP%\AerodynamicsLab-ExtCheck*`) | Strict filesystem/runtime integrity (`verify_staged_package_integrity`), git/working-tree parity (`384/384`), concurrent native smoke launches (`p1=0, p2=0`), standalone bundled OCCT `D03` slot (`[453.0, 145.245, 12.245] mm`, `brep_check_valid=True`) | **All Passed** |
