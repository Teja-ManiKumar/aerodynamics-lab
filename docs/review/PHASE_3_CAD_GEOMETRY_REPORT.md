# Aerodynamics Lab — Original Phase 3: Professional CAD, Geometry and Assemblies

**Starting commit:** `5ec370cd348d533b4c556be4b5d1155b5eda5c23`  
**Previous CI:** `https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47881787382`  
**Scope:** Narrow Phase 2 entry safeguard + Original Phase 3 only (no CFD/FEA solver redevelopment, no Electrophysics Lab integration, no Phase 4).

---

## 1. Narrow Phase 2 Entry Safeguard (Completed)

1. Added `conflict_detected` to `lab::SaveOperationResult` (`packages/engineering-core/include/lab/engineering_document.hpp`), process-wide + OS-level `ScopedProjectLock` (`LockFileEx` on Windows / `flock` on POSIX, with `std::shared_ptr<std::mutex> proc_mu` lifetime keepalive destroyed after `std::unique_lock`), and `check_project_write_conflict_cpp(...)` comparing expected generation and on-disk primary JCS SHA-256 against stale writers before touching asset or document bytes (`apps/native/src/app_workbench.cpp`, `packages/engineering-core/src/engineering_document.cpp`).
2. Upgraded `save_project_recovery_snapshot_cpp(...)` and Python `write_recovery_snapshot_v2(...)` / `save_and_version_document_v2(...)` (`packages/desktop_worker/project_workflow.py`) to stage in unique `.staging_<pid>_<seq|uuid8>` directories (never calling `remove_all` on an existing committed generation), lock the recovery tree cleanly in lock DAG order (`target_lock -> recovery_lock`), and atomically promote `committed.v2.json`.
3. Verified before starting Phase 3 edits (`test_document_v2_architecture.py` `12 passed`, standalone `engineering_document` `1/1`, native `native_cad_tests` + `engineering_document` `2/2`) and again in the final full runs below (where `ScopedProjectLock` passed concurrent `AppWorkbench` race tests in parallel CTest `17/17`).

---

## 2. Capability Inventory & Classification (Section 3 Baseline)

Every existing CAD/geometry subsystem was classified from direct source inspection into `RETAIN`, `EXTEND`, `REPAIR`, `ADD`, or `DEFER` before modifying code:

| Subsystem & File(s) | Pre-Edit Observation | Classification | Phase 3 Action Executed |
|---|---|---|---|
| **Preview vs Authoritative Geometry Classification** (`cad_types.hpp`, `cad_mesh_builder.cpp`, `freeform_sketch_cad.cpp`, `app_workbench.cpp`, `worker_ipc.cpp`, `scripts/lab_project.py`) | Preview bounding-box prism wrote box volume/mass into `out.custom_part_volume_m3` / `custom_part_mass_kg` and `assembly_parts`; `consume_pending_occt_mesh` lacked `design_rev_hash` stale check and failed-build retention. | **REPAIR + ADD** | Added `GeometryValidityStatus` (`ValidAuthoritative`, `ApproximatePreview`, `Pending`, `Failed`, `Unsupported`), `last_valid_*` snapshot retention + `restore_last_valid_brep_cache`, zeroed authoritative custom mass on preview/pending/failed, refused CFD/FEA launch on approximate custom preview via shared `reject_preview_custom_geometry_for_solver`, and propagated worker failures + `design_rev_hash`. |
| **2D Sketch Constraint Solver** (`freeform_sketch_cad.cpp`, `freeform_cad.py`) | Inconsistent/failed constraints overwrote `sketch.entities`; lacked 5-way classification and compatible redundant handling; C++ rank used unnormalized forward-FD elimination. | **REPAIR + EXTEND** | Added pre-solve snapshots preserving last valid sketch on failure; implemented row-equilibrated column-pivoted Householder QR (C++ with central differences) and normalized SVD rank (Python); classified `UnderConstrained`, `FullyConstrained`, `RedundantlyConstrained`, `Inconsistent`, and `Singular`. |
| **Parametric Curves, Surfaces & Continuity** (`freeform_cad.py`, `class_a_surfacing.py`, `viewport_post_and_sharing.cpp`) | `normalize_workplane({"preset": "XY"})` rotated local X/Y axes by 90 deg vs `None` (`XZ`/`YZ` handled, `XY` fell through); `class_a_g2_pass` omitted curvature jump `max_dk` check; curved OCCT faces emitted single midpoint normal; STEP drop hardcoded `(0,0,1)` normals. | **REPAIR** | Fixed explicit `XY` preset axes in `normalize_workplane`; added explicit `g0_pass`/`g1_pass`/`g2_pass` curvature check; evaluated per-vertex UV surface normals on curved OCCT faces; extracted shared `populate_scene_from_brep` computing outward vertex normals from triangle geometry. |
| **OCCT Feature Ops, Healing & Booleans** (`freeform_cad.py`, `part_designer.py`) | `ShapeFix_Shape` ran silently without recording change metrics; open shells were blocked/conflated; `part_designer.py` lacked explicit preview flags on analytic box STL fallback. | **REPAIR + EXTEND** | Recorded `healing_events` (`pre_check_valid`, `post_check_valid`, `tolerance_mm`, `volume_delta_m3`); added `allow_open_shell` + `shape_topology_kind`; marked analytic STL fallback (`authoritative_brep`, `stl_is_approximate_preview`) cleanly. |
| **Topological Naming & Safe Invalidation** (`freeform_cad.py`) | `extrude_boss`/`extrude_cut` combined via `solid.fuse`/`solid.cut` bypassed `history_builder`, ignored `Generated`/`IsDeleted`/`Modified` splits (`mod.Extent() > 1`), and silently rebound broken refs. | **REPAIR** | Routed Booleans through `BRepAlgoAPI_Fuse`/`BRepAlgoAPI_Cut` `history_builder`, tracked `split` (`::splitK`), `generated`, `deleted`, and `merged` sets, flagged `AMBIGUOUS_SPLIT` / `AMBIGUOUS_MERGE` / `DELETED_UNRESOLVED` / `AMBIGUOUS_GEOMETRIC`, and surfaced `ambiguous_topo_refs` / `unresolved_topo_refs`. |
| **Assembly SE(3) Orientation, Dimensions & Mates** (`cad_mesh_builder.cpp`, `mechanical_mates.{hpp,cpp,py}`) | `build_cad_scene` only translated `inserted_parts` by `wpos` (ignoring `wt.orientation_wxyz` / `bp.quat_wxyz`) and silently clamped `od`/`len`/`wid`/`hgt` (`min(0.45f, len)` etc.); `solve_mechanical_mates` ignored closing-loop residuals (`max_loop_error_mm` overwritten by `loop_err_mm`) and disconnected subassemblies. | **REPAIR + EXTEND** | Added active Hamilton `wxyz` quaternion SE(3) vertex + normal transform (`transform_scene_range_se3`), removed visual clamps on authoritative dimensions, preserved `run_fk_pass` loop residuals (`std::max`) + axis/rigid conflict checks + disconnected subassembly detection. |
| **Exchange, Analytical Geometry & Tessellation** (`live_aero_vlm_cad.cpp`, `tests/cad/test_phase3_cad_comprehensive.py`, `apps/native/tests/native_cad_tests.cpp`) | Native STEP AP214 exporter/importer lacked explicit `SI_UNIT` declaration and mm/cm/um/inch scaling; `freeform_cad.py` hardcoded `deflection_mm=0.25`. | **EXTEND + ADD** | Added `SI_UNIT($,.METRE.)` export & unit-factor import scaling; parameterized `deflection_mm`; added Analytical Cases A–F (with SO(3) congruence + parallel-axis theorem), Boolean identities, STEP unit scaling, drawing geometry checks, deflection independence, Section 14 SE(3) fixture, and `Benchmark200`/`Benchmark2000` timings. |
| **Future Phases / Electrophysics / Solver Redevelopment** | Outside Original Phase 3 boundary per Section 29. | **DEFER / RETAIN** | Left untouched cleanly. |

---

## 3. Root-Cause Bugs Caught & Resolved During Implementation

1. **XY Workplane 90-Degree Axis Rotation (`packages/geometry/freeform_cad.py`):** `normalize_workplane({"preset": "XY"})` omitted `preset == "XY"` and fell through to cross-product fallback `[1,0,0] x [0,0,1] = [0,-1,0]`, swapping sketch X and Y axes relative to `normalize_workplane(None)`. Caught by Analytical Case A ($I_{xx}$ vs $I_{yy}$ on `0.4 x 0.2 x 0.1 m` prism) and repaired directly.
2. **`ScopedProjectLock` Mutex Lifetime Use-After-Free (`packages/engineering-core/src/engineering_document.cpp`):** `get_process_lock_mutex` returned a temporary `std::shared_ptr<std::mutex>` from a `std::weak_ptr` registry while `ScopedProjectLock::Impl` stored only `std::unique_lock<std::mutex>`, freeing the `std::mutex` at constructor exit while still locked and causing intermittent `SIGSEGV` in `pthread_mutex_unlock` during `native_cad_tests`. Caught via `gdb` backtrace and repaired by storing `std::shared_ptr<std::mutex> proc_mu` inside `Impl` before `thread_guard`.
3. **Inconsistent vs Singular Sketch Classification (`freeform_sketch_cad.cpp`, `freeform_cad.py`):** Conflicting constraints reach a least-squares minimum where $J^T r = 0$, so checking gradient norm confused conflicting (`inconsistent`) constraints with `singular` ones; central-difference Jacobians also replace artificial `O(h)` finite-difference ghosts on degenerate zero-length lines (`Perpendicular(l0, l0)`). Fixed to check `rank == 0` or zero-norm Jacobian rows (`||J_i|| <= 1e-9`).
4. **Loop Residual Overwrite (`packages/engineering-core/src/mechanical_mates.cpp`):** `solve_mechanical_mates` overwrote `run_fk_pass`'s closing-edge `max_loop_error_mm` with `loop_err_mm = 0.0` whenever `loop_closure == nullptr`. Changed to `std::max(out.max_loop_error_mm, loop_err_mm)`.

---

## 4. Benchmark200 & Benchmark2000 Measurements (Native Release)

Observed in `apps/native/build/Testing/Temporary/LastTest.log` (`native_cad_tests` inside full `17/17` parallel CTest `-j 4`):

| Benchmark | Vertices | Triangles | Instances | Scene Build (ms) | Save v2 Project (ms) | Reopen v2 Project (ms) |
|---|---:|---:|---:|---:|---:|---:|
| `Benchmark200` | 19,908 | 9,776 | 0 | 1.0490 | 32.8739 | 9.7762 |
| `Benchmark2000` | 4,320 | 2,160 | 1,820 | 2.8872 | 37.2210 | 12.7616 |

---

## 5. Observed Verification Results (Post-Final Code Edit)

- **Native Release CTest (`ctest --test-dir apps/native/build -C Release --output-on-failure -j 4`):** **`17/17 passed` (`545.30 sec`)**, including `native_cad_tests` (`102.80 sec`), `engineering_document` (`0.46 sec`), `engineering_enterprise_nx_pro` (`13.24 sec`), `engineering_cpp_core_pro` (`2.66 sec`), `engineering_arbitrary_3d_solvers` (`27.16 sec`), `engineering_mms_vv` (`544.60 sec`).
- **Standalone Engineering Core Release CTest (`ctest --test-dir packages/engineering-core/build -C Release --output-on-failure -j 4`):** **`16/16 passed` (`554.89 sec`)**.
- **OCCT / CadQuery CAD & Asset Suite (`.local\cad-venv\Scripts\python.exe -m pytest tests/cad tests/integration/test_project_assets.py -ra`):** **`55 passed in 137.05s`** (`CadQuery 2.8.0` / `OCP 7.9.3.1`, zero skipped, zero failed), including Analytical Cases A–F, Boolean identities, topological split ambiguity, display deflection independence, G0/G1/G2 continuity, mates loop/disconnected validation, and drawing dimension checks.
- **Full Host Python Suite (`python -m pytest -q`):** **`1518 passed, 23 skipped`** (zero failures; all 23 skips are optional `cadquery` / host-optional tests that passed `55/55` in `.local\cad-venv`).
- **Native Desktop Smoke Modes (`AerodynamicsLab.exe --smoke-test --no-python` with `--4view`, `--library-demo`, `--mates-demo`, `--freeform-demo`):** **all 4 exited `0`**.
- **Governance & Contract Checks (`export_contracts`, `reconcile_registry`, `check_master_plan`, `build_scientific_dossier`, `generate_capability_matrix`):** **all 5 exited `0`**.
- **Remaining Open Conditions / Physical Gates:** All physical lab flight/bench validation gates (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`, `P0D-022`) and Phases 4+ remain honestly open per owner gating.
