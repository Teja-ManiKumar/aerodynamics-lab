# Feature Map — Aerodynamics Lab

User-perspective sitemap of real desktop, CLI, and worker entry points grounded in `codex/astra-f8-qualification` (`f7a5e98`) and the RC57 inventory (`rc57-current/current-inventory/`). Update this file whenever top-level routes, menus, or CLI commands change.

> **Scope note:** `apps/native/` is the authoritative standalone offline desktop workbench (`C++20 + OpenGL 3.3 Core + Dear ImGui`). `apps/web/` and `apps/api/` HTTP server are frozen legacy (security/CI fixes only). `377` UI control sites remain `NOT_TESTED` in the RC57 CSV matrix — grouped below so GUI verification (Codex computer-use) covers them in workspace batches without rebuilding RCs.

---

## Replay queue for the RC57 inventory

The 377 UI rows are exactly the Interface subset of the 1,609 untested product sites. Count them once. Select by stable ID, then check the current source expression because lines can move. The following PowerShell query reads both inventories without changing their status. Keep this order for the baseline. For follow-up batches, exclude already recorded IDs after selecting the batch.

```powershell
$inventory = '.local/results/astra-f8-remaining/rc57-current/current-inventory'
$product = Import-Csv "$inventory/ASTRA_COMPLETE_PRODUCT_CAPABILITY_MATRIX.csv" |
    Where-Object status -eq NOT_TESTED
$ui = Import-Csv "$inventory/ASTRA_COMPLETE_UI_CONTROL_TEST_MATRIX.csv" |
    Where-Object status -eq NOT_TESTED
$queue = $ui | Group-Object workspace | Sort-Object @{Expression='Count';Descending=$true},Name |
    ForEach-Object { $_.Group | Sort-Object source, @{Expression={$_.line -as [int]}}, id }
$batch = 1
$queue | Select-Object -Skip (($batch - 1) * 48) -First 48 |
    Format-Table id,workspace,label,control_type,source,line -Wrap
$product | Where-Object layer -ne Interface | Group-Object layer,source |
    Sort-Object Name | Format-Table Count,Name
```

For each UI ID, record the executable hash, project, visible label, input, screenshot reference, actual state before and after, and the relevant saved field, export or worker result. Disabled items need their enabling condition. A click alone leaves a row partial. When a menu label is generated, resolve it from the displayed project.

| Product layer | RC57 untested | Exercise and evidence |
| --- | ---: | --- |
| Interface | 377 | Use the eight batches above. Inspect the outcome and undo or reopen where applicable. |
| Desktop | 36 | Match the flag in `apps/native/src/main.cpp` to its visible effect, exit status and output file. |
| CLI | 267 | For each source script, exercise the option and a malformed value. Capture exit status, diagnostic and output schema. |
| Worker | 74 | Dispatch in a separate test profile, inspect the result and error records, then repeat with a malformed request. |
| Core | 382 | Locate the definition and its CTest fixture. Check numerical results against an independent reference and verify out-of-range behavior. |
| Python | 473 | Locate the callable's pytest case and reference. Record input, units, expected tolerance and observed result. |

Use `$product | Where-Object layer -eq Worker | Select-Object id,entry_point,source,line,verification` to enumerate a layer. Keep unsupported behavior, skipped checks and software-only comparisons separate from physical acceptance.

## 1. Project & File Lifecycle

For `GUI-584aa7fa09a4`, save a disposable project and generate a newer recovery snapshot. Use **File → Restore Project Recovery Snapshot**. Verify that the unsaved dimension returns and the saved file stays unchanged until saved explicitly. For `GUI-86714c14b26c`, use **Verification → Run Bounded Parameter Sweep** and compare candidate count, failed rows and source design against the worker record.

| Feature (user phrasing) | Entry / Route | How to exercise | Proof of working | Primary owner |
| --- | --- | --- | --- | --- |
| New / Open / Save / Save As / Template Picker | Menu Bar (`draw_menu_bar`), Quick Toolstrip (`##VehicleTemplate`, `Open...`, `Save`), `Ctrl+N`, `Ctrl+S`, Modals (`draw_modals`: 46 `NOT_TESTED` sites incl. New Project & Template Picker, Antialiasing, Close) | Create blank or template project, edit a dimension, save to Unicode path, switch project, reopen, cancel save chooser, `Alt+F4` unsaved guard | Unsaved prompt fires on dirty exit; reopened project matches saved geometry/material/density; `pytest tests/integration/test_document_v2_architecture.py tests/integration/test_project_assets.py` passes | `apps/native/src/menus_and_panels.cpp`, `apps/native/src/app_workbench.cpp`, `packages/desktop_worker/project_workflow.py` |
| Native shell window lifecycle | OS window (`Native shell`: 8 `NOT_TESTED` sites — Save/Cancel chooser, Resize, Maximize/restore, `Alt+F4`) | Launch once, launch second instance with case/junction path variant, resize, maximize/restore, cancel file chooser | Single instance activates cleanly (no `0xC0000005`); `ctest --test-dir apps/native/build` (`win32_activation_tests`) passes | `apps/native/src/main.cpp`, `apps/native/src/profile_activation.hpp` |
| Project & BOM / Feature Tree | Left Feature Tree (`draw_left_feature_tree`: 9 `NOT_TESTED` sites — Selectable body, `##p_swatch`, Occurrence, context menu, Fit Camera to Body) | Select body/occurrence, open context menu, fit camera, edit appearance swatch, delete/suppress component | Selection persists across workspace switch; appearance change leaves physics/mass/digest unchanged; deleted component does not regenerate on reopen | `apps/native/src/menus_and_panels.cpp` |

## 2. Design, CAD, Sketching & Assemblies

| Feature (user phrasing) | Entry / Route | How to exercise | Proof of working | Primary owner |
| --- | --- | --- | --- | --- |
| Right Inspector parameters | Right Inspector (`draw_right_inspector`: **97 `NOT_TESTED` sites** — Rotors, Arm Length, Prop Diameter, materials, density) | Edit dimensions with normal, zero, negative, scientific-notation, and empty inputs; test custom part density vs airframe catalogue | Valid edits rebuild exact CAD and update mass; invalid inputs refuse without silent clamping; `pytest tests/cad/test_part_designer.py tests/cad/test_freeform_cad.py` passes | `apps/native/src/menus_and_panels.cpp`, `packages/geometry/part_designer.py` |
| Freeform 2D Sketcher | `draw_freeform_sketcher_window` (9 `NOT_TESTED` sites — `##freeform_sketch_canvas`, Clear, Finish Closed Spline) & `draw_interactive_2d_sketch_canvas` (2 sites) | Draw closed profile, finish spline, clear, undo/redo, build OCCT solid | Closed valid solid builds with expected volume/mass; failed feature surfaces actionable error and does not replace last valid solid | `apps/native/src/freeform_sketch_cad.cpp`, `packages/geometry/freeform_cad.py` |
| Parametric Variables | `draw_parametric_variables_window` (1 `NOT_TESTED` site — `##v_<name>`) | Edit named variable, regenerate geometry, save/reopen | Dependent solid updates and variable persists across reopen | `apps/native/src/pro_panels_ui.cpp` |
| Standard Library & Mechanical Mates | `draw_standard_library_window` (7 `NOT_TESTED` sites — Category, `Insert XYZ (m)`, `Attach Body`) & `draw_mechanical_mates_window` (7 sites — Pitch R, Type, Parent) | Filter category, insert standard part, attach body, add valid mate and contradictory mate | Valid mate updates pose/BOM; contradictory/redundant drive refused or reports true independent mobility; `pytest tests/geometry/test_standard_library_and_mates.py` passes | `apps/native/src/library_and_mates_ui.cpp`, `packages/geometry/mechanical_mates.py` |
| Engineering Drawing (Y14.5) & Interop | `draw_y145_drawing_sheet_window` (2 `NOT_TESTED` sites — `Export Y14.5 Vector SVG + DXF`) | Export SVG/DXF/STEP from exact solid, reimport STEP | Reimported STEP is valid solid matching nominal dimensions/mass; SVG/DXF non-empty and well-formed; `pytest tests/cad/test_assembly_ewis_ecad_mbd.py tests/cad/test_composites_and_cam.py` passes | `apps/native/src/pro_panels_ui.cpp`, `packages/geometry/drawing_mbd.py` |
| Viewport Navigation & Undo/Redo | `draw_center_viewport` (22 `NOT_TESTED` sites — `X/Y/Z`, `Ctrl+Z`, `Ctrl+Y`, `Ctrl+Shift+Z`), `draw_view_cube_and_triad` (2 sites), Quick Toolstrip (`Section Cut`, `Show All Bodies`) | Orbit/pan/zoom/fit, toggle section cut & show all, click view-cube faces, undo/redo edits | Camera/section/visibility leave engineering identity and scientific results invariant | `apps/native/src/menus_and_panels.cpp`, `apps/native/src/viewport_gl.cpp` |

## 3. Simulation, Engineering Suites & Control

| Feature (user phrasing) | Entry / Route | How to exercise | Proof of working | Primary owner |
| --- | --- | --- | --- | --- |
| Simulation Panel | `AppWorkbench::draw_simulation_panel` (11 `NOT_TESTED` sites — Turbulence Closure, Mesh Resolution, Conformal Mesh Budget, Nonlinear FEA Law, `Clear Saved CFD Face Picks`) | Select invalid/excessive grid, select unsupported CAD face picks then clear, run supported conformal/structural solve | Unsupported face picks and invalid configs refused cleanly; clearing restores default farfield; `converged` reflects actual solver convergence, not `has_field` | `apps/native/src/menus_and_panels.cpp`, `packages/engineering-core/src/viscous_3d_cfd.cpp`, `packages/engineering-core/src/fea_enterprise_pro.cpp` |
| Engineering Suites Window | `draw_engineering_suites_window` (**70 `NOT_TESTED` sites** — Turbulence Closure, FVM Grid, Momentum/Continuity Tol, Solve 3D Viscous Navier-Stokes, etc.) | Batch-exercise CFD, FEA, composite, thermal, electrical, propulsion controls; test invalid material & zero-propulsion cases | Valid cases match independent fixtures; invalid inputs refuse; uncalibrated/unsupported cases (`D15` split cells, `N02`/`N09`, `N04`/`N08`) stay explicitly restricted | `apps/native/src/engineering_suites_ui.cpp` |
| Unified Workflow Strip | `draw_unified_workflow_panel` (9 `NOT_TESTED` sites — `1. Model/VSP` .. `4. CFD/FEA`, `##GizAx`, `Offset (m)`, `Range`) | Step through workflow stages, move gizmo offset, inspect range | Stage switch preserves project inputs and stale/current status accurately | `apps/native/src/menus_and_panels.cpp` |
| Control Node Editor | `draw_control_node_editor_window` (5 `NOT_TESTED` sites — `biquad_notch`, Input 3, `Check and export C99 preview`) | Configure node graph, export C99 preview, feed overflow/constant-input negative case | Host verification varies every declared input; rejects overflow; `pytest tests/autonomy/test_gnc_autopilot_hil.py` passes | `apps/native/src/pro_panels_ui.cpp`, `packages/engineering-core/src/control_compiler_pro.cpp` |
| Boundary Search | `draw_boundary_search_window` (5 `NOT_TESTED` sites — `Re-Run Boundary Search`, `Export Boundary CSV...`, `Mode 4: Design-Limit Ledger`) | Run boundary search, export CSV, switch to Mode 4 ledger; test unrun optional Mode 5 | Unrun Mode 5 never exports fake PASS; CSV preserves raw values & statuses | `apps/native/src/stress_boundary_search.cpp` |
| Python Console & RC HUD | `draw_python_console_window` (1 `NOT_TESTED` site — `Run Python Script`), `AppWorkbench::draw_rc_hud` (3 sites — `Drop Cargo`) | Run benign script + failing script; trigger HUD action | Exceptions surface cleanly without crashing UI; HUD actions stay consistent with project physics | `apps/native/src/pro_panels_ui.cpp`, `apps/native/src/menus_and_panels.cpp` |

## 4. Results, Exports, Polar & Peer Sharing

| Feature (user phrasing) | Entry / Route | How to exercise | Proof of working | Primary owner |
| --- | --- | --- | --- | --- |
| Results, Colormap, Study History & Exports | `AppWorkbench::draw_results_panel` (7 `NOT_TESTED` sites — `##Colormap LUT`, `##Disp Range`, `Export Conformal Flow (.vtu)`, `Export Potential Screening`, `Study History`), `draw_transient_pressure_control` (1 site — `Final result`) | Toggle colormap/range (must keep raw telemetry intact), inspect current vs stale study after geometry/mesh edit, export VTU & HTML report | Stale study remains `STALE` even after reverting settings; VTU/HTML carry exact upstream study ID & content digest; `ctest` (`native_cad_tests`) passes | `apps/native/src/menus_and_panels.cpp`, `apps/native/src/app_workbench.cpp`, `apps/native/src/study_identity.hpp`, `packages/desktop_worker/html_report.py` |
| Live Polar & Convergence | `draw_live_polar_and_convergence_window` (2 `NOT_TESTED` sites — `Export Polar CSV`, `Cancel CFD`), `draw_interactive_xy_chart` (1 site) | Run CFD, cancel mid-solve, export polar CSV | Cancelled job never overwrites current study; CSV carries real residuals and units | `apps/native/src/pro_panels_ui.cpp`, `apps/native/src/worker_ipc.cpp` |
| Peer Sharing & `.aerobundle` Hub | `draw_peer_sharing_and_hub_window` (8 `NOT_TESTED` sites — Author Handle, Handoff Note, Export/Import `.aerobundle`) | Export `.aerobundle`, import valid bundle, import tampered bundle | Tampered bundle rejected; offline hub startup succeeds without network | `apps/native/src/viewport_post_and_sharing.cpp` |

## 5. CLI, Workers, Governance & Release Guardrails

| Feature (user phrasing) | Entry / Route | How to exercise | Proof of working | Primary owner |
| --- | --- | --- | --- | --- |
| Authoritative CLI & Worker | `scripts/lab_project.py` (`import-legacy`, `author-mission`, `run-mission`, CAD/composite/PLM commands) | Invoke with valid fixtures and malformed/missing/nonfinite JSON | Exit codes & schema errors explicit; `pytest tests/cad/test_reusable_worker.py tests/cad/test_worker_resources.py tests/integration/test_worker_admission.py tests/integration/test_worker_record_locking.py tests/integration/test_worker_retirement.py tests/integration/test_worker_request_errors.py` passes | `scripts/lab_project.py`, `packages/desktop_worker/` |
| Pre-flight Receipt Schema Validator | `scripts/validate_release_receipts.py` | Before building, validate the last complete receipt directory. Before parity, validate the candidate directory with `--ledger <path-to-ASTRA_WORK_LEDGER.json>` after registering the frozen source. Stop on any nonzero exit. | Check section counts, candidate source, 13 dispatcher cases, eight measurement sets, acceptance flags and finite values. Run the archive hash and numerical parity checks separately. | `tests/unit/test_release_receipt_schemas.py` |
| Governance Lock (§127) | `scripts/check_master_plan.py`, `reconcile_registry.py`, `export_contracts.py`, `build_scientific_dossier.py`, `generate_capability_matrix.py` | Run all 5 with `--check` | All 5 exit `0` | `scripts/` |
| Packaging & Offline Runtime | `scripts/package_windows_app.py`, `scripts/package_unix_app.py`, `scripts/build_windows_installer.py`, `scripts/export_sbom.py` | Build one final frozen `RC58`, verify checksums/SBOM/offline launch | Manifest hashes match; unsigned status preserved; `pytest tests/unit/test_opensource_bridge_and_packaging.py tests/unit/test_release_source_binding.py` passes | `scripts/`, `packages/desktop_worker/windows_packaging.py` |

## 6. Known Restricted / External Gaps (Do Not Fake)

- `D15` / `N04`: Stock quad 57-solid overlapping geometry hits 63 split cells in structured viscous CFD (`TODO`: conformal/repaired topology outside current solver scope).
- `N08`: Full assembly overlapping structural mass/load transfer remains restricted beyond supported frame screen.
- `N02` / `N09`: Propulsion & alternative thrust screens lack calibrated physical advance-ratio maps.
- `S01` / `UI02`: Clean Windows OS account & additional physical host tiers untested (`TODO`: hardware/account access).
- `A130`: `apps/desktop/requirements-cad.lock` pins `pillow==13.0.0` (`CVE-2026-137940` / `GHSA-rr9w-vmjp-9cg9`); live PyPI check on `2026-12-29` confirmed `13.0.0` is still latest (no upstream fix published yet; `PIL.ImageMath` is unused in repo source).
- `0/20` independent physical acceptances, native macOS desktop hardware, code signing & Apple notarization.
