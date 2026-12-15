# Aerodynamics Lab — Professional Interface, CAD Interaction and Graphics Modernization Report

**Starting Commit:** `88c241554247f41b27a76cf0b00c9548f28c5820`  
**Previous Tested Source:** `1f7a4c52aaafb2f226d01cc63c7b5286b31d52e1`  
**Implementation Commit:** `a460ad445b8981a779d3bafdbb1a793da383d5e1`  
**Scope:** Coherent interface, CAD interaction, geometry presentation, and scientific visualization modernization alongside targeted retest-defect remediation (`N01`, `N03`, `N05`, `N06`/`D04`, `N07`, `N09`, `N10`, `D07`, `D10`, `S01` hardening, `S02`, `S03`). Preserves prior Phase 1–12 and `88c24155` remediation baselines without altering Elastic License 2.0, frozen V&V evidence files, `data/registry.json`, `docs/planning/tasks.json`, or Electrophysics Lab isolation.

---

## 1. Research & Technology Decision

### Reference Engineering Documentation Consulted
- Autodesk Fusion UI, display settings, and section analysis guides (`autodesk.com/learn/ondemand/tutorial/...`)
- Onshape UI and Assembly documentation (`cad.onshape.com/help/Content/ui-basics.htm`, `Assembly/assembly.htm`)
- Open CASCADE Visualization User Guide (`occt3d.com/dev/doc/overview/html/occt_user_guides__visualization.html`)
- Dear ImGui Docking specification (`github.com/ocornut/imgui/wiki/Docking`)
- Filament PBR Materials & Rendering model (`google.github.io/filament/Filament.md.html`, `Materials.html`)
- ParaView Color Mapping & Displaying Data guides (`docs.paraview.org/en/latest/ReferenceManual/colorMapping.html`, `UsersGuide/displayingData.html`)
- *Scope note on environment capability:* Documentation and static project screenshots in `.local/results/retest-1f7a4c5-1215/` were inspected directly; external interactive competitor desktop applications and video streams were not launched or watched inside the offline sandbox.

### Architecture Decision: Retain & Modernize C++20 + OpenGL 3.3 Core + Dear ImGui Docking + GLFW 3.4 + Local OCCT Worker
Migration to Qt, Vulkan, Metal, DirectX, or Rust was evaluated and **rejected** because:
- `apps/native/` already delivers ~60 FPS on integrated 16 GB Windows hardware (`125 MiB` private bytes on `Benchmark2000`), full C++20 direct linking to `lab_core`, zero-server standalone packaging, MIT/zlib-compatible dependencies (`Dear ImGui`, `GLFW`), and 17/17 native CTest coverage.
- Modernizing the existing `ViewportGL` shader/framebuffer pipeline, `gl33::Dispatch`, `cad_mesh_builder`, and `AppWorkbench` Dear ImGui docking shell resolved the visual, CAD-interaction, scientific-colormap, and workflow limitations in place without disrupting offline packaging or introducing competing UI frameworks.

---

## 2. Retest & Engineering-Integrity Remediation Matrix

| Defect / Finding | Root Cause Reproduced at Baseline `88c24155` | Targeted Resolution | Verified Proof |
|---|---|---|---|
| **N03** — Non-freeform `CustomPart` bypassed OCCT B-Rep & yielded imprecise procedural geometry | `cad_mesh_builder.cpp` gated OCCT B-Rep consumption behind `if (is_freeform && ...)`, causing `RoundedPlate` (`453×145×12 mm`, bore `r=14 mm`) to fall through to box+cylinder proxy | Removed `is_freeform &&` gate so all `CustomPart` kinds consume validated `brep_cache` when matching `design_rev_hash`; repaired procedural stadium hull + exact stadium volume formula (`L·W + ... - πr²`) | `native_cad_tests` (`N03`: `0.453×0.145×0.012 m`, consumed OCCT `1.156028 kg` & `ExactBrep` badge); `after_03_custom_freeform_occt.png` |
| **N01** — FixedWing/Airliner tailplane presentation coupling | `cad_mesh_builder.cpp` passed `params.rc_pitch * 15.0f` / `12.0f` without checking `is_analysis` | Gated control-surface deflection strictly behind `is_analysis ? 0.0f : ...` | `native_cad_tests` (`N01`: FixedWing & Airliner `analysis_mesh_sha256` invariant under `rc_pitch`) |
| **N10** — VTOL rotor CFD actuator disks placed on fixed circle | `app_workbench.cpp` placed VTOL disks at `arm_length_m * cos/sin` instead of duct coordinates | Added `compute_vtol_duct_mounts(params)` in `cad_mesh_builder.cpp` and routed `VTOL` CFD disk placement + `thrust_dir` through it | `native_cad_tests` (`N10`: front ducts tilt from `{0,0,1}` to `{1,0,0}`, aft ducts stay `{0,0,1}`) |
| **N07** — Non-uniform scalar maps, clamped `y+`, fake stress fallback, global `Damage FI` | Hardcoded `[0,120]` `y+` range, analytical stress formula when unsolved, divergent GPU/UI LUT formulas, flat global `Damage FI` rendered as local surface plot | Unified `ScalarTransferFunction` + exact shared CPU/GPU `eval_scientific_colormap` (`ParaViewCoolWarm`, `Viridis`, `Plasma`, `Turbo`), removed analytical stress fallback (`Stress field not solved yet`), detected constant `Damage FI` (`is_global_only=true`, local contour suppressed), enabled unlit scientific coloring | `native_cad_tests` (`N07`); `after_06_results_cp_viridis.png`, `after_09_viscous_yplus_turbo.png`, `after_10_nonlinear_stress_plasma.png`, `after_11_damage_global_suppression.png` |
| **N05** — Default `structural_youngs_modulus_pa` mismatch (`42e9` vs `45e9`) | `cad_types.hpp` & `freeform_sketch_cad.cpp` initialized `42e9` / `240 MPa` while `lookup_structural_material("cfrp_quasi_iso")` returns `45e9` / `500 MPa` | Synchronized default initialization (`45.0e9 Pa`, `500.0 MPa`) with `lab::lookup_structural_material("cfrp_quasi_iso")` | `native_cad_tests` (`N05`) |
| **N06 / D04** — Missing study run history & CFD->FEA coupling lineage | `AppWorkbench` tracked only latest `cfd_fea_cache` without structured study lineage | Added `StudyLineageRecord` & `study_history` linking Python screening, native CFD, native FEA, and `cfd_source_study_id` with `doc_rev` + SHA match (`CURRENT`/`STALE`) | `after_06`, `after_09`, `after_10` Results & Lineage tables |
| **N09** — Cross-part `0.25 mm` normal smoothing (`4000.0f` quantization) & low segment count | `cad_mesh_builder.cpp` welded vertices across distinct parts and coarse circle segments | Keyed normal smoothing on `(solid_id, face_id, 100000.0f)` (`0.01 mm`) and added adaptive `compute_chordal_circle_segments()` | `native_cad_tests` (chordal tessellation scaling) |
| **D10** — Embedded Python VLM labeled as 3D FVM/FEM | `app_workbench.cpp` showed `"Running 3D Mesher + FVM/FEM Solver..."`; `cad_mesh_builder.cpp` labeled F6-only as `"3D VLM + BL/Wave"` | Updated banners & solver metadata (`"Python VLM + Wingbox Screening"`, `"Not Solved (Structural-Only)"`) | `after_05_simulation_context.png`, `after_06_results_cp_viridis.png` |
| **S02** — Failed freeform feature left user without failed-node indicator | `FeatureNode` lacked `failed` / `error_detail` | Added `failed` / `error_detail` to `FeatureNode`, `last_failed_feature_id` tracking, red `[FAIL ...]` timeline indicator & historical fallback notice | `menus_and_panels.cpp`, `app_workbench.cpp`, `native_cad_tests` (`S02`) |
| **S03** — `direct_push_pull` overwrote user direction when `face_topo_id` resolved | `freeform_cad.py` called `_resolve_face_plane` before preserving `raw_dir`, and defaulted missing `face_id` to `0` | Preserved user `normal`/`direction` check, rejected missing `face_id`/`face_topo_id` when direction given, rejected non-3-vector/non-finite/tangent directions | `tests/cad/test_freeform_cad.py` (63/63 CAD + remediation pass) |
| **D07** — `wingbox_fea_fsi.py` silently defaulted omitted material props | Omitted `E_pa`/`nu`/`rho`/`yield_mpa` lacked provenance flags | Added `material_provenance_complete`, `material_provenance_status`, `material_provenance_warnings` forwarded through `solve_wingbox_shell_beam_fea` | `tests/acceptance/test_audit_remediation.py` (`test_d07_wingbox_material_provenance_disclosed`) |
| **S01** — Cross-process `aerolab.log` rename race & unowned Win32 dialogs (`0xc0000005` @ `0x4f1104`) | `worker_ipc.cpp` rotated a shared `logs/aerolab.log` across processes and called `GetOpenFileNameW` / `GetSaveFileNameW` with `hwndOwner=nullptr`; added `aerolab_unhandled_exception_filter` | Isolated log files per PID (`aerolab_<pid>.log`), bound `ofn.hwndOwner = GetActiveWindow()`, installed crash dump logger | Concurrent dual-instance standalone RC test (`P1_EXIT=0`, `P2_EXIT=0`) |

---

## 3. Graphics Modernization (`ViewportGL` & `gl_core_33.hpp`)

- **Linear-Light Studio PBR (`kMeshFrag`):** Added sRGB-to-linear conversion (`srgb_to_linear`), Cook-Torrance microfacet **GGX NDF**, **Smith-GGX geometry** (`smith_g1`), **Schlick Fresnel**, studio key + cool fill + IBL cubemap lighting, directional 3×3 PCF shadows, **ACES fitted tonemapper**, and single `linear_to_srgb` encode on opaque/translucent geometry.
- **Half-Res Screen-Space Ambient Occlusion (SSAO):** Added `prog_gbuf_` (view-space normal + depth pre-pass), `prog_ssao_` (16-tap oriented-hemisphere depth-range-checked occlusion), and `prog_ssao_blur_` (edge-aware bilateral filter), strictly modulating ambient/IBL light when `gfx.enable_ssao` is enabled and bypassing scientific scalar colormaps.
- **Configurable MSAA (`0x / 2x / 4x`):** `ViewportGL::ensure_fbo()` dynamically configures `GL_DEPTH24_STENCIL8` + multisample color buffers and queries `GL_SAMPLES` (`actual_msaa_samples()`).
- **Section-Cut Stencil Cross-Hatch Caps:** Added stencil parity fill (`GL_DECR_WRAP` / `GL_INCR_WRAP`) and `prog_cap_` clipped cross-section hatch fill (`after_04_section_cut_caps.png`).
- **Alpha-Blended Translucent Bucket:** Separated translucent triangles into `ebo_trans_` for post-opaque Fresnel alpha-blended rendering when `gfx.enable_transparency` is enabled.
- **Unlit Scientific Colormaps (`eval_scientific_colormap`):** Implemented `ParaViewCoolWarm`, `Viridis`, `Plasma`, and `Turbo` with shared C++/GLSL stop tables, `NaN` neutral gray masking, and out-of-range clip counters.
- **Strict Graphics-vs-Physics Isolation:** Verified across `Low`, `Medium`, and `High` presets, Ortho/Persp toggles, colormaps, and `visual_tessellation_scale` (`[0.5..2.0]`): `doc_meta.engineering_input_sha256`, `analysis_scene.analysis_mesh_sha256`, and computed physics (`total_mass_kg`, FEA/CFD) remain bitwise identical.

---

## 4. Professional CAD Application Shell (`menus_and_panels.cpp` & `app_workbench.cpp`)

- **Context-Driven Workbench Bar:** Organized top navigation into `Project`, `Design`, `Assembly`, `Simulation`, `Results`, and `Experiments` alongside vehicle family switcher, Command Palette (`Ctrl+K`), Graphics Quality shortcut, and `[Saved / Unsaved Rev]` indicator.
- **Template Picker & Unsaved Changes Guard:** Added `New Project & Template Picker` modal, `has_unsaved_changes()` JCS-SHA check, and `Unsaved Changes Guard` modal intercepting New / Open / window close `[X]`.
- **Hierarchical Model & Assembly Browser:** Displays Project ID, revision, engineering SHA, **Parametric Feature Timeline** (with failed-feature alerts), **Bodies & Assembly Occurrences** with validity badges (`[B-Rep]`, `[Param]`, `[Mesh]`, `[Decor]`), inline Visibility `[On/Off]`, context-menu Isolate / Fit Body, and separate display-only **Visual Appearances (`PbrAppearance`)** editor.
- **Precision Typed Inspector:** Replaced core engineering sliders with `edit_precision_float` / `edit_precision_int` (`InputFloat` + steppers, SI unit labels, range clamping tooltips, provenance tags `[User]`/`[Cat]`/`[Est]`, and `[R]` reset), reserving sliders strictly for presentation offsets/ranges.
- **Viewport Interaction & Measurement Tools:** Added top-right live-rotating **3D View Cube** (`Top`, `Front`, `Side`, `Back`, `Bot`, `Iso`) + `Persp/Ortho` (`O`) + `Fit` (`F`) + `Meas` (`M`) + `4V`, 3D ray picking on single click, Alt-hover field probe with LUT swatch, and 2-point 3D Distance & Face-Angle measurement overlay.
- **Dedicated Simulation Setup & Results Lineage Panels:** `Simulation Setup` surfaces pre-flight readiness checks and exact solver names; `Results & Lineage` hosts LUT/range controls, `study_history` lineage table, and Virtual vs Real Evidence scorecard.
- **Recoverable Docking Layout:** Persists interactive docking to `state/config/imgui_layout.ini` (leaving headless `--smoke-test` / `--benchmark-*` deterministic) with `View -> Reset Docking Window Layout`.

---

## 5. Before vs. After Performance Telemetry

Measured in visible OpenGL + DWM-paced window mode on local Windows host:

| Benchmark Metric | Baseline (`88c24155`, 90 frames) | After Modernization (`a460ad44`, 300 frames, High PBR+SSAO+4x MSAA) |
|---|---:|---:|
| **Benchmark200 Mean FPS** | `59.9846` | `59.8018` |
| **Benchmark200 Frame p50 / p95 (ms)** | `16.6117 / 17.3562` | `16.6463 / 17.4903` |
| **Benchmark200 CPU Render Mean (ms)** | `1.18087` | `2.55357` |
| **Benchmark200 Rebuilds / GPU Uploads in Loop** | `0 / 0` | `0 / 0` |
| **Benchmark200 Peak Working Set (MiB)** | `266.9` (`279,883,776 B`) | `307.5` (`322,428,928 B`) |
| **Benchmark2000 Mean FPS** (`60,400` tris) | `60.0067` | `59.8005` |
| **Benchmark2000 Frame p50 / p95 (ms)** | `16.7693 / 17.4794` | `16.6825 / 17.4495` |
| **Benchmark2000 CPU Render Mean (ms)** | `1.25992` | `2.45848` |
| **Benchmark2000 Selection Update (ms)** | `0.0008` | `0.0006` |

---

## 6. Verification & Standalone RC Packaging Evidence

All suites below executed sequentially after the final source/test edits:

1. **Core C++ Test Suite (`ctest --test-dir packages/engineering-core/build --output-on-failure`):** `16/16` passed (`100%`, `336.71 sec`).
2. **Native CAD & Engineering Test Suite (`ctest --test-dir apps/native/build --output-on-failure`):** `17/17` passed (`100%`, `788.28 sec`), including `native_cad_tests` (`168.95 sec`, verified without stale `.local/logs/aerolab.log` using per-PID `aerolab_<pid>.log` isolation) covering `N01`, `N03`, `N05`, `N07`, `N10`, chordal tessellation, graphics isolation, unsaved guard, picking & measurement regressions.
3. **Full Python Test Suite (`.\.local\cad-venv\Scripts\python.exe -m pytest -q`):** `1615 passed`, `11 skipped`, `0 failed` (`27m21s`).
4. **Repository Governance Checks:**
   - `python scripts/export_contracts.py --check` -> Passed (`WP1-WP3 schemas, capabilities and prospective policy lock match`).
   - `python scripts/reconcile_registry.py --check` -> Passed (`70 sources, 20 DEVELOPMENT campaigns; no physical acceptance`).
   - `python scripts/check_master_plan.py --check` -> Passed (`150 numbered tasks, 12 packages, 8 stages; P0A-004=done; next task=P0D-018`).
5. **Standalone Windows RC Packaging (`scripts/package_windows_app.py` on commit `a460ad44`):**
   - Archive: `dist/AerodynamicsLab-RC.zip` (`1,215,197,607 bytes`, SHA256 `de54f33b10f56a0e16e5740a43ecfe13f9b21c65635c4d8ea23831404edc48cb`).
   - Integrity & Runtime Probe: `12,788 / 12,788` payload files verified (`integrity_ok: true`, `runtime_capability_status: "capability_verified"`, `exact_cad_available: true`, `step_probe_bytes: 20342`).
   - Extracted Standalone Dual-Instance Execution: Extracted ZIP to `.local/results/rc_extracted_verify`, launched concurrent `--freeform-demo` and `--preset multirotor` processes; both exited `0` (`P1_EXIT=0`, `P2_EXIT=0`, `Install dir contains .local?: False`) and wrote 11 verified visual screenshots under `.local/results/modernization_after/` plus extracted RC screenshots (`rc_extracted_smoke.png`, `rc_extracted_concurrent2.png`).
