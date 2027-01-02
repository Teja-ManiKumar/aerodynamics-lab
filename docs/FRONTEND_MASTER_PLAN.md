# Frontend & 3D Clarity Master Plan (`Phase F-UI`: `UI-0`–`UI-6`)

Generated from canonical [`planning/tasks.json`](planning/tasks.json) (`updated=2027-01-02`). Edit `tasks.json`, then run `python scripts/check_master_plan.py --render`; direct edits fail `--check`.

## Locked Architecture & Scope

- **Single primary standalone offline shell:** `apps/native/` (C++20 + OpenGL 3.3 Core + Dear ImGui + local OCCT/Python workers).
- **Frozen/legacy shells (no new UI/server features):** `apps/desktop/ (Godot 4.7)`, `apps/web/`, `apps/api/ HTTP server`.
- **Baseline `main` commit:** `3cd987b6ce36a4e5071d58aff0aede76d293aeee`.
- **Execution order:** complete `UI-0` through `UI-6` sequentially before returning to canonical **`P0D-018+` / M21–M30** deep physics and independent physical validation.
- **Local branch disposition:** `antigravity/rc58-closeout` (`ad72b13`; follow-up local commits `965b70a`, `6258617`) — Selectively reconcile verified sculpted Ducted Quad-VTOL geometry from ad72b13 in UI-0-001; evaluate 965b70a (watertight shell, clear_idle_status, curve-aware B-Rep edges, dock layout) and 6258617 (adaptive eps=1e-5 OCCT quadrature) under UI-0 / UI-4 PRs with no bulk merge.
- **Scientific boundary:** UI polish, PBR lighting, and diagrams never modify physics, mesh fidelity, or physical acceptance (`0/20` independent campaigns unchanged).

## Stage Overview

| Stage | Title | Tasks | Exit Gate |
| --- | --- | ---: | --- |
| `UI-0` | Unification & Honesty Fixes | 3 | `UI-0-003` |
| `UI-1` | CAD Design System & Custom ImGui Widgets | 3 | `UI-1-003` |
| `UI-2` | Workbench Shell & Viewport Chrome | 4 | `UI-2-004` |
| `UI-3` | SolidWorks-Grade PBR 3D Rendering | 4 | `UI-3-004` |
| `UI-4` | Crisp OCCT B-Rep Edges & Mechanical Detail | 4 | `UI-4-004` |
| `UI-5` | Interactive CAD Tools, Diagrams & Simulation Workbench | 4 | `UI-5-004` |
| `UI-6` | Frontend Verification & Performance Gate | 3 | `UI-6-003` |

## Verified Baseline Anchors on `main` (`3cd987b`)

- `apps/native/src/app_workbench.cpp:214` — `reset_transient_results_and_replay()`; `:2525-2526` — `dock_left=0.22f`, `dock_right=0.28f`.
- `apps/native/src/menus_and_panels.cpp:2053-2054` — `RF Range`, `Stealth RCS Shaping`; `:2070` — `C++20 Physics & Electronics`.
- `apps/native/src/viewport_gl.cpp:235, 513` — `uShadowPass == 2` inverted ghost reflection; `:498-499` — `is_glass`/`is_glow` vertex-RGB heuristics; `:817, 846` — `64×64` `GL_RGBA8` CPU cubemap; `:360, 800` — `1024×1024` shadow map; `:292` — `aces_tonemap`.
- `apps/native/src/main.cpp:333-351` — single system TTF probe fallback to `AddFontDefault()`; `apps/native/CMakeLists.txt:22-52` — GLFW + Dear ImGui Docking (ImPlot not yet vendored).
- `packages/geometry/freeform_cad.py:888` — fixed `for k in range(1, 5):` B-Rep edge sampling.

## Phase F-UI -> Stage -> Task -> Todos

### Stage `UI-0` — Unification & Honesty Fixes (exit: `UI-0-003`)

<a name="ui-0-001"></a>
#### [ ] `UI-0-001` — Reconcile ad72b13 sculpted Ducted Quad-VTOL geometry onto main

- **actor:** `builder` | **language:** `C++20`, `Python` | **depends_on:** none
- **target_files:** `apps/native/src/cad_mesh_builder.cpp`, `apps/native/src/app_workbench.cpp`, `apps/native/tests/native_cad_tests.cpp`, `scripts/check_defect_register.py`, `FEATURE_MAP.md`
- **proof_file:** [docs/acceptance/UI-0-001.md](acceptance/UI-0-001.md)
- **acceptance:** Sculpted Ducted Quad-VTOL renders on main with `0` open and `0` non-manifold analysis edges, catalog motor mass wired, and `native_cad_tests` green.
- **todos:**
  1. [ ] Cherry-pick and review only the verified sculpted Ducted Quad-VTOL mesh builder, catalog motor mass wiring, and topology checks from local commit `ad72b13` (plus evaluate watertight shell fixes from `965b70a`).
  2. [ ] Confirm `build_cad_analysis_scene` produces a strictly watertight VTOL analysis shell (`open_boundary_edges == 0`, `nonmanifold_edges == 0`).
  3. [ ] Add/preserve regression test asserting sculpted VTOL rotor blade counts, catalog mass (`motor_ecoii_2807_1300kv`), and watertight topology.
  4. [ ] Record exact cherry-picked commit lineage in `docs/acceptance/UI-0-001.md` and capture baseline front/rear/top/side screenshots.
- **verify_commands:** `cmake -S apps/native -B apps/native/build -DCMAKE_BUILD_TYPE=Release` | `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `tests/unit/test_defect_register_guardrail.py`

<a name="ui-0-002"></a>
#### [ ] `UI-0-002` — Fix stale Worker Status refusal persistence on reset, edit, and undo

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-0-001`
- **target_files:** `apps/native/src/worker_ipc.hpp`, `apps/native/src/worker_ipc.cpp`, `apps/native/src/app_workbench.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-0-002.md](acceptance/UI-0-002.md)
- **acceptance:** Switching projects/families, editing, or undoing never leaves a stale `6-DoF Sim Refused` or cleared impact summary visible alongside an active timeline.
- **todos:**
  1. [ ] Add `WorkerIPC::clear_idle_status(...)` resetting idle `last_ok=true`, clearing `job_id`, `elapsed_ms`, `failure_reason`, and setting a clean idle summary only when `!busy_ && !status_.running`.
  2. [ ] Call `ipc_->clear_idle_status()` and clear `evidence.status_detail` inside `reset_transient_results_and_replay()` (`apps/native/src/app_workbench.cpp:214`).
  3. [ ] Clear stale idle refusal/impact summaries in `rebuild_geometry()` when `discard_live_fields || discard_refusal` fires on edit or undo (addressing `A184` follow-up).
  4. [ ] Add regression test reproducing refused `CustomPart` 6-DoF -> switch to `VTOL` and edit/undo after refusal -> asserting `6-DoF Sim Refused` never persists alongside a playing timeline.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-0-003"></a>
#### [ ] `UI-0-003` — Relocate RF Range / Stealth RCS Shaping and badge analytic estimates honestly

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-0-002`
- **target_files:** `apps/native/src/menus_and_panels.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-0-003.md](acceptance/UI-0-003.md)
- **acceptance:** Every analytic screening control and readout is separated from geometry inputs and explicitly labeled `ANALYTIC ESTIMATE` in-UI and in tooltips.
- **todos:**
  1. [ ] Move `RF Range` and `Stealth RCS Shaping` (`apps/native/src/menus_and_panels.cpp:2053-2054`) out of core geometry parameters into a dedicated collapsible `Analytic Screening & Survivability` section.
  2. [ ] Add visible `ANALYTIC ESTIMATE` badge and disabled disclaimer under `C++20 Physics & Electronics` (`menus_and_panels.cpp:2070`) distinguishing closed-form screening from FEA/CFD/EM solvers.
  3. [ ] Add honest hover tooltips specifying exact closed-form assumptions (Friis FSPL + ITU-R P.838 rain; `0.08x` shape factor; display-only zebra stripes).
  4. [ ] Verify live screenshots show zero conflation between analytic estimates and verified solver outputs.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`


### Stage `UI-1` — CAD Design System & Custom ImGui Widgets (exit: `UI-1-003`)

<a name="ui-1-001"></a>
#### [ ] `UI-1-001` — Implement semantic Dark Graphite and Light Studio theme token system

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-0-003`
- **target_files:** `apps/native/src/ui_theme.hpp`, `apps/native/src/ui_theme.cpp`, `apps/native/CMakeLists.txt`, `apps/native/src/main.cpp`
- **proof_file:** [docs/acceptance/UI-1-001.md](acceptance/UI-1-001.md)
- **acceptance:** Instant Dark/Light theme switching applies cleanly with `>= 4.5:1` text contrast and leaves document dirty state unchanged.
- **todos:**
  1. [ ] Create `ui_theme.hpp/.cpp` defining semantic palette tokens (`surface_canvas`, `surface_panel`, `surface_elevated`, `border_subtle`, `text_primary`, `text_muted`, `accent_primary`, `status_real_solver`, `status_analytic`, `status_refused`, `status_unvalidated`).
  2. [ ] Ship both Dark Graphite and Light Studio presets persisted in user UI preferences without altering engineering documents or dirty flags.
  3. [ ] Remove scattered hard-coded `ImVec4(...)` styling literals from panel headers and status labels.
  4. [ ] Add unit test asserting WCAG AA contrast ratio (`>= 4.5:1`) for primary/muted text and semantic badges across both themes.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-1-002"></a>
#### [ ] `UI-1-002` — Bundle offline high-DPI Sans, Mono, and monochrome CAD icon font atlas

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-1-001`
- **target_files:** `apps/native/assets/fonts/NOTICE.txt`, `apps/native/src/ui_fonts.hpp`, `apps/native/src/ui_fonts.cpp`, `apps/native/src/main.cpp`, `apps/native/CMakeLists.txt`
- **proof_file:** [docs/acceptance/UI-1-002.md](acceptance/UI-1-002.md)
- **acceptance:** Zero fallback to ImGui's legacy bitmap font across Windows, Ubuntu, and macOS builds at `100%`–`150%` DPI with verified offline licenses.
- **todos:**
  1. [ ] Bundle open-licensed (SIL OFL) Sans UI font, Mono numeric font, and crisp monochrome CAD icon glyph subset inside `apps/native/assets/fonts/` with full license notice.
  2. [ ] Replace single OS-TTF probe and `AddFontDefault()` fallback (`apps/native/src/main.cpp:333-351`) with deterministic offline font-atlas loader scaling cleanly for `100%`, `125%`, and `150%` DPI.
  3. [ ] Expose semantic font handles (`font_ui`, `font_ui_semibold`, `font_mono`, `font_icon`) via `ui_fonts.hpp`.
  4. [ ] Confirm Windows/Ubuntu/macOS packaging bundles fonts cleanly and SBOM/NOTICE records licenses.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release --output-on-failure`
- **planned_tests:** `tests/unit/test_font_assets_bundle.py`

<a name="ui-1-003"></a>
#### [ ] `UI-1-003` — Build non-clipping 2-column precision inputs, wrapped cards, and status badges

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-1-002`
- **target_files:** `apps/native/src/ui_widgets.hpp`, `apps/native/src/ui_widgets.cpp`, `apps/native/src/menus_and_panels.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-1-003.md](acceptance/UI-1-003.md)
- **acceptance:** All migrated precision rows, telemetry cards, and badges render without horizontal clipping or overflow scrollbars at `340 px` width.
- **todos:**
  1. [ ] Implement reusable `precision_row_float/int` 2-column widget (`ImGuiTable` layout: fixed wrapping label column + tabular-mono input + unit chip + reset button).
  2. [ ] Implement `telemetry_card(...)` with automatic wrapping and scientific-notation formatting (`I01` safety for tiny/huge values and long refusal messages).
  3. [ ] Implement semantic `status_badge(...)` (`REAL_SOLVER`, `ANALYTIC ESTIMATE`, `REFUSED`, `UNVALIDATED`, `DEVELOPMENT`).
  4. [ ] Migrate right inspector inputs and `C++20 Physics & Electronics` readouts onto the new widgets with zero horizontal overflow at `340 px` panel width.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`


### Stage `UI-2` — Workbench Shell & Viewport Chrome (exit: `UI-2-004`)

<a name="ui-2-001"></a>
#### [ ] `UI-2-001` — Build top workspace bar and grouped Icon-Above-Label Command Ribbon

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-1-003`
- **target_files:** `apps/native/src/ui_chrome.hpp`, `apps/native/src/ui_chrome.cpp`, `apps/native/src/menus_and_panels.cpp`, `apps/native/CMakeLists.txt`
- **proof_file:** [docs/acceptance/UI-2-001.md](acceptance/UI-2-001.md)
- **acceptance:** Every ribbon group fits cleanly at `1280×720` (with overflow chevron where needed) and exposes honest icon-above-label commands + tooltips.
- **todos:**
  1. [ ] Create unified top workspace switcher (`Project`, `Design`, `Assembly`, `Simulation`, `Results`, `Experiments`) with active-preset picker, document save badge, theme switch, and `Cmd Palette (Ctrl+K)`.
  2. [ ] Replace flat text button strips with grouped Icon-Above-Label Command Ribbon sections (`Create`, `Modify`, `Inspect`, `Solve`, `Display`).
  3. [ ] Attach rich tooltips (command name, solver honesty class, shortcut, one-line physical scope) to every ribbon button.
  4. [ ] Verify keyboard navigation and ribbon responsiveness across `1280×720` through `2560×1440` with zero clipped labels.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-2-002"></a>
#### [ ] `UI-2-002` — Rebuild non-clipping left Browser (>= 260 px) with visibility eyes and status pills

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-2-001`
- **target_files:** `apps/native/src/app_workbench.cpp`, `apps/native/src/menus_and_panels.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-2-002.md](acceptance/UI-2-002.md)
- **acceptance:** Left Browser stays `>= 260 px`, truncates zero primary actions, toggles visibility cleanly without dirtying engineering hashes, and scrolls 200+ items smoothly.
- **todos:**
  1. [ ] Enforce minimum left Browser dock width `>= 260 px` in `DockBuilder` (`app_workbench.cpp:2525`) with clamped splitter bounds.
  2. [ ] Add per-body / per-occurrence visibility eye toggle, isolate/suppress action, hover-full-label tooltip, and compact status pills (`PARAM`, `EXACT BREP`, `SUPP`, `ERROR`).
  3. [ ] Separate `Worker Status` into a docked non-crowded footer card showing active job state, session/job ID, elapsed time, and wrapped diagnostic text.
  4. [ ] Verify 200-part assembly tree scrolling, search filter, and eye toggles preserve engineering identity unchanged.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-2-003"></a>
#### [ ] `UI-2-003` — Rebuild non-clipping right Contextual Inspector (>= 340 px) with sub-tabs and banners

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-2-002`
- **target_files:** `apps/native/src/app_workbench.cpp`, `apps/native/src/menus_and_panels.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-2-003.md](acceptance/UI-2-003.md)
- **acceptance:** Right Inspector enforces `>= 340 px` width, renders all three sub-tab headers intact, and displays wrapped refusal/warning banners without clipping.
- **todos:**
  1. [ ] Enforce minimum right Inspector dock width `>= 340 px` (`app_workbench.cpp:2526`) with persistent user splitter width clamped safely on resize.
  2. [ ] Organize sub-tabs (`Parameters`, `Simulation`, `Results`) with full non-ellipsized tab headers and context-aware section defaults.
  3. [ ] Render sticky inline warning/refusal banners (severity icon, root-cause code, affected CAD solid IDs, actionable remediation button where supported).
  4. [ ] Confirm zero horizontal scrollbars across all three sub-tabs at `1280×720` and `1920×1080`.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-2-004"></a>
#### [ ] `UI-2-004` — Add interactive 3D ViewCube, floating Display/Camera pill, and bottom Parametric Timeline

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-2-003`
- **target_files:** `apps/native/src/viewport_gl.hpp`, `apps/native/src/viewport_gl.cpp`, `apps/native/src/ui_chrome.cpp`, `apps/native/src/menus_and_panels.cpp`
- **proof_file:** [docs/acceptance/UI-2-004.md](acceptance/UI-2-004.md)
- **acceptance:** 3D ViewCube snaps to all 26 view directions, floating pill switches modes cleanly, and bottom Timeline + Status Bar stay non-overlapping at `1280×720`.
- **todos:**
  1. [ ] Replace flat view-cube buttons with a real interactive shaded 3D ViewCube overlay (faces, edges, corners, Home/Fit button, smooth quaternion camera snap).
  2. [ ] Add floating bottom-center translucent Display/Camera pill (`Shaded + Edges`, `RealView`, `Wireframe`, `Zebra`, `Section Cut`, `Persp/Ortho`, `4-View`, `Grid`).
  3. [ ] Add bottom Parametric Timeline strip showing ordered feature icons, rollback bar marker, failed-feature highlight, plus concise Status Bar (units, cursor XYZ, active solver state, FPS).
  4. [ ] Verify view/camera interactions never mark the engineering document dirty.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`


### Stage `UI-3` — SolidWorks-Grade PBR 3D Rendering (exit: `UI-3-004`)

<a name="ui-3-001"></a>
#### [ ] `UI-3-001` — Delete inverted floor ghost reflection pass (uShadowPass == 2)

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-2-004`
- **target_files:** `apps/native/src/viewport_gl.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-3-001.md](acceptance/UI-3-001.md)
- **acceptance:** Zero occurrences of `uShadowPass == 2` inverted reflection remain; studio floor displays only clean soft contact shadows with zero ghost geometry.
- **todos:**
  1. [ ] Remove vertex and fragment `uShadowPass == 2` inverted mirror reflection branches (`apps/native/src/viewport_gl.cpp:235, 513`) and their draw invocation.
  2. [ ] Replace with a clean matte studio shadow-catcher ground plane receiving soft shadows and subtle horizon gradient fade.
  3. [ ] Verify zero orphaned uniforms or GL warnings during shader compilation.
  4. [ ] Capture before/after screenshots confirming absence of the inverted ghost beneath the VTOL and fixed-wing models.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-3-002"></a>
#### [ ] `UI-3-002` — Replace vertex-RGB heuristics with explicit per-part PBR material IDs

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-3-001`
- **target_files:** `apps/native/src/cad_mesh_builder.hpp`, `apps/native/src/cad_mesh_builder.cpp`, `apps/native/src/viewport_gl.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-3-002.md](acceptance/UI-3-002.md)
- **acceptance:** Zero RGB-based material classification remains; dark-blue opaque metal renders opaque while explicit canopy glass renders Fresnel transmissive.
- **todos:**
  1. [ ] Add explicit `mat_id` / `mat_flags` attribute on `MeshVertex` and remove RGB heuristics `is_glass` / `is_glow` (`apps/native/src/viewport_gl.cpp:498-499`).
  2. [ ] Upload a compact GPU material UBO (`metallic`, `roughness`, `clearcoat`, `clearcoat_roughness`, `ior`, `transmission`, `emissive`, `pattern_id`).
  3. [ ] Ship physically grounded presets: woven CFRP (procedural anisotropic weave), satin gunmetal titanium, anodized aluminum, matte elastomer, and tinted Fresnel canopy glass.
  4. [ ] Add negative test ensuring a dark-blue painted opaque aluminum bracket does NOT turn into glass.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-3-003"></a>
#### [ ] `UI-3-003` — Replace 64x64 CPU cubemap with studio softbox PMREM/IBL and BRDF LUT

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-3-002`
- **target_files:** `apps/native/src/viewport_ibl.hpp`, `apps/native/src/viewport_ibl.cpp`, `apps/native/src/viewport_gl.cpp`, `apps/native/CMakeLists.txt`
- **proof_file:** [docs/acceptance/UI-3-003.md](acceptance/UI-3-003.md)
- **acceptance:** Studio softbox PMREM mip chain + BRDF LUT render smooth metallic/clearcoat specular reflections with zero blocky `64×64` artifacts and `< 150 ms` init.
- **todos:**
  1. [ ] Replace the `64×64` `GL_RGBA8` CPU cubemap (`apps/native/src/viewport_gl.cpp:817, 846`) with an offline float16/RGBA16F studio softbox environment (overhead key strip, cool fill, warm rim).
  2. [ ] Generate prefiltered GGX specular PMREM mip chain (`5` roughness mips) + diffuse irradiance cubemap + split-sum `D_GGX` 2D BRDF integration LUT at startup on GPU (with deterministic fallback if `RGBA16F` unavailable).
  3. [ ] Sample split-sum IBL across metals and clearcoated CFRP for authentic SolidWorks/KeyShot-style specular ribbons.
  4. [ ] Check startup overhead stays `< 150 ms` on baseline iGPU and zero GL errors occur.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-3-004"></a>
#### [ ] `UI-3-004` — Upgrade shadows (2048x2048 PCF), SSAO, HDR AgX tone mapping, and adaptive 4x MSAA

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-3-003`
- **target_files:** `apps/native/src/viewport_gl.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-3-004.md](acceptance/UI-3-004.md)
- **acceptance:** `2048×2048` soft shadows, tuned SSAO, HDR AgX resolve, and adaptive `4×` MSAA pass with zero GL errors and unchanged scientific field values.
- **todos:**
  1. [ ] Upgrade shadow map from `1024×1024` (`viewport_gl.cpp:360, 800`) to `2048×2048` `GL_DEPTH_COMPONENT24` with tight frustum fit, normal-offset bias, and rotated Poisson/PCF soft filtering.
  2. [ ] Tune bilateral SSAO (`kSsaoFrag` / `kSsaoBlurFrag`, `:101, :171`) for crisp duct/wing-root crevice contact occlusion without halos.
  3. [ ] Switch final shading resolve to linear HDR `RGBA16F` FBO with **AgX** tone mapping (replacing `aces_tonemap` at `:292`) while keeping scientific colormaps bypass-unlit and exact.
  4. [ ] Enable adaptive `4×` MSAA with clean resolve fallback to `2×`/`0×` when hardware limits require, and confirm `Low` graphics preset never alters physics or mesh fidelity.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`


### Stage `UI-4` — Crisp OCCT B-Rep Edges & Mechanical Detail (exit: `UI-4-004`)

<a name="ui-4-001"></a>
#### [ ] `UI-4-001` — Upgrade B-Rep edge tessellation to curvature-adaptive sampling

- **actor:** `builder` | **language:** `Python` | **depends_on:** `UI-3-004`
- **target_files:** `packages/geometry/freeform_cad.py`, `tests/cad/test_brep_edge_sampling.py`
- **proof_file:** [docs/acceptance/UI-4-001.md](acceptance/UI-4-001.md)
- **acceptance:** Straight edges emit exactly `1` segment, curved edges satisfy chordal/angular deflection tolerance (no 4-segment octagons), and `tests/cad` passes.
- **todos:**
  1. [ ] Replace fixed `for k in range(1, 5):` (`packages/geometry/freeform_cad.py:888`) with curve-type and curvature-adaptive sampling (`GeomAbs_Line` -> `1` segment; circles/BSplines scaled via angular/chordal deflection).
  2. [ ] Reconcile `6258617` (`converged_volume_properties(..., eps=1e-5)`) and `965b70a` curve-sampling work cleanly.
  3. [ ] Add unit test asserting straight edges emit `1` segment, filleted/circular arcs emit smooth bounded segments meeting chordal tolerance, and edge IDs remain intact.
  4. [ ] Verify zero regressions across full `tests/cad`.
- **verify_commands:** `pytest tests/cad/test_brep_edge_sampling.py tests/cad -q`
- **planned_tests:** `tests/cad/test_brep_edge_sampling.py`

<a name="ui-4-002"></a>
#### [ ] `UI-4-002` — Separate sharp creases from tangent seams with exact OCCT normals and IDs

- **actor:** `builder` | **language:** `Python`, `C++20` | **depends_on:** `UI-4-001`
- **target_files:** `packages/geometry/freeform_cad.py`, `apps/native/src/cad_mesh_builder.cpp`, `tests/cad/test_brep_edge_sampling.py`
- **proof_file:** [docs/acceptance/UI-4-002.md](acceptance/UI-4-002.md)
- **acceptance:** Exported mesh metadata cleanly separates sharp creases, tangent seams, exact normals, and persistent face/edge IDs with round-trip test proof.
- **todos:**
  1. [ ] Classify every exported B-Rep edge via face dihedral/continuity (`GeomAbs_C0` sharp crease vs `G1`/`G2` tangent seam vs smooth interior).
  2. [ ] Preserve exact OCCT analytical/BSpline surface normals in the display mesh payload instead of recomputing faceted averages.
  3. [ ] Attach persistent face/edge topology IDs to edges and triangles so UI selection maps cleanly back to exact B-Rep entities.
  4. [ ] Add test asserting a filleted block distinguishes sharp corner seams from tangent fillet boundary seams.
- **verify_commands:** `pytest tests/cad -q` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `tests/cad/test_brep_edge_sampling.py`

<a name="ui-4-003"></a>
#### [ ] `UI-4-003` — Render anti-aliased depth-biased edges with face/edge hover selection

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-4-002`
- **target_files:** `apps/native/src/viewport_gl.cpp`, `apps/native/src/app_workbench.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-4-003.md](acceptance/UI-4-003.md)
- **acceptance:** `Shaded + Edges` and `RealView` show crisp anti-aliased edges with zero z-fighting and live face/edge hover highlighting matching exact topology IDs.
- **todos:**
  1. [ ] Render screen-space width-controlled, alpha anti-aliased, depth-biased edges (sharp creases solid dark, tangent seams subtle/toggleable) eliminating z-fighting.
  2. [ ] Wire `Shaded + Edges` (default engineering mode) and `RealView` (tangent seams hidden, full PBR softbox IBL + glass/CFRP) cleanly in the Display pill.
  3. [ ] Add live face and edge hover pre-selection highlight using GPU ID buffer or ray-hit mapping onto persistent topology IDs.
  4. [ ] Confirm zero edge z-fighting across zoom range `0.05 m` to `50 m`.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-4-004"></a>
#### [ ] `UI-4-004` — Add mechanical detail to procedural aircraft generators

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-4-003`
- **target_files:** `apps/native/src/cad_mesh_builder.cpp`, `apps/native/tests/native_cad_tests.cpp`
- **proof_file:** [docs/acceptance/UI-4-004.md](acceptance/UI-4-004.md)
- **acceptance:** All updated procedural aircraft families pass watertightness checks, carry explicit PBR `mat_id` assignments, and show sharp CAD close-up mechanical detail.
- **todos:**
  1. [ ] Add duct stator struts, intake/exit lip fillets, domed hub spinners, recessed nose EO/IR optical bezel, and panel/hatch seam detail across VTOL, Multirotor, Fixed-Wing, and Jet procedural generators.
  2. [ ] Maintain strictly watertight analysis shells (`open_boundary_edges == 0`, `nonmanifold_edges == 0`) on every updated family.
  3. [ ] Assign explicit `mat_id` values (`UI-3-002`) for CFRP ducts, titanium spinners, dark elastomer mounts, and Fresnel optical lenses.
  4. [ ] Add golden topology + triangle-budget assertions ensuring no silent geometry decimation or solver-cap surprises.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`


### Stage `UI-5` — Interactive CAD Tools, Diagrams & Simulation Workbench (exit: `UI-5-004`)

<a name="ui-5-001"></a>
#### [ ] `UI-5-001` — Implement 3D transform gizmos and live translucent operation previews

- **actor:** `builder` | **language:** `C++20`, `GLSL` | **depends_on:** `UI-4-004`
- **target_files:** `apps/native/src/viewport_gizmo.hpp`, `apps/native/src/viewport_gizmo.cpp`, `apps/native/src/app_workbench.cpp`, `apps/native/src/freeform_sketch_cad.cpp`
- **proof_file:** [docs/acceptance/UI-5-001.md](acceptance/UI-5-001.md)
- **acceptance:** 3D gizmos and live operation previews commit atomic undoable edits on confirm and leave document state unchanged on `Esc` cancel.
- **todos:**
  1. [ ] Add interactive 3D translate/rotate/scale triad gizmos with axis/plane lock, Shift snap increments, and live numeric drag readout tied to Undo/Redo.
  2. [ ] Add live translucent preview shells for `extrude`, `extrude_cut` (red subtract tint), `revolve`, and `fillet` prior to commit.
  3. [ ] Keep drag previews display-only until mouse-release commits one atomic command/snapshot.
  4. [ ] Test drag cancel (`Esc`) leaves geometry and engineering hash untouched.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-5-002"></a>
#### [ ] `UI-5-002` — Add 3D measurement, clearance, and plane/datum callouts in-viewport

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-5-001`
- **target_files:** `apps/native/src/viewport_overlays.hpp`, `apps/native/src/viewport_overlays.cpp`, `apps/native/src/menus_and_panels.cpp`
- **proof_file:** [docs/acceptance/UI-5-002.md](acceptance/UI-5-002.md)
- **acceptance:** In-viewport measurement and datum callouts match `lab_core` double-precision outputs and leave document hashes untouched.
- **todos:**
  1. [ ] Render crisp screen-aligned 3D leader lines and pill callouts for point-to-point distance, angle, diameter, minimum rotor-tip clearance, and CoG/datum axes.
  2. [ ] Display active SI/imperial unit conversion matching user preference with full double-precision readout on hover.
  3. [ ] Ensure measurement overlays are display-only and never alter engineering hashes or trigger dirty state.
  4. [ ] Add regression test asserting clearance callout matches `lab_core` numeric clearance output.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-5-003"></a>
#### [ ] `UI-5-003` — Add inline visual parameter diagrams for wings, airfoils, propellers, and ducts

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-5-002`
- **target_files:** `apps/native/src/ui_diagrams.hpp`, `apps/native/src/ui_diagrams.cpp`, `apps/native/src/menus_and_panels.cpp`
- **proof_file:** [docs/acceptance/UI-5-003.md](acceptance/UI-5-003.md)
- **acceptance:** Inline parameter diagrams reflect live geometry parameters accurately in both themes at `340 px` width with `< 0.5 ms` frame overhead.
- **todos:**
  1. [ ] Build compact vector `ImDrawList` mini-diagrams showing NACA airfoil camber/thickness, wing planform (sweep/taper/washout), blade twist distribution, and duct clearance geometry.
  2. [ ] Update diagrams live from active `AircraftDesignParams` with dimension arrows highlighting the currently hovered/focused input field.
  3. [ ] Reuse semantic theme tokens (`ui_theme.hpp`) so diagrams read crisply in both Dark Graphite and Light Studio themes.
  4. [ ] Confirm diagrams add `< 0.5 ms` frame cost and zero clipping at `340 px` Inspector width.
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`

<a name="ui-5-004"></a>
#### [ ] `UI-5-004` — Integrate synchronized simulation timeline scrubber and docked ImPlot telemetry charts

- **actor:** `builder` | **language:** `C++20` | **depends_on:** `UI-5-003`
- **target_files:** `apps/native/CMakeLists.txt`, `apps/native/src/ui_telemetry_plots.hpp`, `apps/native/src/ui_telemetry_plots.cpp`, `apps/native/src/menus_and_panels.cpp`
- **proof_file:** [docs/acceptance/UI-5-004.md](acceptance/UI-5-004.md)
- **acceptance:** Synchronized scrubber and docked ImPlot telemetry charts stay locked to active trajectory frames, display exact SI units, and clear on design invalidation.
- **todos:**
  1. [ ] Vendor pinned offline ImPlot (MIT license, zero runtime CDN/network) in `apps/native/CMakeLists.txt` and record it in `SBOM_CycloneDX.json` / `NOTICE`.
  2. [ ] Add synchronized simulation playback scrubber (`play/pause`, `step`, speed, cursor time) linked bidirectionally to the 3D viewport vehicle pose and trajectory marker.
  3. [ ] Plot linked telemetry channels (altitude, airspeed, battery voltage/current/SOC, motor temps, CFD/FEA residuals) with unit labels, zoom/pan, and honest `N/A` gaps for missing histories.
  4. [ ] Confirm switching/editing projects clears stale plot curves immediately (`UI-0-002` invariant).
- **verify_commands:** `cmake --build apps/native/build --config Release --parallel 4` | `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure`
- **planned_tests:** `apps/native/tests/native_cad_tests.cpp`


### Stage `UI-6` — Frontend Verification & Performance Gate (exit: `UI-6-003`)

<a name="ui-6-001"></a>
#### [ ] `UI-6-001` — Automated zero-clipping layout matrix across 4 resolutions, 2 themes, and 100-150% DPI

- **actor:** `builder` | **language:** `C++20`, `Python` | **depends_on:** `UI-5-004`
- **target_files:** `apps/native/tests/native_cad_tests.cpp`, `tests/acceptance/test_ui_layout_matrix.py`
- **proof_file:** [docs/acceptance/UI-6-001.md](acceptance/UI-6-001.md)
- **acceptance:** All `24` resolution × theme × DPI combinations pass zero-clipping assertions with saved visual inspection captures.
- **todos:**
  1. [ ] Add automated layout telemetry check verifying every panel, ribbon item, sub-tab header, and precision row stays unclipped with zero unwanted horizontal scrollbars.
  2. [ ] Run matrix across `1280×720`, `1366×768`, `1920×1080`, `2560×1440` × `{Dark Graphite, Light Studio}` × `{100%, 125%, 150%}` DPI.
  3. [ ] Save organized screenshot captures under `.local/results/phase-f-ui/` and visually inspect representative outliers.
  4. [ ] Fail CI immediately on any overflow/clipping assertion regression.
- **verify_commands:** `ctest --test-dir apps/native/build -C Release -R native_cad_tests --output-on-failure` | `pytest tests/acceptance/test_ui_layout_matrix.py -q`
- **planned_tests:** `tests/acceptance/test_ui_layout_matrix.py`

<a name="ui-6-002"></a>
#### [ ] `UI-6-002` — Baseline iGPU performance (>= 60 FPS, <= 1.0 GB RAM) and golden visual capture gate

- **actor:** `builder` | **language:** `C++20`, `Python` | **depends_on:** `UI-6-001`
- **target_files:** `tests/acceptance/test_ui_perf_gate.py`, `FEATURE_MAP.md`
- **proof_file:** [docs/acceptance/UI-6-002.md](acceptance/UI-6-002.md)
- **acceptance:** Baseline iGPU hits `>= 60 FPS` and `<= 1.0 GB` RAM with `0` GL errors, bit-identical physics across graphics tiers, and complete golden captures.
- **todos:**
  1. [ ] Run headless/visible 600-frame native benchmark on baseline integrated GPU host across VTOL, Fixed-Wing, Multirotor, and 200-part assembly scenes.
  2. [ ] Verify sustained `>= 60 FPS`, resident RAM `<= 1.0 GB`, `0` OpenGL errors, and clean exit across Dark + Light themes.
  3. [ ] Verify `Low` graphics mode reduces GPU cost only while keeping mesh/physics/digest outputs bit-identical.
  4. [ ] Capture and archive golden reference screenshots (`Shaded + Edges`, `RealView`, `Section Cut`, `Simulation + ImPlot`) for future visual regression checks.
- **verify_commands:** `pytest tests/acceptance/test_ui_perf_gate.py -q`
- **planned_tests:** `tests/acceptance/test_ui_perf_gate.py`

<a name="ui-6-003"></a>
#### [ ] `UI-6-003` — Phase F-UI exit proof and clean handoff back to P0D-018+ / M21-M30

- **actor:** `builder` | **language:** `Python` | **depends_on:** `UI-6-002`
- **target_files:** `docs/ACCEPTANCE_LEDGER.md`, `docs/MASTER_PLAN.md`, `docs/FRONTEND_MASTER_PLAN.md`
- **proof_file:** [docs/acceptance/UI-6-003.md](acceptance/UI-6-003.md)
- **acceptance:** `Phase F-UI` software exit passes with `25/25` frontend tasks verified, green CI, offline smoke proof, and clean handoff to `P0D-018+`.
- **todos:**
  1. [ ] Verify all `24` upstream `UI-*` tasks have checked proofs, green Windows + Ubuntu + macOS native CI, and refreshed `FEATURE_MAP.md`.
  2. [ ] Package and smoke-test a standalone offline Windows release candidate verifying fonts, shaders, ImPlot license, and zero runtime network dependency.
  3. [ ] Record explicit handoff back to canonical `P0D-018+` / `M21–M30` deep physics and independent physical validation tracks without conflating UI polish with physical acceptance (`0/20` unchanged).
- **verify_commands:** `python scripts/check_master_plan.py --check` | `python scripts/reconcile_registry.py --check` | `python scripts/export_contracts.py --check`
- **planned_tests:** `tests/integration/test_master_plan.py`

Frontend task count: **25**; checked **0**, unchecked **25**.
