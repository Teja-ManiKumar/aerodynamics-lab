# Aerodynamics Lab — Original Phase 11: Industrial-Grade Desktop Product and Performance Report

**Starting Commit:** `d73565b3d28ac5f212bf9277baa457c250455a25`  
**Previous Green CI:** `https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/49241763648` (`6/6` jobs green)  
**Machine-Readable Evidence:** [`docs/review/vv_phase11_desktop_performance.json`](vv_phase11_desktop_performance.json) (preserving all historical `vv_after_phase_*.json`, `vv_phase5..10_*.json` artifacts, `docs/planning/tasks.json`, and Electrophysics Lab completely untouched).

---

## 1. Incremental Classification (`RETAIN / EXTEND / REPAIR / ADD / DEFER`)

| Subsystem / File | Classification | Summary of Disposition |
|---|---|---|
| [`credibility.py`](../../packages/physics/validation/credibility.py), [`desktop_runner.py`](../../packages/physics/scenarios/desktop_runner.py), [`universal_inventor.py`](../../packages/physics/dynamics/universal_inventor.py), [`worker_ipc.cpp`](../../apps/native/src/worker_ipc.cpp), [`PHASE_10_SCIENTIFIC_EVIDENCE_VALIDATION_REPORT.md`](PHASE_10_SCIENTIFIC_EVIDENCE_VALIDATION_REPORT.md) | **REPAIR** | Fixed Section 2.1–2.4 Phase 10 consistency gaps before desktop performance work: `propagate_upstream_qualification` no longer permits `promoted_to_validated=True` when `unsupported_reason` or `outside_domain` is active, separating `model_validated` from `adverse_outcome_predicted` when `limit_exceeded=True` and supporting `NumericalStatus.ITERATIVE_NOT_APPLICABLE`; `desktop_runner.py` stopped hardcoding `iterative_converged=True` and reports explicit RK4 non-iterative status + temporal Richardson local proxy; invention outputs expose `placement_provenance`, `yaw_torque_provenance`, and `assumption_disclosures`; Phase 10 report distinguishes pre-Phase-5 (`4.075%`) vs latest Phase 5 (`1.762%`) Lift GCI. |
| [`engineering_document.hpp`](../../packages/engineering-core/include/lab/engineering_document.hpp), [`engineering_document.cpp`](../../packages/engineering-core/src/engineering_document.cpp), [`menus_and_panels.cpp`](../../apps/native/src/menus_and_panels.cpp), [`engineering_suites_ui.cpp`](../../apps/native/src/engineering_suites_ui.cpp), [`pro_panels_ui.cpp`](../../apps/native/src/pro_panels_ui.cpp), [`viewport_post_and_sharing.cpp`](../../apps/native/src/viewport_post_and_sharing.cpp) | **REPAIR & EXTEND** | Exposed Unicode/long-path-safe `lab::to_fs_path` and `lab::create_directories_long_safe`; repaired `lab::resolve_writable_state_dir` so installed/packaged distributions (containing `package_manifest.json` or lacking `.git`) never write to `.local/` inside the install tree and instead resolve OS user directories (`LOCALAPPDATA`/`APPDATA`, macOS `~/Library`, XDG dirs, or `AEROFORGE_STATE_DIR`); eliminated remaining CWD-relative `.local/` writes and `"data/community_hub_index.json"` lookups across native UI panels. |
| [`worker_ipc.hpp`](../../apps/native/src/worker_ipc.hpp), [`worker_ipc.cpp`](../../apps/native/src/worker_ipc.cpp), [`app_workbench.hpp`](../../apps/native/src/app_workbench.hpp), [`app_workbench.cpp`](../../apps/native/src/app_workbench.cpp), [`main.cpp`](../../apps/native/src/main.cpp), [`CMakeLists.txt`](../../apps/native/CMakeLists.txt), [`native_cad_tests.cpp`](../../apps/native/tests/native_cad_tests.cpp) | **REPAIR & EXTEND** | Added `WorkerLifecycleState` (`Idle`, `Queued`, `Starting`, `Running`, `CancellationRequested`, `Completed`, `Cancelled`, `TimedOut`, `Failed`, `ResultSuperseded`, `ResourceAdmissionRefused`), per-session isolated temp workspaces (`cache/native_ipc/session_<id>`), separate `log_dir` and `exports_dir`, Win32 `CreateJobObjectW(JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE)` and POSIX `setpgid`/`SIGTERM`→`SIGKILL` process-tree cleanup, active cancellation & per-command timeout budgets, `< 8 MiB` disk headroom check, project-switch `ResultSuperseded` guard, `--no-python` refusal status (`last_ok=false, skipped_no_python=true`), graceful `AppWorkbench::shutdown()` (replacing `std::exit(0)`), Win32 UTF-16→UTF-8 CLI argument conversion in `main.cpp`, and MSVC stack-hygiene hardening (heap `AppWorkbench`, out-of-line `run_phase11_native_tests()`, `/STACK:4194304`). |
| [`resources.py`](../../packages/desktop_worker/resources.py), [`metrics.py`](../../packages/desktop_worker/metrics.py), [`docs/contracts/wp1-wp3-1/lock.json`](../contracts/wp1-wp3-1/lock.json) | **REPAIR** | Added explicit macOS `sysctl` (`hw.memsize`, `hw.pagesize`) + `vm_stat` physical memory capacity parsing and `ps` process inventory/RSS observation instead of falling through to non-existent `/proc/meminfo`; unavailable peak/private counters return `None` rather than fabricated zero bytes, and unsupported OS targets raise `NotImplementedError`; refreshed `lock.json` for the updated `resources.py` hash without changing schemas or tolerances. |
| [`cad_types.hpp`](../../apps/native/src/cad_types.hpp), [`cad_mesh_builder.cpp`](../../apps/native/src/cad_mesh_builder.cpp), [`gl_core_33.hpp`](../../apps/native/src/gl_core_33.hpp), [`viewport_gl.hpp`](../../apps/native/src/viewport_gl.hpp), [`viewport_gl.cpp`](../../apps/native/src/viewport_gl.cpp) | **REPAIR & EXTEND** | Added `AppWorkbench::update_selection_presentation()` (`ViewportGL::set_selection_highlight` wireframe box) and switched UI tree/BOM clicks plus `--benchmark-200`/`--benchmark-2000` loop selection to presentation-only updates (preserving `doc_meta`, `evidence`, and `live_vlm_polar`); added `geometry_version` early-out caching, `glBufferSubData` capacity reuse, and instanced prototype hash skipping in `ViewportGL::upload_scene()`; fixed `Benchmark2000` triangle reporting to break down unique non-instanced (`2,160`) + instanced fastener (`58,240`) = `60,400` rendered triangles alongside `cpu_render_mean_ms` and buffer/rebuild counters. |
| [`windows_packaging.py`](../../packages/desktop_worker/windows_packaging.py), [`build_windows_launcher.py`](../../scripts/build_windows_launcher.py), [`build_windows_installer.py`](../../scripts/build_windows_installer.py) | **REPAIR** | Removed legacy `Godot_v4.7.2-stable_win64.exe` from `build_windows_launcher.py` so the branded launcher launches standalone `AerodynamicsLab.exe`; updated `stage_standalone_package` and `build_windows_installer.py` to bundle MinGW OpenMP/runtime DLLs (`libgomp-1.dll`, `libwinpthread-1.dll`, `libgcc_s_seh-1.dll`, `libdl.dll`) discovered via toolchain, support optional `python_runtime` staging, honestly disclose `python_venv_bundled=False` + `unavailable_without_external_or_bundled_python`, and lazy-import `project_workflow` so CI `verify_staged_package_integrity` succeeds with only `packages` on `sys.path`. |
| Multi-PC tiers (`P0D-022`, `P0D-027`, `P0D-031`), live macOS host runs, Phase 12 signing & external sign-off | **DEFER** | Documented transparently as external hardware or Phase 12 release dependencies. |

---

## 2. Measured Desktop Performance Comparison (Before vs After Phase 11)

Measured on Windows 11 (`win32`), **Intel Core Ultra 7 155U** (`12` cores / `14` logical processors), **Intel Graphics** (driver `32.0.101.6790`), **16,636,305,408 bytes** (~15.5 GiB) physical RAM, running Release `AerodynamicsLab.exe` (`-O3 -DNDEBUG`) over `180` benchmark frames (`90` warmup frames) with visible OpenGL 3.3 Core + Dear ImGui + DwmFlush compositor pacing and 6 part-selection switches inside the loop:

| Metric | Benchmark200 Before | Benchmark200 After | Benchmark2000 Before | Benchmark2000 After |
|---|---:|---:|---:|---:|
| **Logical Assembly Parts** | `200` | `200` | `2,000` | `2,000` |
| **Unique Non-Instanced Triangles** | `9,776` | `9,776` | `2,160` | `2,160` |
| **GPU-Instanced Fasteners (`proto=32 tris`)** | `0` | `0` | `1,820` (`omitted in JSON`) | `1,820` (`58,240` tris) |
| **Total Rendered Triangles Reported** | `9,776` | `9,776` | `2,160` *(defective)* | **`60,400`** *(accurate)* |
| **Edge Segments** | `4,060` | `4,060` | `4,320` | `4,320` |
| **Paced Mean FPS (`180` frames)** | `59.9899` | `60.0175` | `60.0145` | `60.0062` |
| **Paced Frame Time (`p50` / `p95` ms)** | `16.6303` / `17.4316` | `16.6548` / `17.6925` | `16.6702` / `17.3544` | `16.6454` / `17.9961` |
| **CPU Render Time Before Pacing (`mean` / `p95` ms)** | *(not instrumented)* | **`1.1777` / `1.6668`** | *(not instrumented)* | **`1.3015` / `1.9376`** |
| **Full CAD Rebuilds During Loop (`6` selections)** | `6` *(inferred from old code)* | **`0`** | `6` *(inferred from old code)* | **`0`** |
| **Selection Updates / GPU Uploads in Loop** | *(untracked)* | **`6` / `0`** | *(untracked)* | **`6` / `0`** |
| **Selection Update Cost vs Full Rebuild (ms)** | *(rebuild `~2.5 ms`)* | **`0.0006 ms`** vs `2.4869 ms` | *(rebuild `~4.3 ms`)* | **`0.0006 ms`** vs `4.2331 ms` |
| **Private Commit Memory (bytes)** | `103,555,072` (~98.8 MiB) | `98,828,288` (~94.2 MiB) | `101,371,904` (~96.7 MiB) | `99,176,448` (~94.6 MiB) |

---

## 3. Standalone Installed-Distribution E2E Verification

1. Staged a standalone package via `python scripts/package_windows_app.py` into `%TEMP%\Aerolab Standalone Test 2` (outside the repository, directory name with spaces) and verified `531/531` staged file SHA-256 checksums with `verify_staged_package_integrity` (`integrity_ok=True`) using only `packages` on `sys.path`.
2. Marked every file in the staged installation directory **read-only**, set `LOCALAPPDATA` to an isolated Unicode+spaces path (`Aerolab UserState αβ`), scrubbed `PATH` to Windows system directories only (`System32`, `Windows`, `System32\Wbem` — removing MinGW, `uv`, and `.local/cad-venv`), and launched `AerodynamicsLab.exe` from working directory `C:\Windows\System32`.
3. Verified all runs exited `0` (`--viscous-cfd` smoke, `--nonlinear-fea` smoke, `--benchmark-200 --frames 60` installed benchmark writing JSON to the Unicode `--output` path at `60.0051 FPS` / `cpu_render_mean_ms = 1.02113 ms`), confirmed **zero** `.local/` directory created inside the read-only install tree (`INSTALL_DOT_LOCAL=False`), and confirmed `aerolab.log` was created inside `%LOCALAPPDATA%\AerodynamicsLab\logs\`.

---

## 4. Verified Phase 11 Check Results (After Final Code Edits)

- **AerodynamicsLab CLI Smoke (`AerodynamicsLab.exe --smoke-test --no-python`):** `4/4` exited `0` (`--viscous-cfd`, `--nonlinear-fea`, `--freeform-demo`, `--library-demo`).
- **Governance `--check` Scripts:** `5/5` exited `0` (`export_contracts.py`, `reconcile_registry.py`, `check_master_plan.py`, `build_scientific_dossier.py`, `generate_capability_matrix.py`).
- **Engineering-Core CTest (`packages/engineering-core/build`, Release):** **`16/16 passed (652.78s)`**.
- **Native Desktop CTest (`apps/native/build`, MinGW Release + MSVC `cl.exe` check):** **`17/17 passed (424.57s)`**, including Section `25` (`native_cad_tests` covering installed read-only manifest paths, spaces+Unicode project roundtrips, concurrent session isolation, zero/empty admission refusals, worker timeout + Win32 Job Object termination, active user cancellation, project-switch result superseding, missing Python failure propagation, and presentation-only graphics/selection independence in `93.07s`; MSVC local `native_cad_tests.exe` exited `0`).
- **CAD & Worker Lifecycle (`.local/cad-venv`):** CAD + project-assets **`55 passed (106.13s)`**; worker lifecycle **`33 passed (63.18s)`**.
- **Full Host `pytest` (`python -m pytest -v --tb=short`):** **`1556 passed, 27 skipped (0 failures, 1326.51s)`**, including `5/5` tests in [`tests/unit/test_phase11_desktop_product.py`](../../tests/unit/test_phase11_desktop_product.py).
