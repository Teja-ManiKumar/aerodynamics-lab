# Original Phase 12 — Release Qualification and Independent Review Report

**Baseline commit:** `562e666bc56665df5caf912feb170d115f863a40`  
**Previous green CI:** `https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/49285586850`  
**Scope:** Original Phase 12 only (final phase of the 12-phase review sequence). Preserves Phases 1–11 baselines, frozen historical `vv_*` JSONs, `data/registry.json` (`70` sources, `20` `DEVELOPMENT` campaigns, `0` physical acceptances), `docs/planning/tasks.json` (`150` total: `81` done, `69` pending), `PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW`, Elastic License 2.0 (`LICENSE` / `NOTICE`), and Electrophysics Lab isolation unchanged.

---

## 1. Five-Axis Release Qualification Classification

| Qualification Axis | Verdict | Honest Scope & Provenance |
|---|---|---|
| **1. Software Verification** | **PASSED** | `16/16` `engineering-core` CTest (`368.51s`), `17/17` `apps/native` CTest (`466.52s`), `4/4` native OpenGL/ImGui `--smoke-test` PNGs, `55/55` `.local/cad-venv` CAD tests, `33/33` Windows worker lifecycle tests (post-TOCTOU fix), `1562 passed, 27 skipped` host pytest (`1529.53s`), and `5/5` governance checks. |
| **2. Distribution Qualification** | **WINDOWS RC VERIFIED / UNIX STAGED / UNSIGNED** | Complete offline Windows x86_64 Release Candidate (`dist/AerodynamicsLab-RC` + `dist/AerodynamicsLab-RC-win64.zip`, `12,788` staged files, `1.21 GB`) verified end-to-end with bundled CPython `3.11.15` + OCCT/CadQuery (`capability_verified=true`, STEP AP214 probe `20,342` B) under scrubbed `PATH` and read-only install tree. Linux AppDir and macOS `.app` packagers emit honest `unsigned` labels and binary/arch checks; interactive/signed release installers await CI tag artifacts and signing certificates. |
| **3. Platform Qualification** | **PRIMARY WIN32 MEASURED / MULTI-TIER OPEN** | Measured on Windows `win32` (`Intel Core Ultra 7 155U`, `12` cores / `14` logical processors, `Intel Graphics 32.0.101.6790`, `16,636,305,408` B RAM); 200-part benchmark ran at `60.0231 FPS` (`cpu_render_mean_ms=1.36809 ms`). Lower-memory 8 GB PCs (`P0D-027/031`), discrete GPUs, macOS Metal interactive UI, and Linux GPU desktops remain open beyond headless CI. |
| **4. Scientific Qualification** | **`DEVELOPMENT` / `UNVALIDATED_CUSTOM` ONLY** | `0/20` physical acceptance campaigns; preloaded datasets remain `DEVELOPMENT`; user-created CAD/CFD/FEA/RK4 runs remain `UNVALIDATED_CUSTOM` / exploratory until physical tests and external reviews are supplied. |
| **5. Independent Acceptance** | **OPEN (EXTERNAL DEPENDENCIES)** | `P0A-027..033`, `P0A-040`, `P0B-022`, `P0C-024`, `P0D-018/022/027/028..032`, and external owner/qualified-reviewer approvals are not fabricated and remain open. |

---

## 2. Classification of Original Phase 12 Changes (RETAIN / EXTEND / REPAIR / ADD / DEFER)

### 2.1 RETAIN
- Native C++20/OpenGL 3.3 Core/Dear ImGui architecture (`apps/native/`), `lab_core`, Version 2.0 `EngineeringProject` schema & recovery (`project_workflow.py`), WP1–WP3 contracts, `data/registry.json`, Elastic License 2.0, and `--no-python` C++ fallback mode.

### 2.2 REPAIR
1. **Scientific Status & Non-Iterative RK4 Corrections (`packages/physics/validation/credibility.py`, `packages/physics/scenarios/desktop_runner.py`):**
   - Added distinct `cancelled`, `numerical_failure`, and `invalid_input` upstream propagation paths separate from `limit_exceeded` and `budget_exceeded`.
   - Marked explicit RK4 integration as non-iterative (`iterative_applicable=False`); default single-step Richardson comparison `e_fine ≈ ||s_half - s_full|| / 15` now reports `temporal_verification_basis="single_step_rk4_richardson_local_proxy"` and `NumericalStatus.TEMPORAL_INCOMPLETE` (`discretization_verified=False`), reserving `discretization_verified=True` (`ITERATIVE_NOT_APPLICABLE`, `temporal_verification_basis="whole_trajectory_rk4_dt_halving"`) for actual `verify_temporal_refinement=True` runs.
2. **Unicode Path Fix in Native PNG & SVG Exporters (`apps/native/src/cad_mesh_builder.cpp`):**
   - Replaced narrow `std::ofstream(path)` in `write_png_rgba()` and `export_vehicle_blueprint_svg()` with UTF-8 -> `lab::to_fs_path(...)` wide-path handling after external Unicode-folder RC testing caught screenshot failure under non-ASCII paths.
3. **Worker Runtime Fail-Closed Discovery, Win32 Job Object & POSIX Tree Containment (`apps/native/src/worker_ipc.hpp`, `apps/native/src/worker_ipc.cpp`, `apps/native/src/app_workbench.cpp`):**
   - Refuses silent fallback to unrelated system `PATH` Python interpreters whenever bundled `python_runtime/` is declared/present but broken or inside unbundled installed distributions without `LAB_PYTHON`. Launches bundled Python with `-s` and resolves Linux AppDir (`../share/aerodynamics-lab`) and macOS `.app` (`../Resources`) resource roots.
   - Enforces Win32 `CreateJobObjectW` + `SetInformationJobObject` + `AssignProcessToJobObject` fail-closed containment before resuming suspended workers; fixes POSIX `setpgid` + process-group `kill(-pid, 0)` probing/escalation so child subtrees cannot outlive a terminating leader; records `python_runtime_source` and `process_tree_contained` in `WorkerJobStatus`.
   - Adds `if (canceled)` / `if (cfd_cancel_flag.load())` early exit guards before conformal solid FEA generation and solve in `app_workbench.cpp`.
4. **Desktop Worker Supervisor TOCTOU Fix (`packages/desktop_worker/supervision.py`):**
   - Caught and fixed a genuine concurrent `FileNotFoundError` race where `supervision.py` called `read_record(session / "active.json")` right as `engine.py` unlinked `active.json` at job completion; corrupt/invalid `active.json` records still fail closed.
5. **Minimal Env `ezdxf` Guard in CLI (`scripts/lab_project.py`):**
   - Sets default `XDG_CONFIG_HOME` only when both `HOME` and `USERPROFILE` are absent so stripped environments do not crash at `ezdxf` import time.
6. **Installer & Unix Staging Honesty (`scripts/build_windows_installer.py`, `scripts/package_unix_app.py`):**
   - Synchronized `build_release_bundle()` `package_manifest.json` (`files`, `file_count`, `sbom_path`, `sbom_sha256`) with `SHA256SUMS.txt` and `SBOM_CycloneDX.json`.
   - Replaced placeholder Unix staging (`macos_universal`) with real binary header arch detection (`PE`/`ELF`/`Mach-O`), `0o755` permissions, resource/runtime bundling, and honest `"unsigned"` / `"not_notarized"` labels.

### 2.3 EXTEND & ADD
1. **Complete Standalone Python + OCCT Runtime Bundler & Capability Verifier (`packages/desktop_worker/windows_packaging.py`, `scripts/package_windows_app.py`):**
   - Added `stage_portable_python_runtime()` to stage relocatable CPython base files + site-packages (without `.pyc` / `pyvenv.cfg` venv shims) and `--bundle-cad-runtime` / `--verify-runtime`.
   - Added `verify_bundled_runtime_capabilities()` executing the isolated bundled interpreter (`-s`, cleaned env) through imports (`numpy`, `scipy`, `pydantic`, `yaml`, `ezdxf`, `OCP.BRepPrimAPI`, `cadquery`) AND an actual `scripts/lab_project.py build-custom-part` exact OCCT B-Rep + `ISO-10303-21` STEP export probe, distinguishing `runtime_absent`, `runtime_incompatible`, `dependency_unavailable`, and `capability_verified`.
2. **Strict Fail-Closed Integrity Checker & Safe Backup/Swap Rollback (`packages/desktop_worker/windows_packaging.py`):**
   - Hardened `verify_staged_package_integrity()` against all 14 negative/positive failure modes (missing exe/runtime, modified payload, malformed manifest, `file_count` mismatch, duplicate paths, `..`/absolute path traversal, symlinks, missing/extra/malformed `SHA256SUMS.txt` entries, manifest-checksum disagreement, invalid capability claims, arch mismatch, missing license/notice, failed runtime probe).
   - Upgraded `safe_stage_update_or_rollback()` with concurrent lockfile, running-app check, disk-space preflight, pre-swap staging integrity gate, backup creation, and verified rollback on swap failure (`"update_semantics": "staged_directory_swap_with_backup_rollback"`).
3. **SBOM Package Reconciliation & 6-Job CI Verifier (`scripts/export_sbom.py`, `scripts/verify_release_ci.py`, `.github/workflows/release-desktop.yml`, `README.md`, `docs/USER_MANUAL.md`):**
   - Reconciled `export_sbom.py` against actual staged `site-packages` metadata (`72` distributions) and compiled `.pyd`/`.dll` extensions while preserving `UNKNOWN` licenses when undeclared.
   - Updated `verify_release_ci.py` to enforce all 6 `ci.yml` jobs (including `macos-native`) plus optional `--release-workflow` verification against `.github/workflows/release-desktop.yml` (`build-windows-app`, `build-linux-app`, `build-macos-app`).

### 2.4 DEFER
- Authenticode / EV code signing (`scripts/sign_windows_release.ps1`), Apple Developer ID signing/notarization, Linux GPG `.deb`/AppImage signing, physical hardware campaigns (`P0A-027..033`), FC HIL hardware (`P0D-018`), and multi-tier hardware benchmarks (`P0D-022/027/031`) require external credentials, hardware, or human sign-off and remain honestly open.

---

## 3. Standalone Windows Release Candidate Verification (`dist/AerodynamicsLab-RC`)

- **Archive & SBOM:** `dist/AerodynamicsLab-RC-win64.zip` (`1,214,659,092` bytes, `12,790` entries, `sha256: 978fe74e4941d66453c686b0d4fa2397b6ec740f8cef5c6945794c93a046c876`), `12,788` staged files verified (`mismatches=[]`), `SBOM_CycloneDX.json` (`sbom_sha256: 764fd6c3394e95c9fc10eda1be9de0fd009f1435d23ad668a4dabb2edc7342c4`, `439` components, `72` bundled Python distributions reconciled against `requirements-cad.lock` with only POSIX-only `uvloop` absent).
- **External Clean-Environment Test:** Copied outside repository into `%TEMP%\Aerolab RC Install - alpha ...` with spaces, Unicode project folder `User Project Ω`, read-only `package_manifest.json` and `AerodynamicsLab.exe`, `PATH` scrubbed to `%WINDIR%\System32;%WINDIR%`, working directory `C:\Windows\System32`, isolated `LOCALAPPDATA`:
  - `AerodynamicsLab.exe --smoke-test --no-python --viscous-cfd`: exit `0`, PNG `9,044,733` B
  - `AerodynamicsLab.exe --smoke-test --no-python --nonlinear-fea --freeform-demo --library-demo`: exit `0`, PNG `9,044,733` B
  - `AerodynamicsLab.exe --benchmark-200 --frames 90`: exit `0`, `mean_fps = 60.0231`, `cpu_render_mean_ms = 1.36809 ms`, `peak_working_set_bytes = 278,339,584` B
  - Bundled `python_runtime\python.exe -s scripts\lab_project.py`: `build-custom-part` (`cadquery_occt`, `occt_exact_brep=true`, STEP/STL/DXF) exit `0`; `import-legacy` -> `validate-v2` -> `simulate` exit `0` (`result.status="completed"`, `physical_validation_status="unvalidated"`, `numerical_status="temporal_qualification_incomplete"`, `promoted_to_validated=false`).
  - Confirmed zero `.local/` created inside the read-only install directory and isolated state written under `LOCALAPPDATA\AerodynamicsLab`.

---

## 4. Sequential Final Verification Ledger

1. `cmake --build packages/engineering-core/build --config Release` + `ctest --test-dir packages/engineering-core/build --output-on-failure`: **`16/16` passed** (`368.51 s`).
2. `cmake --build apps/native/build --config Release` + `ctest --test-dir apps/native/build --output-on-failure`: **`17/17` passed** (`466.52 s`; includes `native_cad_tests` Sections 1–26 in `108.34 s`).
3. `AerodynamicsLab.exe --smoke-test --no-python` across `--4view`, `--viscous-cfd`, `--nonlinear-fea`, `--preset airliner --cp-view`: **`4/4` exit `0`** (`9,044,733` B PNG each).
4. `.local/cad-venv` pytest (`tests/cad`, `tests/integration/test_project_assets.py`): **`55/55` passed** (`111.69 s`).
5. `.local/cad-venv` Windows worker lifecycle (`test_reusable_worker.py`, `test_worker_resources.py`, `test_worker_admission.py`, `test_worker_record_locking.py`, `test_worker_retirement.py`): **`33/33` passed** (`62.37 s`).
6. Full host `python -m pytest -v --tb=short`: **`1562 passed, 27 skipped`** (`0 failures`, `1529.53 s`, including all 6 tests in `tests/unit/test_phase12_release_qualification.py`).
7. Governance scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **`5/5` exit `0`**.
