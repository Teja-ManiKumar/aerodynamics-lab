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


---

## 5. Final Phase 12 Release Closeout Addendum (`9379c1a4` -> `ceec0e34` -> HEAD)

Separate machine-readable closeout evidence: [`vv_phase12_final_closeout.json`](vv_phase12_final_closeout.json) (all prior `vv_*.json` artifacts preserved untouched).

### 5.1 Closeout Defects Corrected
1. **Removed Project-Controlled Numerical Qualification (`packages/physics/scenarios/desktop_runner.py`):**
   - Removed the `params.get("whole_trajectory_temporal_verified", False)` bypass that allowed user parameters to mark a run temporally verified. Passing `whole_trajectory_temporal_verified=True` in project parameters without refinement leaves `discretization_verified=False`, `whole_trajectory_temporal_verified=False`, `numerical_status="temporal_qualification_incomplete"`, and `promoted_to_validated=False`.
2. **Reclassified Endpoint Temporal Refinement (`packages/physics/scenarios/desktop_runner.py`):**
   - `verify_temporal_refinement=True` now reports `temporal_verification_basis="endpoint_position_and_quantity_refinement_diagnostic"` without promoting endpoint agreement alone to `discretization_verified=True` or `whole_trajectory_temporal_verified=True`. Separately scaled diagnostics (`endpoint_position_diff_m`, `endpoint_position_richardson_est_m`, `endpoint_velocity_diff_m_s`, `endpoint_orientation_geodesic_rad`, `endpoint_angular_velocity_diff_rad_s`, `max_altitude_diff_m`, `final_bus_voltage_diff_v`, `abort_event_agreement`, `effective_dt_ratio`, `promotes_complete_trajectory_qualification=False`) are preserved under `multi_axis_evidence["refinement_diagnostics"]`.
3. **Full Filesystem-Manifest Correspondence & Symlink/Format Guards (`packages/desktop_worker/windows_packaging.py`):**
   - `verify_staged_package_integrity()` defines explicit excluded outer metadata (`OUTER_METADATA_FILES = {"SHA256SUMS.txt", "package_manifest.json"}`), enumerates actual disk files via `os.walk(..., followlinks=False)`, rejects any unexpected unlisted disk file (`unexpected_unlisted_payload_file`), normalized/case-folded duplicates, non-root escapes via filesystem-aware `Path.is_relative_to()`, symlinks/Windows reparse points (`_is_unsafe_link`), and platform-binary format mismatches (`PE`/`ELF`/`Mach-O`). Reports structural verification separately (`structural_integrity_ok`, `executable_launch_verified=False`).
4. **Honest Runtime Capability Manifest Stages (`packages/desktop_worker/windows_packaging.py`, `scripts/package_windows_app.py`):**
   - Separates `runtime_files_present`, `interpreter_available`, `dependencies_available`, `capability_probe_successful`, and `production_workflow_demonstrated`. Directory presence alone sets `runtime_capability_status="staged_unverified_files_only"` and `supported_bundled_python_capabilities=[]`; `supported_bundled_python_capabilities` is populated only when the runtime probe (`python_runtime\python.exe -s` + `build-custom-part` STEP artifact) succeeds before sealing `SHA256SUMS.txt` and `package_manifest.json`.
5. **Restricted Safe Update Path (`packages/desktop_worker/windows_packaging.py`):**
   - Uses atomic `os.open(..., os.O_CREAT | os.O_EXCL | os.O_RDWR)` locking, enforces capability preservation (`rejected_capability_downgrade` if a source-only or unbundled stage attempts to replace a runnable or runtime-bundled installation), preserves backups until post-swap verification passes, marks `simulate_running_lock` as `synthetic_test_fixture_only`, and sets `production_in_place_updater_enabled=False` (`recommended_distribution_mechanism="manual_versioned_standalone_zip_extraction"`).

### 5.2 Final Source-to-Artifact Provenance & Extracted-ZIP Verification (`ceec0e34245b709c4cb5fd7d98413334630baf47`)
- **Final Local Windows RC ZIP:** `dist/AerodynamicsLab-RC-win64.zip`, **`1,214,678,076` bytes**, `12,790` ZIP entries (`12,788` staged payload files), `sha256: 1ab644016277feb99f2e0628095092a85a4f44ed0870b480c6d6d961d1ee4d46`, `sbom_sha256: 764fd6c3394e95c9fc10eda1be9de0fd009f1435d23ad668a4dabb2edc7342c4`, `source_commit: ceec0e34245b709c4cb5fd7d98413334630baf47`, `signature_status: unsigned`.
- **Extracted-ZIP Structural & Source Parity:** Extracted `dist/AerodynamicsLab-RC-win64.zip` into an external directory with spaces and Unicode characters (`Aerolab_ZIP_Ext_Ω_*` / `User State αβγ`): `verify_staged_package_integrity(..., strict_filesystem=True)` passed `12,788 / 12,788` (`mismatches=[]`), and **428 / 428** project-owned source/package/script/data/license blobs matched `git ls-tree -r ceec0e34245b709c4cb5fd7d98413334630baf47` with `0` mismatches.
- **Extracted-ZIP Functional Workflows (read-only `package_manifest.json` & `AerodynamicsLab.exe`, `PATH=%WINDIR%\System32;%WINDIR%`, `CWD=C:\Windows\System32`, isolated `LOCALAPPDATA`; no OS firewall/network isolation claimed):**
  - Native GUI/solver modes: `--viscous-cfd` (exit `0`, `9,044,733` B PNG), `--nonlinear-fea --library-demo` (exit `0`, `9,044,733` B PNG), `--benchmark-200 --frames 90` (exit `0`, `mean_fps = 60.0107`), and native+bundled-Python **`--freeform-demo`** without `--no-python` (exit `0`, `9,044,733` B PNG, exported `.step` under isolated `LOCALAPPDATA`).
  - Direct bundled `python_runtime\python.exe -s scripts\lab_project.py`: `build-custom-part` (`cadquery_occt`, `20,272` B STEP), `import-legacy -> validate-v2 -> save-version-v2 -> validate-v2 -> simulate` all exited `0` (`sim_status="completed"`, `sim_numerical_status="temporal_qualification_incomplete"`, `sim_promoted=False`), with zero `.local/` created in the read-only extracted directory.

### 5.3 Remote Release Workflow (`49336816950`) & Ordinary CI (`49336814216`) on `ceec0e34`
- **Release Desktop Build ([49336816950](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/49336816950)):**
  - `build-windows-app`: **success** — verified `12,799 / 12,799` files (`WIN_INTEGRITY_OK`), `runtime_capability_status="capability_verified"`, `step_probe_bytes=20342`, `AerodynamicsLab-Windows-x64.zip` (`1,208,128,925` B, `sha256: 423840203d83ecd23566debc62db001e3669fbd5d70af92d3729b14489af3baa`, `sbom_sha256: fafc89f2da716799e09289615aed289bee4bb65b9a1c0b8e73bf3984fd1c33f0`), artifact `AerodynamicsLab-Windows-Standalone` (`id=16784791437`, `374,056,001` B, `sha256:fc5235b74ecebad74586743bdd0ff23ce0fa4c761ca594199f1a6fa75b05269f`).
  - `build-linux-app`: **success** — ELF native binary bundled, CTest + `xvfb-run` smoke PNG passed, `platform_runtime_qualification="STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN"`, `AerodynamicsLab-Linux-x64.tar.gz` (`5,378,609` B, `sha256: ce48355f73e473fcba94f61c149cf29c0347ff40010de2e097de149a1e4b41b4`), artifact `AerodynamicsLab-Linux-Standalone` (`id=16782438999`, `9,107,518` B, `sha256:ca4b401c1ca72ab0ef1178f3f256d0cfa528158d6c720981ac92e1366efab1af`).
  - `build-macos-app`: **cancelled** (GitHub `macos-latest` runner queue 15-min timeout before runner assignment; Linux & macOS remain `STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN`).
- **Ordinary CI on `ceec0e34` ([49336814216](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/49336814216)):** `desktop-foundation`, `python-tests`, `web-build`, `windows-worker`, `packaged-app` passed (`5/6`); `macos-native` was cancelled by the same GitHub `macos-latest` queue timeout on both attempts (preceding code commit `9379c1a4` passed `6/6` including `macos-native` in run `49314565578`).

### 5.4 Closeout Sequential Final Regressions (Post-Fix `ceec0e34`)
- Targeted closeout suite (`verify_release_ci`, `p0a_036`, `plm_release`, `full_software_e2e`, `phase10`, `phase11`, `phase12`): **`29/29` passed** (`544.86 s`).
- `packages/engineering-core/build` CTest: **`16/16` passed** (`633.45 s`).
- `apps/native/build` CTest: **`17/17` passed** (`542.04 s`; `native_cad_tests` `152.64 s`).
- `AerodynamicsLab.exe --smoke-test --no-python` (`4` modes): **`4/4` exit `0`** (`9,044,733` B PNG each).
- `.local/cad-venv` CAD & assets: **`55/55` passed** (`188.65 s`); Windows worker lifecycle: **`33/33` passed** (`98.01 s`, post-cancel `100.0%` owned-RAM reclaimed; two earlier runs on host pressure/transient scratch hit `insufficient_memory_headroom` / `WinError 3`).
- Full host `python -m pytest -v --tb=short`: **`1562 passed, 27 skipped`** (`0 failures`, `1669.19 s`; `27` skipped in unbundled host Python for optional raw research packs `test_p0a_005/007/008/009/010/011/013` and host `cadquery` CAD tests covered in `.local/cad-venv`).
- Governance checks (`export_contracts`, `reconcile_registry`, `check_master_plan`, `build_scientific_dossier`, `generate_capability_matrix`): **`5/5` exit `0`**.

### 5.5 Owner Interactive Acceptance Checklist (Not Yet Executed by Owner)
1. **Extract & Launch:** Unzip `AerodynamicsLab-RC-win64.zip` to a non-repo user folder with spaces and double-click `AerodynamicsLab.exe`; confirm OpenGL 3.3 Core UI opens cleanly with zero repo or external Python dependencies.
2. **Create Project:** Use File menu / UI project creation to create a new V2 engineering project (`document_version="2.0"`).
3. **Create Geometry:** Select a vehicle/part preset and generate 3D parametric geometry in the CAD viewport.
4. **Modify Dimensions:** Adjust wingspan/chord/part dimensions and verify live 3D mesh and mass/geometry update.
5. **Create or Edit Assembly:** Inspect or insert standard catalog components/rotors/mates into the assembly scene and check positions/BOM.
6. **Inspect Exact CAD (`python_runtime` + OCCT):** Trigger freeform OCCT build / STEP export in the UI (without `--no-python`) and confirm a valid STEP AP214 file exports to your user exports folder (`%LOCALAPPDATA%\AerodynamicsLab`).
7. **Assign Material Properties:** Select or assign a supported material (e.g., `alu_6061_t6` / `cfrp_quasi_iso`) and verify `UNVERIFIED_ESTIMATE` / provenance indicators display honestly.
8. **Run Supported CFD Experiment:** Trigger a native CFD run (`Viscous 3D CFD`) and inspect progress/convergence behavior.
9. **Inspect Calculated Results:** Review $C_L$, $C_D$, conservation diagnostics, and surface $C_p$ rendering; confirm open drag/moment limitations are displayed.
10. **Run Supported Structural Experiment:** Run `Nonlinear / Conformal FEA` (`NL FEA & Plies`) and inspect displacement, Von Mises stress, and safety factor / failure status.
11. **Execute Flight or Environmental Experiment:** Run 6-DoF RK4 / coupled adverse-weather experiment and confirm telemetry plots and operating-limit verdicts update.
12. **Inspect Scientific Limitations:** Verify multi-axis evidence displays `UNVALIDATED_CUSTOM` / `DEVELOPMENT` / `temporal_qualification_incomplete` (never promoted to validated flight authority).
13. **Save Project:** Save the project to a user folder (including Unicode characters if desired) cleanly.
14. **Close & Reopen Project:** Exit `AerodynamicsLab.exe` completely, relaunch, and reopen the saved V2 file.
15. **Compare Engineering Identity & Results:** Confirm matching component parameters, `project_sha256` / revision metadata, and reproducible outputs.
16. **Change Graphics Quality Without Changing Inputs:** Switch shading modes / viewport layout (`Wireframe`, `Ortho4View`) and confirm mass, $C_L$, FoS, and `document_revision` remain identical.
17. **Request Cancellation:** Start a heavy CFD/FEA or Python worker operation, click Cancel, and confirm prompt cancellation without orphaned background python processes.
18. **Verify Clean Shutdown:** Close the window normally; verify clean exit (`%LOCALAPPDATA%\AerodynamicsLab` holds user state and the extracted install folder contains no `.local/` directory).
