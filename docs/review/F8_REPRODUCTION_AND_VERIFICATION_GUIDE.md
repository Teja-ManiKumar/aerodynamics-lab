# Phase F8 — Clean-Environment Reproduction and Verification Guide

**Baseline commit:** `ff09785281a42a6ff1bbea2ab15c61cdc152f9a0`  
**Previous CI run:** `49792366181`  
**Validation policy:** `PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW`  

---

## 1. Prerequisites & Locked Environments

- Windows 10/11 (x86_64) or Ubuntu 22.04+ (x86_64)
- CMake + Ninja + C++20 compiler (`MSVC` / `MinGW` / `GCC` / `Clang`) with OpenGL 3.3 Core development headers
- Locked Python virtual environment with OCCT / CadQuery (`cadquery-ocp`), `numpy`, `scipy`, `ezdxf`, `pytest`:
  - Windows: `.\.local\cad-venv\Scripts\python.exe` (staged via `scripts/bootstrap_dev_env.py` or CI workflows)

---

## 2. Authoritative Software Build & C++ Verification

### 2.1 Engineering-Core Library & V&V Suite (`16/16`)

```powershell
cmake --build packages/engineering-core/build --parallel
ctest --test-dir packages/engineering-core/build --output-on-failure
```

Fast targeted F8 & Structural Phase 6A verification checks:

```powershell
.\packages\engineering-core\build\ctest_mms_vv.exe --f8-fast
.\packages\engineering-core\build\ctest_mms_vv.exe --structural-fast
.\packages\engineering-core\build\ctest_mms_vv.exe --f7-fast
```

### 2.2 Native Workbench & CAD/Lifecycle Tests (`17/17`)

```powershell
cmake --build apps/native/build --parallel
ctest --test-dir apps/native/build --output-on-failure
```

---

## 3. Locked Python Regression Suite

Full suite (using locked OCCT virtual environment):

```powershell
.\.local\cad-venv\Scripts\python.exe -m pytest -q
```

Targeted Phase F8 acceptance, credibility, and packaging integrity tests:

```powershell
.\.local\cad-venv\Scripts\python.exe -m pytest `
  tests/acceptance/test_f8_industrial_maturity.py `
  tests/acceptance/test_f7_scientific_credibility_uncertainty.py `
  tests/unit/test_phase11_desktop_product.py `
  tests/unit/test_phase12_release_qualification.py -q
```

---

## 4. Governance & Ledger Integrity Checks (`5/5`)

All five governance checks must pass without modifying `docs/planning/tasks.json` (`81/150` done), `data/registry.json` (`0/20` physically accepted), or frozen historical evidence files:

```powershell
.\.local\cad-venv\Scripts\python.exe scripts/check_master_plan.py --check
.\.local\cad-venv\Scripts\python.exe scripts/reconcile_registry.py --check
.\.local\cad-venv\Scripts\python.exe scripts/export_contracts.py --check
.\.local\cad-venv\Scripts\python.exe scripts/build_scientific_dossier.py --check
.\.local\cad-venv\Scripts\python.exe scripts/generate_capability_matrix.py --check
```

---

## 5. Native Rendering Benchmarks & Lifecycle Screening

Visible OpenGL 3.3 Core + Dear ImGui frame-paced profiling:

```powershell
.\apps\native\build\AerodynamicsLab.exe --allow-multi-instance --benchmark-200 --benchmark-out .local/scratch/f8_repro/b200.json
.\apps\native\build\AerodynamicsLab.exe --allow-multi-instance --benchmark-2000 --benchmark-out .local/scratch/f8_repro/b2000.json
```

Primary-host lifecycle screening (`30` sequential start/stop cycles, `20` single-instance guard exits, `20` `--allow-multi-instance` launches):

```powershell
.\.local\cad-venv\Scripts\python.exe .local/scratch/f8_repro/wp_d_screen.py
```

---

## 6. Standalone Windows RC Packaging & Clean-PATH Tamper Checks

Stage the unsigned standalone Windows release candidate + CycloneDX SBOM + SHA-256 archive:

```powershell
.\.local\cad-venv\Scripts\python.exe scripts/package_windows_app.py `
  --out-dir dist/AerodynamicsLab-F8-RC `
  --zip-out dist/AerodynamicsLab-F8-RC-win64.zip `
  --force-stage-runtime --run-smoke-check --verify-strict
```

Verify extracted deployment under stripped `PATH` (`%WINDIR%\System32;%WINDIR%`, without `USERPROFILE`/`HOME`), spaces+Unicode destination path, bundled OCCT `RoundedPlate` STEP probe, read-only permissions, and 4/4 negative tamper controls (`tampered_exe_rejected`, `unlisted_file_rejected`, `tampered_manifest_rejected`, `missing_notice_rejected`):

```powershell
.\.local\cad-venv\Scripts\python.exe .local/scratch/f8_repro/wp_e_verify.py
```

---

## 7. Remaining Open External & Hardware Gates

The commands above verify **software correctness, numerical verification, package integrity, and primary 16 GB Windows 11 host behavior**. They do **not** satisfy:

- Multi-PC `8 GB` low-memory / discrete GPU qualification (`P0D-027`, `P0D-031`)
- Windows Authenticode / Apple notarization certificates
- Interactive physical Linux/macOS GPU desktop sign-off
- Independent physical wind-tunnel / bench / flight validation (`0/20` accepted; `P0A-027`..`P0A-033`, `P0A-040`)
