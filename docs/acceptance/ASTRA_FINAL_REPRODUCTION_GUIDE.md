# Astra F8 reproduction guide

## RC58

Use the [candidate report](ASTRA-F8-RC58.md) for both archive names, sizes, hashes and limitations. The original F8 package from `ceec0e3` has SHA-256 `1ab644016277feb99f2e0628095092a85a4f44ed0870b480c6d6d961d1ee4d46`. The frozen RC58 checkout is `c855327925b63971ea467ad426dea6736d8b0fe3`. Use a clean checkout of that revision, the compiler and locked Python environments in the [development guide](../dev_guide.md), and local native dependencies. Run one stage at a time.

```powershell
$evidence = ".local/results/astra-f8-remaining/rc58-current"
$backend = ".local/results/astra-f8/deps/backend/Scripts/python.exe"
$cad = (Resolve-Path ".local/cad-venv/Scripts/python.exe").Path
$deps = (Resolve-Path ".local/tools/native_deps").Path
$build = ".local/tmp/rc58-reproduction"
$env:OMP_NUM_THREADS = $env:OPENBLAS_NUM_THREADS = "1"
$env:LAB_PYTHON = $env:LAB_CAD_PYTHON = $cad
$env:AEROLAB_RESOURCES_DIR = (Get-Location).Path
cmake --fresh -G Ninja -S apps/native -B $build -DCMAKE_BUILD_TYPE=Release -DLAB_BUILD_GDEXTENSION=OFF -DFETCHCONTENT_FULLY_DISCONNECTED=ON "-DFETCHCONTENT_SOURCE_DIR_GLFW=$deps/glfw-3.4" "-DFETCHCONTENT_SOURCE_DIR_IMGUI=$deps/imgui-144727fad6ded3055d388dadc4072c9c25ee1891"
cmake --build $build --clean-first --parallel 1
ctest --test-dir $build --output-on-failure --parallel 1
$env:AEROFORGE_NATIVE_EXE = (Resolve-Path "$build/AerodynamicsLab.exe").Path
& $backend -B -m pytest -p no:cacheprovider
$env:LAB_TEST_CAD = "1"
& $cad -B -m pytest tests/cad tests/integration/test_project_assets.py -o "addopts=" -p no:cacheprovider -ra
& $cad -B -m pytest tests/cad/test_reusable_worker.py tests/cad/test_worker_resources.py tests/integration/test_worker_admission.py tests/integration/test_worker_record_locking.py tests/integration/test_worker_retirement.py -o "addopts=" -p no:cacheprovider -ra -s
Get-FileHash dist/*RC58* -Algorithm SHA256
& $backend -I -B scripts/validate_release_receipts.py $evidence --ledger "$evidence/ASTRA_WORK_LEDGER.json" --require-offline
```

The receipt check needs the local evidence directory. It validates the records only. To repeat the actual package exercises, use the archived `build-and-verify-package-windows.ps1`, `verify-installed.py`, `build-and-test-linux.sh`, `build-linux-package.py` and `verify-offline-linux.py` as the recorded procedures. Use a fresh staging directory and output location. Those procedures reference the local toolchain, previous runtime payloads and prior receipts. Keep the originals immutable. Windows used isolated installation and exact plate import. The Ubuntu WSL replay used an isolated network namespace. Inspect `linux/offline-namespace.json` for interfaces and routes.

For a foreground replay, extract the verified Windows archive under a new writable scratch directory, isolate user state and launch its root executable. Use a synthetic quad. Check the Twin refusal before flight, run a mission, reopen Twin and select altitude. On the trainer run explicit impact at 61 m/s, edit 0.75 kg to 1.20 kg, undo and redo. Verify that obsolete fields disappear and the mass warning stays visible on a new solve. Compare `supplemental-ui.json`, its screenshots and revision hashes. See `ASTRA_HANDOFF.md` for three outstanding gestures. Remove only the disposable state after closing the test instance. The package is unsigned and A130 is open. Use trusted fixtures only.

## Historical RC57 procedure

The paired RC57 packages bind to `12ae2844cfb0687d11e6574c6db4f90f8010b2ac`. The Windows ZIP is `dist/AerodynamicsLab-F8-Astra-RC57-12ae2844-win64.zip` with SHA-256 `cb1544d5bed9e489d73d2f3d026d9d7561d089e65699622219c37551eb06dfda`. The Linux AppDir archive is `dist/AerodynamicsLab-F8-Astra-RC57-12ae2844-linux-x64.tar.gz` with SHA-256 `004188c4abd7926a6f2bfda0a75dc73d89da50fae89774c277debb49b0eb04e7`. The later A165 source fix has separate focused evidence. [Windows RC57 package](ASTRA-F8-RC57-WINDOWS-RECHECK.md) · [Ubuntu and paired replay](ASTRA-F8-RC57-CROSS-PLATFORM.md) · [Current acceptance status](ASTRA_FINAL_PRODUCT_ACCEPTANCE_REPORT.md)

In a clean checkout of the candidate, use the locked Python backend and native Release configuration below. Run the focused atmosphere checks from the source root. For a fresh Windows build, point `$build` to the absolute CMake output directory and `$backend` to the locked Python executable.

```powershell
$env:OMP_NUM_THREADS = $env:OPENBLAS_NUM_THREADS = '1'
& "$build/engineering_core_build/ctest_mms_vv.exe" --phase8-fast
& $backend -B -m pytest -o "addopts=" -p no:cacheprovider -q `
  tests/unit/test_phase8_multiphysics_env.py `
  tests/acceptance/test_f3_fluid_aerodynamics_environment.py `
  tests/acceptance/test_p0d_005.py tests/acceptance/test_phase0_production_engines.py `
  -k "isa_1976 or p0d_005_spatial"
```

The archived `ASTRA_EVIDENCE_2cdbdc58_ATMOSPHERE_REPLAY.zip` in `.local/results/astra-f8-remaining/` contains the independent Python verifier, linked C++ replay source, output CSVs, native phase 8 receipt and content hashes. Verify the archive SHA-256 `7aaf0446cc66c8a707807cd14158fb48e6310f8ce1a4a9d5875ccc14bc105696`. Keep the extracted replay files together. To compare the retained native results to the independent numerical reference, run the locked Python interpreter with `-I -B` and the extracted `verify-atmosphere.py` while the exact current source checkout is the working directory. [Atmospheric assumptions and results](ASTRA-F8-ATMOSPHERE-REPLAY.md)

The current candidate scripts under `.local/results/astra-f8-remaining/rc57-current/` preserve Windows and Ubuntu build and package commands, the offline package endpoint check and the comparison of packaged results. The Windows rebuild checks the isolated RC56 state and cleans the compiled outputs before rebuilding. To replay the CFD geometry predicates, run `ctest_mms_vv.exe --f8-fast`. For the original quad surface, use `replay-n04.py` from the evidence directory with the locked backend interpreter and the repository root as the working directory. [Original quad input and refusal checks](ASTRA-F8-N04-ARCHIVED-CFD-DOMAIN.md)

Use the same interpreter and working directory for `replay-n08.py`. It opens the original archived quad project, checks refusal of its saved composite law, and compares the workbench's frame mass to independent triangle integration at three grid resolutions. `collect-final-verification.py` assembles the current machine-readable checkpoint with receipt hashes and names any evidence still pending. [Frame mass and gravity replay](ASTRA-F8-N08-ARCHIVED-QUAD-MASS.md)

## Historical baseline and RC45 checkpoint

The preserved F8 baseline is tied to repository commit `3cd987b6ce36a4e5071d58aff0aede76d293aeee`. Its historical `dist/AerodynamicsLab-F8-RC-win64.zip` receipt records SHA-256 `26cbf7e4e2992d12861449c6e0779d9a49e46b304e871beb51ac517f5b3ef424`. The ZIP was unavailable for this recheck. The extracted binary and historical receipt remain available. The [original reproduction guide](../review/astra-f8-rc20/ASTRA_FINAL_REPRODUCTION_GUIDE.md) gives the baseline procedures and source-stamp discrepancy.

The clean RC45 source is `95d07f10b335911448d3099165e23aeb1ae3553e`. The verified Windows package is `dist/AerodynamicsLab-F8-Astra-RC45-95d07f10-win64.zip`, SHA-256 `dee6723fb579089fe7021afa2a25cea814e0e8700fe63529caa9516c443bd3ad`. Its executable SHA-256 is `eb9fa22edda61f84ce962913d429d355e74824f1f604412385311dc4effed207`. The [Windows verification receipt](ASTRA-F8-RC45-WINDOWS-RECHECK.md) records the other file identities and measured results. Record fresh hashes for independent rebuilds.

The unsigned Linux archive is `dist/AerodynamicsLab-F8-Astra-RC45-95d07f10-linux-x64.tar.gz`, SHA-256 `e6e5b1db366a426182d60d8504adb69d1a0561598a39b392443264e720f9dd6c`. Extract it to a new workspace directory with original permissions, run `AerodynamicsLab.AppDir/AppRun` there and use its bundled Python for the plate replay. The extracted AppDir and the native Release build have separate receipts. [Linux verification receipt](ASTRA-F8-RC45-LINUX-RECHECK.md)

RC46 expands the extracted desktop CAD replay. Launch the archived app with `--preset part` and a fresh state directory, increase Part Length to 245 mm and choose **File → Build Exact Part STEP/STL/DXF (OCCT Worker)**. Retain the worker request, result and output files before closing the isolated app. Record both status states and reopen the STEP and DXF independently to check the analytic volume, bore and mass. Use the separate mesh checks for the tessellated STL and display exports. The source and file identities for both platforms are in the recheck. [CAD and mass-property replay](ASTRA-F8-CAD-AND-MASS-REPLAY.md)

The CAD input and inertia changes at `1c421c1` also have a direct regression path through `tests/cad/test_part_designer.py` and `tests/physics/test_mass_properties.py` with the locked project environment. The paired recipe, assembly and analytic drivers are under `rc46-current/` in the local evidence workspace. Their receipts preserve the malformed requests, prior outcomes, repair outcomes and expected physical units. The four valid recipe results and two valid assembly results match the historical fixtures.

For the Windows ZIP installer use the separately scoped installer regression. It runs both generated entry points in an isolated profile and checks the installed hashes, collision refusal and cleanup after a damaged payload. [Windows ZIP installation and recovery](ASTRA-F8-WINDOWS-INSTALLER-RECOVERY.md)

## Build and regression

Use a clean checkout of the candidate and a new output folder. The tested Windows build used Release with Ninja and the pinned GLFW and ImGui sources. The locked Python backend and CAD environments follow the installation commands in [CI](../../.github/workflows/ci.yml). Use the Windows development host or a machine with the corresponding compiler and graphics stack. The Linux native checks used Ubuntu under WSL with WSLg and GNU 15.2. Compiler receipts are under `rc45-current/analytical-reference/` in the evidence workspace.

```powershell
$out = Join-Path (Get-Location).Path ".local/results/rc45-reproduction-$([guid]::NewGuid())"
New-Item -ItemType Directory -Path "$out/tmp", "$out/state" -Force | Out-Null
$env:TMP = $env:TEMP = "$out/tmp"
$env:AEROFORGE_STATE_DIR = "$out/state"
$env:PYTHONNOUSERSITE = $env:PYTHONDONTWRITEBYTECODE = '1'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '2'
$cad = (Resolve-Path '.local/cad-venv/Scripts/python.exe').Path
$backend = (Resolve-Path '.local/results/astra-f8/deps/backend/Scripts/python.exe').Path
$deps = (Resolve-Path '.local/tools/native_deps').Path
$env:LAB_PYTHON = $env:LAB_CAD_PYTHON = $cad
$env:LAB_TEST_CAD = '1'
cmake -S apps/native -B "$out/native" -G Ninja -DCMAKE_BUILD_TYPE=Release -DLAB_BUILD_GDEXTENSION=OFF `
  "-DFETCHCONTENT_SOURCE_DIR_GLFW=$deps/glfw-3.4" `
  "-DFETCHCONTENT_SOURCE_DIR_IMGUI=$deps/imgui-144727fad6ded3055d388dadc4072c9c25ee1891"
cmake --build "$out/native" --parallel 2
ctest --test-dir "$out/native" -C Release --output-on-failure --output-junit "$out/native.xml"
$env:AEROFORGE_NATIVE_EXE = "$out/native/AerodynamicsLab.exe"
uv pip check --python $cad
& $cad -B -m pytest tests/cad tests/integration/test_project_assets.py -o addopts='' -ra "--junitxml=$out/cad.xml"
& $cad -B -m pytest tests/cad/test_reusable_worker.py tests/cad/test_worker_resources.py tests/integration/test_worker_admission.py tests/integration/test_worker_record_locking.py tests/integration/test_worker_retirement.py -o addopts='' -ra -s "--junitxml=$out/workers.xml"
Remove-Item Env:LAB_TEST_CAD
& $backend -B -m pip check
& $backend -B -m pytest -o addopts='' -ra "--junitxml=$out/backend.xml"
```

Check each exit code and retain the XML and original logs. Run the CAD and worker tests with sufficient available memory for the ordinary worker admission policy. Keep each attempted result, including refusals. The native CTest invocation compiles and exercises the linked engineering core. A separate standalone engineering-core build uses `cmake -S packages/engineering-core` with its own build directory.

For a build directory outside the checkout, set `AEROLAB_RESOURCES_DIR` to the absolute path of the exact source checkout before launching CTest or a development executable. The packaged AppDir resolves its own resource directory. `verify-linux-native-final.sh` records the corrected test invocation. A paired probe preserves the failed attempt and the successful replay with the explicit resource root.

`rc45-current/run-windows-release.ps1` and `rc45-current/run-backend.ps1` in the evidence bundle record the exact Windows invocations. `run-linux.sh` and `verify-linux-native.sh` record the Linux configure, native build, focused and complete CTest, staging, extraction and runtime procedures. `release.ps1` records the `scripts/package_windows_app.py` invocation and the verified bundled-runtime input. Run packaged verification on fresh extractions with local app state and the interpreter delivered inside each archive. See `verify-zip.py`, `replay.ps1` and `verify-isolated-package.ps1`. Keep the existing release archives intact when rebuilding.

For the seven opt-in Development replays, use `verify-development-replays.ps1 -WorkbookReader` with the existing source files under `data/local/source-physical/` and the isolated optional reader. The scripts and XML retain the input hashes and outcomes. Use `verify-detector-reference.sh windows-checkout` from WSL for the one historical bitwise detector comparison that depends on the emulator. The checkout must carry the preserved byte representation of the frozen JSON. See the [historical replay report](ASTRA-F8-RC21-REPLAY.md) for the runtime and emulator versions.

## Foreground and scientific replay

1. Verify the archive and launch its extracted `AerodynamicsLab.exe`. In File, choose **New Project (Templates)...**, then create a **Fixed-Wing Trainer**. Save a disposable project with a Unicode filename using **Save Project**.
2. Save a **Version Snapshot** while the span is 1.65 m. Increase the displayed wingspan to 1.70 m. Restore the saved snapshot and confirm that the span is 1.65 m and revision 1 again.
3. Create a new blank Part Designer project, open the saved trainer via **Open Project (.json)...**, and check its identity and span. Open **About Aerodynamics Lab**, dismiss it, and close via **File → Exit**. Compare `interactive-qualification/receipt.json` and its workbench captures.
4. For the offline worker replay, use `extracted-replay/plate.json` with a writable export directory. The rounded plate has an analytically computed mass of 1.1560278772782064 kg. Confirm that the bundled OCCT worker returns the exact solid and emits STEP and DXF. The extracted-workflow receipt records the study, version, report and software link-loss cases.
5. Replay `analytical-reference/reference.cpp` and `compare.py` against the linked Release library. Use `analytical-reference/protocol-original.json` for the fixed tolerances. Run the variance and endurance fixtures with `verify-isolated-package.ps1` against the extracted Windows package. See the [uncertainty report](ASTRA-F8-COVARIANCE-AND-RC41-ANALYTICAL-RECHECK.md), [endurance report](ASTRA-F8-ENDURANCE-OUTCOME-ADMISSION.md) and [unequal-grid report](ASTRA-F8-UNEQUAL-GRID-ORDER.md).

To repeat the lineage check, copy the preserved trainer into a disposable directory and open it through Ctrl+O. Use **File → Save Project Copy (Preserve ID)...** and **Fork As Independent Project (New ID)...** with three distinct filenames. Increment span from 1.65 m to 1.70 m. Undo and redo through the Edit menu and then through the left feature tree. Use Ctrl+O to trigger the unsaved guard. Cancel should preserve the draft. Reopen the fork using Discard Changes, then reopen the copy. Compare the untouched source file and reopened documents with `interactive-project-lineage/receipt.json`.

The local evidence workspace is `.local/results/astra-f8-remaining/`. The verified Windows checkpoint archive is `ASTRA_EVIDENCE_95d07f10_WINDOWS_PACKAGE_AND_WORKFLOW.zip`, SHA-256 `1d3bc40d536ea83101fa6ec34431732b62de0ebc5dc9b863984fcc1e52cbef4a`. It includes the Windows package and GUI receipts and the scripts present at sealing. Check `EVIDENCE_MANIFEST.json` and `SHA256SUMS.txt` inside it. The [assignment coverage report](ASTRA-F8-ASSIGNMENT-COVERAGE.md) records the open software checks and limitations. RC45 remains restricted to engineering evaluation. Independent physical acceptance, hardware-in-the-loop, additional platform and hardware checks, signing, notarization and exact-source remote CI require their own evidence.
