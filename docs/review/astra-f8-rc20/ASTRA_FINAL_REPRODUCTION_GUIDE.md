# Final RC20 scope

The verified RC20 distribution is `dist/AerodynamicsLab-F8-Astra-RC20-384b05a1-win64.zip`. Source `384b05a1778551fd11263c27c4d9d1fc42e143e5`. SHA-256 `27cc67bacea19ddd5095b3db686a24a01ce48694668e07880574bc5165f200bc`. Executable SHA-256 `90d1a9721bbb8bdba1b01cbf08039ae70efa303dc78a29c8de15cefea308990d`. All receipt paths below are relative to the evidence directory under the repository. Earlier RC18 procedures reproduce the observations attributed to that archive.

For final candidate reproduction, use the clean source, locked backend and CAD environments, and the commands in `rc20/core-configure.json`, `rc20/native-configure.json`, `rc20/core-build.json`, `rc20/native-build.json` and `rc20/stage.json`. Use separate output paths and an empty isolated state directory. Run backend, native CTest, CAD/project and workers from their recorded arguments. Run the three directory-scan regression cases and the direct reusable CAD worker checks.

`tools/packaged_worker20.py` takes the extracted installation root as its argument and writes evidence in its working directory. Execute it with the installation's Python runtime, an empty writable isolated working folder and local state environment as recorded in `tools/packaged20.py`. Its isolated fixture injects ENOENT after transient-directory enumeration. It checks absence and denied-child behavior, verifies the exact worker module path, executes the real supervisor and engine, compares frozen synthetic torque results, and requires recorded engine shutdown. The earlier actual filesystem rename fixture is preserved separately. The extracted application's startup and material/solver workflow are documented in `rc20/session/summary.json`. Refer to `rc18/session/summary.json` and `rc19/session/summary.json` for the earlier interface and activation tests.

### Reproduce the extracted Windows workflow

1. Verify the RC20 archive's SHA-256, extract it into a new directory and launch the bundled AerodynamicsLab.exe. Use a disposable project and a writable project directory outside the extracted installation.
2. Open Sketch and choose New Rounded Plate / Arm Sketch. Increase Part Length from 240 to 250 mm in two 5 mm increments. Leave the 48 mm width, 12 mm thickness and 8 mm bore radius in place. Use Build OCCT Solid and record the 7-face B-rep at the default CFRP catalog density of 1550 kg/m³.
3. Choose Alu 6061-T6 under Airframe Material and click Build OCCT B-Rep. Compare both exact volumes and uniform-density masses with `rc20/session/projects/cad-evidence/comparison.json`. Save the project.
4. Open Simulation. Run Native Nonlinear C3D8 FEA and Run Conformal 3D Coupled CFD + FEA. Open Results and record the structural convergence and coupled iteration limit separately. Press Ctrl+S, then Ctrl+O and reopen the saved project. Verify both study summaries and the Field Not Solved overlay. Close the window.

Run the numerical probes using the frozen publisher inputs and the per-command metadata in `rc20/campaigns.json` and `rc20/external-probes.json`. The strict fault detector result is expected to produce a nonzero replay receipt on the examined host. Keep the frozen reference and record that mismatch. The tolerance and acceptance governance remain the owner's responsibility.

## Historical reproduction procedures

# Aerodynamics Lab reproduction guide

Use a clean checkout and a separate, empty output directory for every replay. The original checkout was `C:\Users\Simulation apps\flights simulation`. All paths in the archive are relative to `.local/results/astra-f8` unless identified as tracked source or distribution files. The release archive stays separate from the evidence archive. Never overwrite a project to reproduce a failure. In particular, use only the disposable fixtures in the save-conflict test.

## Identify the input

The untouched Windows input is `dist/AerodynamicsLab-F8-RC-win64.zip`, SHA-256 `26cbf7e4e2992d12861449c6e0779d9a49e46b304e871beb51ac517f5b3ef424`. Its embedded source stamp and checked-out source disagree. Use `baseline/identity.json` and `baseline/source_reconciliation.json` to inspect that discrepancy. The before-software source is `3cd987b6ce36a4e5071d58aff0aede76d293aeee`. The proposed corrected commit is `2da345d309e9f0b2f3ebed866eaac847f5cd31ed` on `codex/astra-f8-qualification`. A local commit has no remote CI or publication guarantee.

The candidate archive is `dist/AerodynamicsLab-F8-Astra-RC18-2da345d3-win64.zip`. Its executable must have SHA-256 `62af1fec73302c42ce4f92238373bba87033ccc3a4b1a8ba3ffbef1dfc565f85` for these binary-specific conclusions. Check `rc18/archive-confirmed.json` and the local verification record for archive, manifest, checksum list, executable and SBOM digests. An independent rebuild can have different bytes. Record its own hashes.

## Rebuild and rerun

PowerShell commands below assume the checkout root, Python 3.11, Ninja, CMake, WinLibs GNU 16.2.0 and the same pinned GLFW and ImGui sources. See `rc18/native-configure.json` and `rc18/core-configure.json` for exact paths. The test machine ran Windows 11 on Intel Core Ultra 7 155U with integrated Intel Graphics driver 32.0.101.6790. The backend used the hashed API lock and the CAD interpreter used the CAD lock. The commands below reuse those environments. On another machine install them first with the project CI lock instructions, checking versions against `deps/*-versions.log`. The compiler, Python development environments and graphics driver are build/test prerequisites. The packaged desktop has its own runtime.

```powershell
$ErrorActionPreference = 'Stop'
$root = (Get-Location).Path
$head = git rev-parse HEAD
if ($head -ne '2da345d309e9f0b2f3ebed866eaac847f5cd31ed' -or (git status --porcelain)) { throw 'Check source identity' }
$evidence = Join-Path $root '.local/results/astra-f8'
$out = Join-Path $root ('.local/results/replay-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$env:TMP = $env:TEMP = $out
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONNOUSERSITE = '1'
$env:PYTHONUTF8 = '1'
$env:OMP_NUM_THREADS = '2'
$cad = Join-Path $root '.local/cad-venv/Scripts/python.exe'
$backend = Join-Path $evidence 'deps/backend/Scripts/python.exe'
$deps = Join-Path $root '.local/tools/native_deps'
$env:LAB_PYTHON = $env:LAB_CAD_PYTHON = $cad
$env:LAB_TEST_CAD = '1'
cmake -G Ninja -S packages/engineering-core -B "$out/core" -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/core" --parallel 4
& "$out/core/ctest_mms_vv.exe" --f8-fast
& "$out/core/ctest_mms_vv.exe" --structural-fast
cmake -G Ninja -S apps/native -B "$out/native" -DCMAKE_BUILD_TYPE=Release "-DFETCHCONTENT_SOURCE_DIR_GLFW=$deps/glfw-3.4" "-DFETCHCONTENT_SOURCE_DIR_IMGUI=$deps/imgui-144727fad6ded3055d388dadc4072c9c25ee1891"
cmake --build "$out/native" --parallel 4
ctest --test-dir "$out/core" --output-on-failure --output-junit "$out/core.xml"
ctest --test-dir "$out/native" --output-on-failure --output-junit "$out/native.xml"
& $cad -m pytest tests/cad tests/integration/test_project_assets.py -ra "--junitxml=$out/cad-project.xml"
& $cad -m pytest tests/cad/test_reusable_worker.py tests/cad/test_worker_resources.py tests/integration/test_worker_admission.py tests/integration/test_worker_record_locking.py tests/integration/test_worker_retirement.py -o addopts= -ra -s "--junitxml=$out/workers.xml"
Remove-Item Env:LAB_TEST_CAD,Env:LAB_CAD_PYTHON
$env:LAB_PYTHON = $backend
$env:AEROFORGE_NATIVE_EXE = Join-Path $out 'native/AerodynamicsLab.exe'
$env:AEROFORGE_STATE_DIR = Join-Path $out 'native-state'
foreach ($name in 'check_master_plan','reconcile_registry','export_contracts','build_scientific_dossier','generate_capability_matrix') {
    & $backend "scripts/$name.py" --check
    if ($LASTEXITCODE) { throw $name }
}
& $backend -m pytest -ra --tb=short "--junitxml=$out/backend.xml"
```

Check every native command's exit code and the XML. A zero parent script exit alone is insufficient. The original launches overlapped. The sequence above separates resource-heavy runs. An admission refusal or missed time budget is a recorded failure even when an isolated retry succeeds. Do not relax the predicates. `tools/launch.py` and `tools/regress.py` show the exact environment and commands used to collect the logs.

## Package and verify

```powershell
$env:LAB_PYTHON = $cad
$zip = Join-Path $out 'AerodynamicsLab-F8-Astra-RC18-2da345d3-win64.zip'
& $cad -B scripts/package_windows_app.py "$out/package" --native-executable "$out/native/AerodynamicsLab.exe" --source-commit $head --release-id F8-Astra-RC18-2da345d3 --bundle-cad-runtime --cad-venv "$root/.local/cad-venv" --verify-runtime --zip $zip
if ($LASTEXITCODE) { throw 'Packaging failed' }
Get-FileHash -Algorithm SHA256 -LiteralPath $zip
New-Item -ItemType Directory -Path "$out/check" | Out-Null
python -B "$evidence/tools/package_check.py" $zip "$out/check" "$out/standalone Ω"
```

Use `rc18/stage.json` for the exact original invocation and `tools/release_local.py` for the source and executable guards. The original extraction used a fresh path under local application data outside the repository. Verify the original archive independently by passing its path instead of `$zip` and using a new empty destination. `tools/readonly.ps1` scopes a temporary write-denial test to the identified disposable installation. Restore that ACL after testing. Never run fault injection on an owned installation. `tools/negative.py` uses a separate copy.

Use `tools/standalone.py`, `tools/rendercases.py`, `tools/extracted_dispatch.py` and `tools/sdk_probe.py` to inspect the isolated runtime, command matrix and limited environment. Their argument lists, working directories, times and individual exit codes are in `runs.jsonl` and the matching JSON files. The stage-specific scripts expect a matching directory layout, including `install.json` and the selected native build. Use new stage folders and adapt machine paths. Never run the historical patch, adoption, ledger, commit or template-rewrite scripts to replay tests. Those files document how the work was built.


## Reproduce the numerical and measured comparisons

The release-build comparisons live under `rc18/reference-d/results.json`, `rc18/electrical-python.json` and `rc18/extra-physics.json`. Each fixture records its model call, input, reference equation, expected and computed values and tolerance. Use a fresh stage beneath the evidence workspace. The `reference.py` driver expects the corresponding engineering-core build under that stage. Its exact compiler invocation is in the reference directory. Historical proof scripts can assume this checkout location. Use the global guide above for an independent build elsewhere.

```powershell
$stage = 'repeat-' + [guid]::NewGuid().ToString('N')
$run = Join-Path $evidence $stage
New-Item -ItemType Directory -Path $run | Out-Null
& $backend -B "$evidence/tools/extra_reference13.py" $stage
& $backend -B "$evidence/tools/launch.py" $stage build
if ($LASTEXITCODE) { throw "Replay build" }
& $backend -B "$evidence/tools/reference.py" $stage d
& $backend -B "$evidence/tools/reference_py.py" $stage
$env:AEROFORGE_SIT_WORKBOOK = (Resolve-Path 'data/local/source-physical/SIT-transporter-pack/UUT2_BatteryModule_Discharge.xlsx').Path
if ((Get-FileHash $env:AEROFORGE_SIT_WORKBOOK).Hash -ne 'a4679465b35455ca429519fbc47f04f6e42bea608e0de12b978d482873456205') { throw 'Unexpected workbook' }
$env:PYTHONPATH = Join-Path $evidence 'deps/workbook'
& $backend -B -m pytest tests/acceptance/test_p0a_007.py -o addopts= -q -ra
Remove-Item Env:AEROFORGE_SIT_WORKBOOK,Env:PYTHONPATH
```

The last check uses the external publisher workbook. The optional reader directory holds openpyxl 3.1.5 and et_xmlfile 2.0.0. To create an equivalent folder separately from the locked environment, run `& $backend -m pip install --target "$evidence/deps/workbook" openpyxl==3.1.5 et_xmlfile==2.0.0` in an empty reader environment. The reader and the raw research datasets are not supplied in the evidence ZIP. Without the workbook, keep the opt-in case skipped. Do not substitute a generated pack trace.

For campaign inputs consult `data/registry.json`, `docs/SOURCES.md` and the project custody records. Use the publisher bytes under `data/local/source-physical` and the existing freeze files, preserving licensing and partitions. `tools/measured18.py` reads the earlier per-run command arrays, checks the executable script and reference hashes, and redirects the output to the new stage. To repeat it in a second checkout, set its output variable `stage` to an unused directory, relocate the saved command paths to the matching checkout and keep the reference and input hashes unchanged. The exact final interpreter and arguments for each campaign are in `rc18/campaigns.json` under the corresponding `run` path. Do not reinterpret the sampled VTC6 protocol as a complete-cell test. Compare parsed values separately from byte identity. A nonzero summary exit is expected if even one strict comparison differs. `rc18/detector/summary.json` records further checks of the recording classifier.

## Audit evidence

The outer checksum receipt accompanies the evidence ZIP. Test the ZIP and compare each entry with `MANIFEST.json` and `SHA256SUMS.txt`. The verify function in `tools/archive18.py` also requires the separately supplied Windows distribution and the pinned source checkout. Review `working/commits.txt` and `working/repairs.patch` for the change history from F8. `requirements.json` is a section index. `working/denominators.json` records scope and counting rules. Failed attempts retain their own log files. Interrupted commands without a terminal receipt have no pass credit.


## Test the RC18 executable

The verification scripts assume the evidence root `.local/results/astra-f8` under the matching source tree. The original run directories are read-only evidence for reproduction purposes. For a new measurement use a fresh copy with a separate stage name and pass that name to the wrappers. Many scripts intentionally reject pre-existing output names and mismatched commit IDs. The build and installation do not depend on those wrappers. Archived absolute paths describe the test host. Update paths in working copies of scripts and metadata if reproducing elsewhere.

1. Compare the executable and archive to `rc18/archive-confirmed.json`. Extract into a fresh directory outside the checkout. The original directory had a space and the letter Ω in its name. Use isolated writable profile, state and temporary directories, with only Windows system directories on PATH. Review `tools/candidate.ps1`, `tools/readonly.ps1` and `tools/restore18.ps1` for the environment, the test-only deny rule and restoration. Apply any restriction solely to a disposable copy after retaining its exact original access descriptor. Leave other installations untouched.
2. Start the binary with `--no-python`. Check Worker Status before dispatch. Open Simulation and run Python VLM + Wingbox Screening. Look for a refusal, then use the Pro Tools mode toggle to allow Python. Check the banner and distinguish the retained prior result from the new mode. Exit the disposable draft. Compare `rc18/disabled/actions.jsonl` and `rc18/disabled/verification.json`.
3. Start normally at 125% display scale. Inspect the title bar, inspector material, density source, power wire and Explode label before maximizing. Resize and repeat after restoring the window. Compare the visible frame to `rc18/visible-fit.json`. The independent arithmetic fixture is at `apps/native/tests/native_cad_tests.cpp`. The GLFW probe is `tools/placement.py`. For a fresh run, point it to the new native build and use an empty output tag.
4. Use the numbered actions in `rc18/session/actions.jsonl`, the matching frames and `working/workflows.csv` to reconstruct each workflow by control name. A click record can include failed attempts. Use the stored project payload and exported data for persistence checks. File chooser contents are omitted. Use disposable projects and avoid untrusted scripts.
5. For the rounded plate use length 250 mm, width 48 mm, thickness 12 mm and a hole of radius 8 mm. Build exact CAD, inspect the body and repeat after changing material. Compare volume and mass with `tools/verify_gui18.py`. Its geometric formula assumes semicircular ends and a through bore. Compare study revision identifiers to the current geometry after a later edit and reopen. A retained summary cannot establish a cached field or convergence.
6. Reproduce the ordinary cycle, mutex and multiple-window groups separately with `tools/series.ps1`. The helper starts and samples each process. It requires actual interaction. Exercise Ctrl+O, cancel the chooser, then close each explicit secondary. Minimize the owner before ordinary secondary launches and inspect the restored window independently. Keep the primary running for project changes, CAD jobs and cancellation. Use `tools/live_monitor.ps1` for child and GPU sampling. Rates and durations include monitor overhead and user idle time.
7. For the appearance benchmarks alternate the original and candidate executable in `tools/standalone.py` with the bench argument, 300 frames and three repetitions at each part count. For detailed timing use `tools/workload.py` with arguments for the stage, an empty output directory name and 120 samples. See `tools/perf18.py` and `tools/readiness18.py` for the separately timed reusable CAD process. Do not equate a hidden GL frame, a display-paced benchmark, the reusable worker and a one-shot desktop job.
8. See `tools/ubuntu18.py` and `tools/linux_native18.sh` for the Linux build from tracked files. The latter references locally cached packages from the preceding trial. Configure with compatible Ubuntu build tools, local GLFW and ImGui sources, a local Python 3.11 environment with the hash-locked CAD dependencies, an isolated state directory, and the archived sources as the resource root. Configuration, build and software-GL smoke use separate command receipts. No Linux desktop installer is implied.
9. Inspect the release audit and web commands under `rc18` and `web-rc18`. The legacy browser test uses a separate disposable Compose context and a loopback service. It is independent of desktop packaging. Use only an unused Compose project and ports, and keep personal service credentials out of the test environment.

## Earlier procedures and historical tests

The following RC14 procedures explain the historical evidence referenced in the matrices. Names, coordinates and fixture paths in this section belong to that earlier run. For RC18 use the preceding steps, current command receipts and final verification JSON.

## Extracted RC14 desktop sequence

Use an isolated state folder and disposable copies of the example projects. Never save over the historical inputs. The user interface path below corresponds to `rc14/session/actions.jsonl`. The timestamped snapshots in `rc14/session/screens` are application frames. The suffixes are step names, including attempts that did not change anything. File chooser contents are omitted. `tools/session14.txt` preserves the driving method. Use native controls by name if the window position, display scale or profile differs.

1. Start the isolated primary. Maximize and minimize it. With that profile unchanged, start another normal copy. Check the primary window handle and visible restored frame. Minimize again and repeat. The two visible checks are 05 and 07. The complete series is 20 launches. Then start each additional process explicitly with `--allow-multi-instance`. Select that window only, use Ctrl+O, observe Open, press Escape, then Alt+F4. Wait for exit and check the primary before repeating. See `tools/series.ps1` and the exit receipts. Restore the primary, drag the window edge, compare frames 09–13 and maximize.
2. Put disposable copies of `rc8/session/projects/Astra-copy.json` and the independent fork in a writable test directory. Open the copy with Ctrl+O. Confirm the revision and ID in frame 27. In Simulation choose Run Conformal 3D Coupled CFD + FEA. Inspect Results and VM Stress. Check the iteration limit, absent structural field and pressure availability separately. Save with Ctrl+S. Open the fork, inspect its history, then open the copy again. Compare frames 39 and 43 and the saved file `rc14/session/coupled-saved.json`.
3. In Design increase Rotors through 6 to 8 and Arm Length through 0.32 m. Check clearance and the stale state in Results before saving. Compare `rc14/session/assembly-r8.json`. Choose Fine in CFD Mesh Resolution. Run viscous CFD. A geometry refusal is distinct from cancellation. Choose Custom Part in the family selector. Start viscous CFD twice, pressing Cancel CFD during each run. Check that both partial results are discarded.
4. In Design change Part Length from 240 to 250 mm using the stepper. Use Build OCCT Solid. Inspect the completed job. Change the material from CFRP to 6061-T6 and rebuild. Preserve both jobs. The analytic equation, density and numerical differences are in `rc14/session/projects/cad-evidence/comparison.json`. See `tools/verify_gui14.py`. Run nonlinear C3D8 and the conformal coupled study in Simulation. Inspect Results for the actual upstream load and flow status. Save the copy and check revision 13. Preserve the geometry, solve status and caution labels together.
5. After the primary exits, perform 30 separate normal launches. For each, wait for the Engineering CAD workbench title, record its handle, issue Alt+F4 to that window only and wait for the process exit before relaunching. See `cycles-*-exit.json`. The complete primary sample series and the separate GPU and child series are in `primary.jsonl` and `workers.jsonl`. The reported time between process start and exit includes interaction delays. Run `tools/live_summary14.py` on a copy of the evidence folder to cross-check matched handles and regenerate the summary.

Use `tools/regress.py` with a new output stage for every attempt. The separate low-memory repeat used `python -B .local/results/astra-f8/tools/regress.py rc14/isolated cad`, OMP_NUM_THREADS=2, OPENBLAS_NUM_THREADS=1 and PYTHONNOUSERSITE=1. Check the real memory snapshot before interpreting a refusal. The default new CAD job requires its requested 1 GiB plus the greater of 1 GiB or one eighth of system RAM available. No environment substitution or policy edit is part of this test.

For the inventory, compare the command lists, event frames and source lines. In an isolated copy the generator order is `index.py working`, `ui_index.py`, `interface.py`, `register.py rc14`, `capabilities.py rc14`, `verification.py`, `counts14.py` and `sections14.py`. These generators include historical development results and expect the original layout. Preserve the supplied CSV and JSON before running. Instrumented input is separate from activating controls on the unmodified archive. Use `working/workflows.csv` and the RC14 screenshots to check observed packaged outcomes.

## Supplemental test commands

Run from the checkout in a fresh evidence directory. `$backend` is the locked interpreter from `deps/backend/Scripts/python.exe` and `$cad` is the locked CAD interpreter. The reader path below is the isolated optional installation described above. Keep it out of the backend lock.

```powershell
$env:AEROFORGE_SIT_WORKBOOK = (Resolve-Path 'data/local/source-physical/SIT-transporter-pack/UUT2_BatteryModule_Discharge.xlsx').Path
$env:AEROFORGE_UIUC_SWEEPS = (Resolve-Path 'data/local/source-physical/UIUC-APCE-10x5-axial').Path
$env:AEROFORGE_UAV_FD_DIR = (Resolve-Path 'data/local/source-physical/UAV-FD').Path
$env:AEROFORGE_QDRONE_DATA_DIR = (Resolve-Path 'data/local/source-physical/QDrone2-MPC-energy').Path
$env:PYTHONPATH = "$evidence/deps/workbook"
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '2'
$env:PYTHONNOUSERSITE = '1'
& $backend -B -m pytest tests/acceptance/test_p0a_005.py tests/acceptance/test_p0a_007.py tests/acceptance/test_p0a_008.py tests/acceptance/test_p0a_009.py tests/acceptance/test_p0a_010.py tests/acceptance/test_p0a_011.py tests/acceptance/test_p0a_013.py -o addopts= -q -ra --tb=short "--junitxml=$out/external-probes.xml"
```

Expect the A82 failure on the measured host. Retain the exact result from another platform if different. Never regenerate the canonical calibration or relax the equality check. The additional run used all four source roots at once. Review `rc14/external-probes.json` and the XML. `tools/cli_local14.py` demonstrates the separate temporary calibration output, isolated renderer and expected input refusals. No publisher downloads are required for those refusal cases.

The two separate CLI staging probes used the final native executable and the following paths under the test output root. Run them from a fresh shell without the optional reader path. Neither command installs software on the host.

```powershell
& $cad -B scripts/build_windows_installer.py "$out/stage-explicit" --native-executable "$out/native/AerodynamicsLab.exe" --python-runtime "$out/package/python_runtime"
& $cad -B scripts/build_windows_installer.py "$out/stage-auto" --native-executable "$out/native/AerodynamicsLab.exe" --bundle-cad-runtime
```

`tools/staging14.py` compares the root executable, shortcut target and interpreter to the actual release bytes. The primary ZIP is always produced by `package_windows_app.py`. Installer staging does not supersede it.

The final-build control checks use the Dear ImGui test hooks with a hidden native OpenGL window. See `widgets/obs14rc14-compile.json` for the recorded compiler invocation, `volume/obs14rc14.cpp` for the harness, and `tools/observe14.py` for its construction. The test executable links `liblab_native_engine.a`. Rebuild local objects first using the toolchain and pinned dependency paths from the compile records. For example, after rebuilding the test executable, use an empty directory within the workspace as the first argument, a saved plan such as `widgets/obs14rc14-study-guard.plan` as the second, then `1536 864` and the absolute checkout root. Set the working directory to the empty directory. Use the environment redirections in `tools/widgets_deep.py`. Each replay requires its own isolated directory. The directory suffix `-guard` selects the saved multirotor input in this harness. The plan contains input labels and waits. Review the driver exit, events, computed state and visible text together. `tools/check_menu14.py menurc14` compares the first 52 step pairs and `tools/check_menu14.py valuesrc14` compares the additional 30. `tools/effect14.py` assembles the short post-input comparisons using the captured TSV files. An archive replay without the build cache can read `working/control-observations.csv` directly.

For CAD retries use new stage names such as `rc14/resampled` with the same `regress.py` command and locked environment. Review `rc14/cad-attempts.json` for terminal attempts. The final pair is selected together by `tools/decision14.py`. The top-level test metadata under `rc14` stays attached to the original command. The verification JSON also identifies the last pair under `rc14.decisive_suites`.

The local staging ZIPs used to accelerate bundle assembly are scratch data. To verify a saved bundle independently without any build tree or local cache, execute the following from its directory.

```python
import hashlib, json, zipfile
from pathlib import Path
path = Path("ASTRA_EVIDENCE_RC14_721aed88.zip")
receipt = json.loads(Path("ASTRA_EVIDENCE_VERIFIED.json").read_bytes())
assert hashlib.sha256(path.read_bytes()).hexdigest() == receipt["sha256"]
with zipfile.ZipFile(path) as archive:
    manifest = json.loads(archive.read("MANIFEST.json"))
    index = {v[66:]: v[:64] for v in archive.read("SHA256SUMS.txt").decode().splitlines()}
    assert len(archive.namelist()) == len(index) + 2
    assert set(index) == set(manifest["files"])
    for name, entry in manifest["files"].items():
        data = archive.read(name)
        assert len(data) == entry["bytes"]
        assert hashlib.sha256(data).hexdigest() == entry["sha256"] == index[name]
```

## Exact face selection and Push/Pull

The initial negative tests covered an unselected face and a preview mesh. `widgets/scopedrc14g1-extended-freeform1986-guard/step2.tsv` records a disabled button. In `widgets/facerc14-plate` the preview hit did not supply a topological face identity. Do not use a triangle number as the exact CAD face.

For the positive path, choose Sketch, New Freeform OCCT Solid Part and wait for the six-face B-rep. Click Pick 3D Face, select the upper face, confirm its ID and then press Push/Pull. Wait for the worker again. The probe used the default +2 mm offset and selected face 5 with normal along +Z. The feature is recorded in `widgets/breppickrc14-real-guard/step7.json`. In this fixture the starting sketch is a 100 × 80 mm rectangle extruded by 36 mm. Read the resulting `rc14/face-push.step` and compare volume and bounding dimensions to the analytic 38 mm prism. The measured values are in `rc14/face-readback.json`.

`tools/pick14.py` constructs the instrumented face driver and first runs the preview case. The positive plan is `widgets/breppickrc14-real-guard.plan`. Feed that plan to `facerc14.exe` in a fresh test directory ending in `-guard` using `tools/widgets_deep.py` and `widgets/breppickrc14.json`. The hit test locates a visible candidate before sending mouse input. No direct geometry edit is injected. `tools/readback14.py` uses the CAD interpreter. It compares imported STEP dimensions and volume with the nominal fixture at relative tolerance 10⁻⁷.

The original 14 stages were produced over multiple days with isolated application state. Run logs may include prior checkout paths. The evidence excludes redundant staging trees, executable build caches, unlicensed raw datasets, dumps, OS chooser surfaces and credentials. Keep independent copies of the project source at the tested commit and both Windows archives.

### Repeating the RC14 cross-platform analysis

Use separate empty output directories for new runs, with the training and evaluation originals present in the documented local data directory. The archive excludes those raw sources. Consult `tools/linux_replay14.sh` and `tools/uv311.sh` for the WSL commands and interpreter versions. Provision the pinned dependencies before offline use. The first 3.11 installation attempt in `tools/lin311.sh` terminated before executing any tests. The recorded Windows commands are in the `rc14/spectral-win*.json` and `rc14/decision-win314.json` receipts. Recompute the digests with `tools/trace_spectral14.py`. Run `tools/compare_spectral14.py` against the resulting JSON and JUnit files. An exact failure remains a failure even when decisions agree.
