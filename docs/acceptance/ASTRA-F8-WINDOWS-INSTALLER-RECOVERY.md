# Windows ZIP installation and recovery

Finding A148 covers the production PowerShell entry point in the offline Windows ZIP. The original RC47 script copied into the application’s user-data directory. An isolated reproduction held the previous executable open for reading with writes denied. The installer exited zero and printed success after a nonterminating copy error. The old executable and an obsolete solver file remained beside newly copied data. The actual RC47 script had SHA-256 `425c0a481477edb7b81e4ac7908eb3b10182e1528af42ae84cec5498bb910fe3`. The output and resulting file checks are preserved under `rc48-current/installer-baseline/`.

Commit `3c72e4927a74bf104fdb16d33c25620da880f3b6` stages every listed file in a sibling directory on the destination volume. It verifies the manifest against the checksum inventory, hashes the copied files and publishes the directory with a single move. A failed copy or checksum discards the staging directory. If an installation directory already exists, the installer refuses it. The default path uses the release label and a manifest digest under `%LOCALAPPDATA%\Programs\AerodynamicsLab`. The existing user-data directory remains available to the application. Starting the previous version is the supported Windows ZIP rollback.

The two PowerShell entry points share the same install path. The optional Desktop shortcut in `Install-AerodynamicsLab.ps1` points to the published executable. If shortcut creation fails, the script reports the installed location and warns about the shortcut.

The first locked Windows test run passed 19 cases and found a PowerShell module discovery failure in the new installer fixture. The installer now uses the built-in .NET SHA-256 implementation directly. The eight-case locked Windows source-binding suite then passed. The new test exercised both generated entry points, verified the installed inventory, confirmed that a second invocation refused the existing directory, installed into a second directory with a Unicode character, and refused a modified payload without publishing a directory or leaving staging files. The saved project bytes were preserved. See `windows-installer-repair/focused.log` and `windows-installer-repair/installer-retest.log`.

```powershell
python -m pytest tests/unit/test_release_source_binding.py -q
python scripts/export_contracts.py --check
python scripts/reconcile_registry.py --check
python scripts/check_master_plan.py --check
```

The unchanged RC49 ZIP at source `3c72e49` was then extracted to a Unicode path and installed with Windows PowerShell in an isolated profile. Installation completed in 294.078 seconds while the prior RC48 executable had writes denied. A second invocation refused the existing destination. All 12,705 installed payload files passed integrity after the new native app launched and its bundled OCCT worker exported STEP and DXF. The observed rounded-plate mass matched the analytic value of 1.1560278772782064 kg. The saved project bytes stayed intact, and the temporary installation and extraction were removed.

The first live attempt reached the test harness’s 240-second cutoff. The successful rerun extended the harness limit to 900 seconds and used the same package bytes. See `rc49-current/installed-receipt.json`, `installer-timeout-240s.log` and `artifact-metadata.json`.

The 346,963,572-byte RC49 archive has SHA-256 `4ec45bb0f938dce28056c73e99252d00b06d6226bbaaa6d9a77c93643e9cb55f`. It is unsigned. The Inno Setup template, optional Desktop shortcut creation, insufficient-storage handling, concurrent installation and uninstall retain separate verification requirements. Independent physical acceptance remains open.
