# RC45 Linux package and native recheck

`AerodynamicsLab-F8-Astra-RC45-95d07f10-linux-x64.tar.gz` was built from `95d07f10b335911448d3099165e23aeb1ae3553e`. The unsigned Linux AppDir archive has 518,205,424 bytes and SHA-256 `e6e5b1db366a426182d60d8504adb69d1a0561598a39b392443264e720f9dd6c`. Its executable SHA-256 is `cbd67cdf5dee4692c9790faa0b309583b7c5711a017bca74066457ab0f29b627`.

The archive passed `gzip -t`. All 13,851 members matched the independently extracted files by SHA-256. The extracted `AppRun` rendered the part workbench in Ubuntu WSLg. Its bundled interpreter passed the scientific-worker and exact Open CASCADE runtime probes and exported STEP and DXF. The synthetic rounded plate returned 1.1560278772782064 kg, matching the analytical result. The runtime contained the required local project services. The packaged workflow ran locally with its bundled interpreter.

The linked GNU 15.2 Release library passed 11 independent analytical checks. The Gaussian-square variance fixture returned `FIRST_ORDER_INAPPLICABLE` under the first-order propagation model. Both focused native tests passed. The first full CTest run recorded 16 passes and one failure. The CAD test launched from a separate build directory and selected that directory as its resource root. The preserved diagnostic probe returned exit 1 with a missing `scripts/lab_project.py`, then exit 0 with the exact RC45 source set in `AEROLAB_RESOURCES_DIR`. The unmodified `native_cad_tests` binary then passed in an isolated local run. The corrected full CTest invocation has a separate receipt.

Evidence is under `.local/results/astra-f8-remaining/rc45-current/`. The Linux archive, native screenshot, extracted runtime, package identity and plate are recorded by `linux/verified.json`. The original full run and repeat are under `linux/native-complete.xml` and `linux/cad-retry/`. `linux/cad-probe-exits.txt` records the controlled change. The Linux analytical comparison is `analytical-reference/wsl.json`.

Qualification covers the unsigned AppDir on the tested Ubuntu WSLg environment. A signed package, installed DEB, AppImage, independent Ubuntu machine and macOS acceptance each require separate evidence.
