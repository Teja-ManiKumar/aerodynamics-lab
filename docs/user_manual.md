# Aerodynamics Lab — Standalone Desktop User Manual

Aerodynamics Lab (`apps/native/`) is a **100% standalone, local, offline** C++20 + OpenGL 3.3 Core + Dear ImGui engineering workbench for aerospace CAD, meshing, 3D viscous CFD, nonlinear/composite FEA, flight simulation, V&V, and offline PDM/PLM workflows. No running HTTP server or external game engine is required.

> [!NOTE]
> Per project epistemic rules, simulation results built on synthetic/custom geometries carry `DEVELOPMENT` / `UNVALIDATED_CUSTOM` provenance until checked against measured physical campaign evidence (`docs/ACCEPTANCE_LEDGER.md`, `docs/VALIDATION_TOLERANCES.md`).

---

## 1. Building and Launching the Native Desktop Workbench

```powershell
cmake -S apps/native -B apps/native/build -DCMAKE_BUILD_TYPE=Release
cmake --build apps/native/build -j
.\apps\native\build\AerodynamicsLab.exe
```

### Supported CLI Flags (`apps/native/src/main.cpp`)
- **Vehicle Presets (`--preset <name>`):** e.g. `quad`, `hex`, `vtol`, `fixed`, `jet`, `glider`, `seaplane`, `rocket`, `flapping`, `airship`, `benchmark200`, `benchmark2000`.
- **Views & Visualization:** `--4view` / `--four-view`, `--cp` / `--cp-view`, `--stress`, `--motion`, `--zebra`, `--curvature`, `--class-a-gordon`, `--cut` / `--cut-view`, `--cut-axis <x|y|z>`, `--cut-offset <m>`, `--cut-flip`, `--explode <factor>`.
- **Engineering Solvers & Suites:** `--viscous-cfd`, `--nonlinear-fea`, `--cfd-fea-demo`, `--freeform-demo`, `--library-demo`, `--mates-demo`, `--suites`, `--vv-audit`, `--opt-icing`, `--rc-hud`, `--about`.
- **Automation & Benchmarking:** `--smoke-test` + `--screenshot <path>`, `--benchmark-200`, `--benchmark-2000`, `--frames <n>`, `--output <json_path>`.

---

## 2. Viewport, CAD, & Post-Processing Controls

- **3D Navigation & Views:** Single-view or quad-view (`--4view`) with orthographic/perspective camera, live **Section Cut Plane**, **Exploded View**, and GPU-instanced rendering for large assemblies (`200` and `2,000` parts).
- **Shading Modes (`ShadingMode`):** Solid/Shaded, Surface $C_p$, Thermal / $y^+$ / $C_f$ Wall Map, Plastic/Composite Damage, **Zebra Stripes ($G^2/G^3$)**, and **Mean Curvature $H$**.
- **3D Volumetric CFD Post-Processing:** Toggle live **Marching-Tetrahedra Iso-Surfaces** ($C_p$, Mach, or Temperature), interactive **Trilinear Point Probes** with 3D cyan crosshair, 3D streamlines, Q-criterion vortex cores, and **1-click Legacy ASCII `.vtk` export** (`export_viscous_vtk_legacy`) for ParaView / VisIt (`Viscous 3D CFD` tab -> `.local/tmp/viscous_3d_field.vtk`).
- **Display Units (`DisplayUnitSystem`):** Switch live between `Metric (SI)` and `Aviation Imperial` (`ft`, `kts`, `lbm`, `lbf`, `ksi`) at the UI presentation boundary while internal solver storage remains strictly SI.
- **Command Palette & Keymap:** Press `Ctrl+K` to filter and execute commands; customize bindings in `.local/config/keymap.json`.
- **Recovery and macros.** Use the File menu to restore a saved version or the last recovery snapshot. Save Session Python Macro writes recorded viscous CFD speeds and angles to a Python script for DEVELOPMENT screening. The SDK supplies defaults for the remaining inputs. The script excludes geometry, mesh, native solver settings, convergence, results and other edits. Empty, invalid or over-limit journals leave the previous script intact.

---

## 3. Physics, CAD & Engineering Suites Tabs

1. **Viscous 3D CFD (`Viscous 3D CFD` tab):**
   - Select turbulence closure (`Laminar`, `RANS_KW_SST`, `DDES_SST`, `LES_Smagorinsky`), FVM grid resolution (`Coarse`, `Medium`, `Fine` — Medium/Fine enable component-aware thin-feature cut-cell axis clustering `align_axes_to_thin_features`), CHT wall heat flux ($\mathrm{W/m^2}$), **Inlet Turbulence Intensity $Tu$ (%)**, **Sand-Grain Wall Roughness $k_s$ (mm)**, **Outlet Gauge Pressure (Pa)**, and rotor actuator-disk coupling.
   - Outputs $C_L$, $C_D$ (pressure/friction/wave), mean/max $y^+$, separation fraction, global 6-face CV conservation residuals, binary `.aerorst` restart checkpoints, and ParaView `.vtk` export.
2. **Conformal C3D8I & Nonlinear/Composite FEA (`NL FEA & Plies` & `Conformal 3D` tabs):**
   - Native conformal 3D solid FEM uses the static-condensed 9-mode **Taylor C3D8I** incompatible-mode hexahedron with centroid-Jacobian patch modification (`Native Conformal C3D8I FEM`); custom PBR `Finish`/`Tint`/`Metal`/`Rough`/`Alpha` controls adjust viewport shaders only without altering physics or analysis meshes.
   - Nonlinear formulations: Total Lagrangian nonlinear H8 (`C3D8`), J2 radial-return plasticity, Progressive Composite Continuum Damage Mechanics (Hashin / Tsai-Wu FPF & LPF across custom layup stacks), and Explicit Bird-Strike contact (`C3D10`, `MITC4` thin shell, Riks arc-length, $S$-$N$ fatigue, $K_I$/$J$-integral, AGARD 445.6 flutter, and discrete adjoint $\mathrm{d}C_D/\mathrm{d}t$ available via C++20 `lab_core`).
3. **Freeform OCCT CAD, MBD Drafting & Interchange (`packages/geometry/`):**
   - Constrained 2D sketch solver (including $G^3$ splines), persistent topological naming, `extrude_boss`/`extrude_cut`/`revolve`, `loft`/`aero_loft` (including `guide_points_m`), `sweep`, `draft` (`angle_deg`), constant & variable-radius `fillet` (`radius_start_m`, `radius_end_m`), `chamfer`, `shell`, `subdiv_shell`, weldments with cut-lists, sheet-metal K-factor flat patterns (`.dxf`), 2D OCCT HLR + Section A-A + GD&T / MBD PMI (`drawing-mbd`, `File -> Export`), **IGES (`.igs`)**, **STEP AP242/AP214**, **glTF 2.0 (`.gltf`/`.bin`)**, **Wavefront `.obj`**, and air-gapped **`.aeropdm` offline delta-sync** bundles.
4. **V&V, Adjoint & AMR + Opt, PSD & Icing + Poly-FVM, Hypersonic & VOF + 4-Way FSI, ES-EKF & Swarm Tabs:**
   - Run 4-grid formal MMS, NASA TMR flat plate, NASA TM-4074 3-grid GCI, 2:1 balanced Octree + boundary-layer prism meshing, SIMP 3D topology optimization + TPMS Gyroid lattice, Random Vibration PSD vs Miles' equation, Overset Sliding Rotor GCL, 4-bar + Involute Gear Lewis stress, Messinger Ice Accretion, **Unstructured Tet/Dual-Polyhedral FVM** (`.vtu` XML export), **5-species Hypersonic Real-Gas Equilibrium + Fay-Riddell heating**, **Development seaplane planing screen with a prescribed free surface**, **Hygrothermal + Norton-Bailey Creep**, **4-Way Coupled Aero-FEA-Thermal-Powertrain FSI**, **Dynamic Closed-Loop Mates Trajectory**, **15-State ES-EKF (GPS Outage) + MAVLink v2 CRC**, **8-UAV 3D Swarm**, and **Tier-2 10,000-Cycle Endurance** across **170** standard catalog parts.
- **Read-Only Installation vs User State Paths:** In installed distributions (`package_manifest.json`), configuration, keymaps, logs, exports, and temporary worker jobs are written under `%LOCALAPPDATA%\AerodynamicsLab` (Windows) or `~/.local/state/aerodynamics-lab` (POSIX), never inside the installation folder. Developer checkouts use repo-local `.local/`.
- **Runtime Selection (`python_runtime/` vs `--no-python`):** Complete Windows releases built with `--bundle-cad-runtime` ship an isolated `python_runtime/` (Python + `cadquery` / `OCP`) launched with `-s`. Pass `--no-python` to run purely in native C++20 mode (exact OCCT B-Rep/STEP export disabled cleanly). If a bundled runtime is corrupted or missing in an installed package, worker launches fail closed instead of silently falling back to an unrelated system interpreter (override explicitly with `LAB_PYTHON` if desired).
- **Hardware Qualification & Signing Caveat:** Interactive native performance has been benchmarked on Windows `Intel Core Ultra 7 155U` (`15.5 GiB` usable RAM); 8 GB systems, discrete GPUs, macOS/Linux desktop hosts, and signed/notarized installers remain open per `docs/acceptance/P0A-038.md` and Phase 12 release qualification reports.

5. **Traceable Reports:** Export self-contained SVG + tabular HTML engineering dossiers via `scripts/lab_project.py export-html-report` or `AerolabSession.export_html_report(...)`.
