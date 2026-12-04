# Aerodynamics Lab

An open-source, 100% standalone offline aerospace CAD, multiphysics, and flight-simulation workbench built with **C++20 + OpenGL 3.3 Core + Dear ImGui Docking** ([`apps/native/`](apps/native/CMakeLists.txt)), coupled directly with the `lab_core` double-precision C++20 physics/CAD kernel ([`packages/engineering-core/`](packages/engineering-core/CMakeLists.txt)) and local Python + Open CASCADE (`cadquery` / `OCP`) geometry & CFD/FEA workers ([`packages/`](packages/)).

Legacy `apps/desktop/` (Godot compatibility bridge) and `apps/web/` / `apps/api/` HTTP stacks require **zero runtime dependency** for `AerodynamicsLab.exe`. Start with [AGENTS.md](AGENTS.md), [ROADMAP](docs/ROADMAP.md), [MASTER_PLAN](docs/MASTER_PLAN.md), and [ACCEPTANCE_LEDGER](docs/ACCEPTANCE_LEDGER.md) (Entries 28–39 record current software & benchmark status).

## Core Capabilities Implemented on `main`

- **15 Aerospace Vehicle & Part Studios:** Multirotor (1–32 rotors: Mono/Bicopter/Tri/Quad/Hex/Octo/10–32 Heavy-Lift & eVTOL), Fixed-Wing Trainer, Helicopter (VRS + tail-rotor gyro), Tiltrotor VTOL, Twin-Float Seaplane (Savitsky 1964 planing + hump drag), Jet (MIL-E-5008B inlet/nozzle, Afterburner, Mach 2–6 Ramjet adiabatic skin thermal), Insect Micro-Flapper MAV (Theodorsen/Wagner/LEV), Morphing-Wing Glider, Cargo Slung-Load Hex, VTOL Tailsitter, Reflex Flying Wing, Multi-Stage Rocket / Saturn V / Hypersonic Re-entry (Sutton-Graves + Knudsen), NASA CRM Transonic Airliner, 200-Part Stress Benchmark, and Part Designer Studio.
- **Commercial-Grade CAD Modeling & Multi-Body Mates:**
  - **Parametric + Freeform 2D Constrained Sketcher & Open CASCADE B-Rep Studio:** `H`/`V`/`Len`/`Rad`/`Fix`/`Coinc`/`Perp`/`Par`/`Tan`/`Equal`/`Dist`/`Const` Levenberg-Marquardt constraint solver, `Extrude Boss/Cut`, `Revolve`, `Loft`, `Fillet`, `Chamfer`, `Shell`, 3D Face Picking (`Ctrl+Click`), feature tree suppress/delete, Undo/Redo, lossless JSON roundtrip, and exact `STEP`/`STL`/`DXF` export.
  - **Expanded Standard Part & Propulsion Library (`81` ISO/DIN/UAV Items):** Brushless motors, micro-turbojets, EDFs, propellers, batteries/fuel cells, ESCs/autopilots/LiDAR/servos, ISO 4762 cap screws (`M1.6`–`M10`), DIN 625 ball bearings & linear bushings, and carbon/Alu structural tubes — browse, apply specs, or insert live 3D hardware into assemblies with automatic CoG/inertia/BOM updates.
  - **Full Multi-Body Mechanical Mates & Kinematic Solver:** `Rigid`, `Revolute`, `Prismatic`, `Cylindrical`, `Spherical`, `Gear`, `RackPinion`, and `Planar` constraints with topological `SE(3)` Hamilton `wxyz` kinematics, stop-limit checks, joint reaction forces & bearing FoS, closed-loop 4-bar refinement, OBB/AABB interference detection, and 3D joint axis gizmos.
- **Embedded 3D Surface/Volume Mesher & Panel FVM + Sparse C3D8 FEM:** Meshes active aircraft or OCCT B-Rep parts (Cartesian fluid cut-cell grid + `C3D8` hex solid mesh), solves 3D aerodynamic surface $C_p$, integrated `CL`/`CD`, 9 3D streamlines, and sparse Von Mises stress / `structural_fos`, streaming contours back into OpenGL 3.3 and exporting OpenFOAM `polyMesh`, CalculiX `.inp`, and VTK PolyData decks.
- **Live Controls, HIL & Evidence:** 6-DoF double-precision RK4 flight simulation, Virtual Dual-Stick + USB HID RC Controller, MAVLink USB/COM serial HIL bridge (`packages/physics/autonomy/hil_serial.py`), 10-case Failure Atlas, and Dual Digital-Twin benchmark comparisons.

## Verification & Honesty Policy

All preloaded public datasets and campaigns remain strictly classified **`DEVELOPMENT`** (with exact publisher SHA-256 verification), and user-modified CAD or CFD/FEA runs remain **`UNVALIDATED_CUSTOM`** until matched third-party physical rig and flight-test receipts exist under [`data/registry.json`](data/registry.json).

## Quickstart & Build

### Native C++20 Workbench (`AerodynamicsLab.exe` — Primary)

```powershell
cmake -S apps/native -B apps/native/build -DCMAKE_BUILD_TYPE=Release
cmake --build apps/native/build --config Release --parallel
ctest --test-dir apps/native/build -C Release --output-on-failure
.\apps\native\build\AerodynamicsLab.exe
```

### Tests, Contracts & Offline Packaging

```powershell
python -m pytest -q
python scripts/check_master_plan.py --check
python scripts/reconcile_registry.py --check
python scripts/export_contracts.py --check
python scripts/package_windows_app.py dist/AerodynamicsLab --zip dist/AerodynamicsLab-win64.zip
```

### Optional Offline External Datasets (`data/local/`)

Compact benchmark extracts live under `data/benchmarks/public/`. Multi-hundred-MB raw external research archives (CMU AirLab M100 `flights.csv` and Zenodo IDF-DS fixed-wing archives) can be downloaded on demand via:

```powershell
python scripts/fetch_open_datasets.py --list
```

## License

[Elastic License 2.0 (ELv2)](LICENSE) — Copyright 2026 Teja-ManiKumar (see [NOTICE](NOTICE) for third-party component and dataset attributions).
