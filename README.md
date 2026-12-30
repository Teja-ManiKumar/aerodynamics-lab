# Aerodynamics Lab

An **Elastic License 2.0 (ELv2)**, **100% standalone, local, offline** aerospace CAD, multiphysics CFD/FEA, GNC, and flight-simulation workbench built with **C++20 + OpenGL 3.3 Core + Dear ImGui Docking** ([`apps/native/`](apps/native/CMakeLists.txt)), powered by the zero-Python `--no-python`-capable `lab_core` double-precision C++20 engineering kernel (`80+` C++20 source/header/test files in [`packages/engineering-core/`](packages/engineering-core/CMakeLists.txt) and `apps/native/`) alongside optional Python + Open CASCADE (`cadquery` / `OCP`) extensions ([`packages/`](packages/)).

Legacy `apps/desktop/` (Godot compatibility bridge, slated for retirement once multi-OS native CI finishes green) and frozen legacy `apps/web/` / `apps/api/` HTTP stacks require **zero runtime dependency** for `AerodynamicsLab.exe`. Documentation entry points: [AGENTS.md](AGENTS.md), [USER_MANUAL.md](docs/USER_MANUAL.md), [API_REFERENCE.md](docs/API_REFERENCE.md), [ROADMAP](docs/ROADMAP.md), [MASTER_PLAN](docs/MASTER_PLAN.md), and [ACCEPTANCE_LEDGER](docs/ACCEPTANCE_LEDGER.md).

## Implemented Software Capabilities

- **17 Aerospace & Benchmark Presets:** Multirotor (Mono/Bicopter/Tri/Quad/Hex/Octo/Heavy-Lift & eVTOL), Fixed-Wing Trainer, Helicopter (VRS + tail-rotor gyro), Tiltrotor VTOL, Twin-Float Seaplane (2-Phase Eulerian VOF + Savitsky planing), Jet (MIL-E-5008B inlet/nozzle, Afterburner, Mach 2–6 Ramjet + 5-species equilibrium hypersonics), Insect Micro-Flapper MAV (Theodorsen/Wagner/LEV), Morphing-Wing Glider, Slung-Load Hex, VTOL Tailsitter, Flying Wing, Multi-Stage Rocket / Re-entry (Fay-Riddell + Tauber-Sutton + Knudsen), Transonic Airliner, 200-Part & GPU-Instanced **2,000-Part Stress Benchmarks (`~60 FPS`)**, and Part Designer Studio.
- **Commercial-Grade CAD, Surfacing, Drafting & Interchange:**
  - **Constrained & Enterprise CAD:** Constrained 2D sketcher (`H`/`V`/`Len`/`Rad`/`Fix`/`Coinc`/`Perp`/`Par`/`Tan`/`Equal`/`Dist`/`G3 Curvature`), **Zero-Python Pure C++20 B-Rep (`Extrude`, `Revolve`, `Loft`, `BVH_SDF` CSG `Union`/`Cut`/`Intersect` Booleans, `Shell`, `VariableFillet`, `Heal`, STEP AP214 Roundtrip, optional `LAB_HAS_OCCT`)**, **Class-A Gordon NURBS ($G^0/G^1/G^2$) + 5x5 Micron Bezier Sculpting**, **Convergent Facet+B-Rep Synchronous Push/Pull**, **2D->3D PMI & AS9102 FAI**, **Aerospace Rib/Joggle Sheet Metal**, **Obstacle A* 3D Pipe/Harness Routing + DRC**, **No-Code Knowledgeware Rules**, live **Zebra Stripes & Mean Curvature $H$** shaders, weldments + cut-lists, and ECAD IDF 3.0.
  - **2D Orthographic Blueprints, OCCT HLR + Section A-A + Automated ISO 128/ASME Y14.5 Multi-View & BOM Balloon Drawings + GD&T & Tolerance Stack-Up (`drawing-mbd`, `cad_drafting_plm_pro`)** alongside neutral **STEP AP242/AP214**, **IGES (`.igs`)**, **glTF 2.0 (`.gltf`/`.bin`)**, **Wavefront `.obj`**, **STL**, **DXF**, and **ParaView `.vtk` / `.vtu`** exports.
  - **Expanded Aerospace Hardware Catalog (`1,425` Parametric + `170` Detailed ISO/DIN/AN/MS/NAS/UAV Items)** across 8 categories + **Dynamic Multi-Body Mates (`Rigid`, `Revolute`, `Prismatic`, `Cylindrical`, `Spherical`, `Gear`, `RackPinion`, `Planar`)** + **50,000-Part Octree Frustum LoD (`< 16 ms`)**.
  - **Pro Productivity, Interactive Viewport & Serverless Peer Sharing:** Unified CAE Workflow Panel, **Ray-Picked 3D XYZ Transform Gizmos**, **CAD Navigation Presets** (Fusion 360 / SolidWorks / Blender / Siemens NX), **Drag-and-Drop Multi-Format Import**, `<1 ms` **Live VLM Polars & Live CFD Residual Convergence Charts + Cancel**, Volumetric Marching-Tetrahedra Iso-Surfaces, 3D Velocity Cones, Scalar Colorbar Legend, GUI Visual Control Node Editor (`ControlGraph` -> MISRA-C:2012 + PX4/STM32 + `(A,B,C,D)` Linearizer), Interactive 2D Y14.5 HLR Drawing Sheet, Parametric Variables Table, `$0/month` **Serverless `.aerobundle` Peer Sharing** (ZIP + SHA-256 ancestry + diff + static hub fetch), and native **C++20 Open-Source Bridges** (`.vsp3`, `.pol`, `.msh`, `.param`, `.csv`, `.pvd`).
- **High-Fidelity C++20 & OpenCL GPU Multiphysics CFD, Nonlinear/Composite FEA & Optimization:**
  - **Runtime OpenCL GPU Compute + GPU-Resident CSR SpMV (`solve_csr_opencl_gpu`) + `1,000,000`-DOF 5-Level Multigrid (`solve_large_scale_csr_1m_dof`, `~96 ms` / `26.2 MiB`) + Multi-Part Dirty-CAD BVH Shrink-Wrapper (`heal_and_mesh_multi_part_dirty_cad`) + Overlapping Schwarz / `LAB_HAS_MPI` / `LAB_HAS_CUDA` Hooks**, **3D Viscous FVM Navier-Stokes**, **Coupled Implicit 2nd-Order MUSCL + Spalding Wall-Function + Reacting Compressible HLLC + SST RANS**, **Curved Body-Fitted Multi-Layer Prism BL Inflation ($y^+ < 1$) + Sharp-Ridge (>35°) Meshing**, **6-Species CHEMKIN Flame**, **3D Battery Pack P2D Thermal Propagation**, **3D Tank SPH+CHT**, **3D BVH Ray-Traced S2S Radiosity**, **3D Stator Maxwell EM Steinmetz Losses**, **Farassat 1A FW-H Acoustics**, and **Zero-Disk In-Situ Derived Pipeline**.
  - **Body-Fitted Unstructured Tetrahedral & Dual-Polyhedral FVM** with Green-Gauss linear-exact gradients, Rusanov/Rhie-Chow flux limiting, and XML `.vtu` export + **2:1 Balanced Octree AMR & Boundary-Layer Prisms** ($y^+ \approx 1.0$) + **OpenMP / Galerkin AMG-PCG / BiCGSTAB** sparse solvers.
  - **5-Species Equilibrium Hypersonic Real-Gas Aerothermodynamics** & **2-Phase Eulerian VOF Seaplane Planing/Spray**.
  - **Conformal C3D8I, Nonlinear & Enterprise FEA:** Native conformal **Taylor C3D8I** incompatible-mode hexahedron FEM (`solve_fea_on_conformal_mesh_ext`; resolves beam shear locking with distorted affine + free thermal patch invariance), Total Lagrangian H8, J2 radial-return plasticity, Hashin / Tsai-Wu progressive composite CDM, explicit bird-strike & progressive **3D BVH Self-Contact Crush**, **2-Stage 3D H8 Bolt Pretension**, **3D Bilinear CZM Mode-I Delamination**, **3D Hermitian Bloch-Floquet Cyclic Sector Modes**, **3D Ogden-Mullins + Prony**, **3D Craig-Bampton CMS**, extended **`.bdf`/`.inp` ingestion (`GRID`, `CTETRA`, `CHEXA`, `RBE2`, `MAT8`, `PCOMP`, `CBUSH`, `*CONTACT PAIR`)**, `C3D10`, `MITC4`, Riks, Hertzian contact, Generalized **Eigen-Buckling**, **ASTM E1049 Rainflow Fatigue**, **AGARD 445.6 flutter**, **Discrete Adjoint $\mathrm{d}C_D/\mathrm{d}t$**, **SIMP 3D Topology Optimization + TPMS Gyroid**, and **4-Way Coupled Aero-FEA-Thermal-Powertrain FSI**.
  - **V&V & UQ:** Formal 4-grid MMS ($p \approx 2.00$), NASA TMR flat plate & TM-4074 3-grid GCI dossiers, Saltelli Sobol UQ, fail-closed credibility propagation (`propagate_upstream_qualification` rejects unauthenticated caller self-promotion), and volumetric Marching-Tetrahedra iso-surfaces + live 3D viewport field probes.
- **Flight Dynamics, 15-State ES-EKF, Control Graph Compiler, DO-330 Template Kit & Python SDK:**
  - Double-precision 6-DoF RK4, **15-State Error-State EKF (`EsEkf15`)** with biased IMU/GPS outage recovery + Baro/Mag fusion, **binary MAVLink v2 (`0xFD`) X.25 CRC-16** framing, **3D Multi-UAV Swarm collision avoidance**, MIL-F-8785C / LQR / ARINC 429 / MIL-STD-1553B analysis, deterministic UDP HIL jitter monitor, **MISRA-C:2012 Attitude & Arbitrary DAG+FSM Visual Control-Block Compiler with Compiled C99 SIL Equivalence (`< 1e-11`) & `100%` MC/DC Coverage**, and **DO-330/DO-178C User-Environment Qualification Kit** (`scripts/generate_do330_qual_kit.py`).
  - Offline PDM Vault (immutable revisions, checkout locks, ECOs, **air-gapped SHA-256 `.aeropdm` replication packs**), `Ctrl+K` Command Palette, live SI / Aviation Imperial UI toggle, crash recovery, macro recording, **public `aerolab` Python SDK** (`AerolabSession`, `UnitConverter`), and self-contained SVG + tabular HTML dossiers.

## Verification & Honesty Policy

All preloaded public datasets and campaigns remain strictly classified **`DEVELOPMENT`** (with exact publisher SHA-256 verification), and user-modified CAD or CFD/FEA runs remain **`UNVALIDATED_CUSTOM`** until matched third-party physical rig and flight-test receipts exist under [`data/registry.json`](data/registry.json). Software exits prove mathematical/software verification, never physical airworthiness certification.

## Quickstart & Build

```powershell
cmake -S apps/native -B apps/native/build -DCMAKE_BUILD_TYPE=Release
cmake --build apps/native/build -j
ctest --test-dir apps/native/build --output-on-failure
.\apps\native\build\AerodynamicsLab.exe
```

### Tests, Contracts & Standalone Packaging

```powershell
python -m pytest -q
python scripts/check_master_plan.py --check
python scripts/reconcile_registry.py --check
python scripts/export_contracts.py --check
python scripts/package_windows_app.py dist/AerodynamicsLab --native-executable apps/native/build/AerodynamicsLab.exe --bundle-cad-runtime --verify-runtime --zip dist/AerodynamicsLab-win64.zip
python scripts/package_unix_app.py dist/unix --platform both
```

For Windows releases, pass the path of the executable just built. Multi-configuration generators typically put it under `apps/native/build/Release`. Both Windows packaging commands accept `--native-executable`. The installer command requires it. A build found automatically is an unverified stage. The Git field describes the staged source files. Retain the compile log and compare the binary hash before distribution.

### Runtime Modes, Writable State & Hardware Qualification Scope

- **Standalone `--bundle-cad-runtime` vs `--no-python`:** When packaged with `--bundle-cad-runtime` (and verified via `--verify-runtime`), Windows distributions embed a portable Python 3.11 + Open CASCADE (`cadquery` / `OCP`) runtime under `python_runtime/`, allowing installed non-repo launches without system Python. Passing `--no-python` runs purely on the native C++20 `lab_core` workbench while disabling exact OCCT B-Rep/STEP worker commands cleanly. Unbundled source stages without `python_runtime/` require an explicit `LAB_PYTHON` override (silent system-`PATH` fallback is disabled inside installed packages).
- **Read-Only Install Tree vs OS User Data:** Installed builds treat their installation root as read-only (`package_manifest.json`) and write logs, caches, worker scratch workspaces, keymaps, and exports under `%LOCALAPPDATA%\AerodynamicsLab` (Windows) or `$XDG_STATE_HOME` / `~/.local/state/aerodynamics-lab` (POSIX). Dev checkouts continue using repo-local `.local/`.
- **Windows ZIP installation:** Extract the ZIP and run its `install_windows.ps1`. The script verifies the payload and installs it under `%LOCALAPPDATA%\Programs\AerodynamicsLab\<release>-<digest>`. Use `-InstallDir` to specify a new folder. Windows ZIP releases install side by side, so you can return to an earlier version by launching its `AerodynamicsLab.exe`.
- **Hardware & Signing Status:** Native benchmark qualification has been measured locally on Windows (`Intel Core Ultra 7 155U`, integrated Intel Graphics, `15.5 GiB` usable RAM; see `docs/acceptance/P0A-038.md`). Lower-memory 8 GB PCs, discrete GPUs, macOS interactive Metal UI, Linux GPU OpenGL, and hardware-in-the-loop targets remain unmeasured outside CI. Releases remain **unsigned** (no Authenticode, GPG/DEB signing, or Apple notarization certificate) until official signing credentials and installer/user acceptance are completed.

## License

[Elastic License 2.0 (ELv2)](LICENSE) — Copyright 2026 Teja-ManiKumar (see [NOTICE](NOTICE) for third-party component and dataset attributions).
