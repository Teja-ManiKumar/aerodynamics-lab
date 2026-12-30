# Aerodynamics Lab — API & Worker Reference

This reference documents the public Python scripting SDK (`packages/aerolab`), the local JSON worker dispatcher (`scripts/lab_project.py`), and the core C++20 libraries (`packages/engineering-core`, namespace `lab`).

---

## 1. Public Python SDK (`packages/aerolab`)

### Installation / Import Path
Ensure `packages` is on `PYTHONPATH` (or invoke from `.local/cad-venv` / workspace root):

```python
from aerolab import AerolabSession, UnitConverter, __version__
```

### `UnitConverter` (`packages/aerolab/sdk.py`)
Explicit SI <-> Aviation Imperial conversion helpers at presentation/API boundaries:
- `meters_to_feet(m: float) -> float` / `feet_to_meters(ft: float) -> float`
- `mps_to_knots(mps: float) -> float` / `knots_to_mps(kts: float) -> float`
- `kg_to_lbm(kg: float) -> float`
- `newtons_to_lbf(n: float) -> float`
- `mpa_to_ksi(mpa: float) -> float`

### `AerolabSession(repo_root=None, *, workspace_dir=None)`
Drives local engineering workers via JSON IPC (`scripts/lab_project.py`) and records call history in `.history`. By default each session gets a separate directory under `sdk_runs` in the application state directory. `AEROFORGE_STATE_DIR` overrides that root. A development checkout uses `.local`, and installed applications use the local user profile. Read `session.workspace_dir` for the exact path. An explicit workspace or output path resolves from the caller’s working directory.

| Method | Signature | Description |
| --- | --- | --- |
| `run_worker_command` | `(command: str, payload: dict, *, tag: str \| None = None) -> dict` | Invoke any worker command synchronously via JSON input/output files. |
| `solve_viscous_cfd` | `(airspeed_m_s=35.0, alpha_deg=4.0, wingspan_m=1.65, closure="RANS_KW_SST") -> dict` | Run a quasi-3D screening correlation with an optional NASA TM-4074 reference comparison. This method excludes the native finite-volume solve. |
| `solve_nonlinear_fea` | `(mode="progressive_composite_cdm", aero_lift_n=280.0, load_factor_g=4.5) -> dict` | Run nonlinear / composite progressive failure FEA. |
| `build_class_a_surface` | `(length_m=1.25, width_m=0.45, crown_height_m=0.14, export_dir=None) -> dict` | Construct Class-A Gordon NURBS surface + $G^0/G^1/G^2$ audit + STEP export. |
| `export_html_report` | `(spec: dict, output_html: Path \| None = None) -> dict` | Generate standalone SVG + tabular HTML V&V dossier. |
| `run_parametric_sweep` | `(airspeeds_m_s: list[float], alpha_deg=4.0) -> list[dict]` | Evaluate parametric airspeed sweeps via `solve_viscous_cfd`. |

---

## 2. Local Worker CLI (`scripts/lab_project.py`)

Usage:

```bash
python scripts/lab_project.py <command> <input_json> <output_json>
```

Key supported commands include:
- CAD, Sheet Metal & PLM: `build-custom-part`, `class-a-surface`, `sheet-flat-pattern`, `plm-vault-eco`, `plm-vault-action`
- Aerodynamics, Structures & Flight GNC: `aero-vlm-trim`, `conceptual-sizing`, `high-fidelity-cfd`, `viscous-3d-cfd`, `wingbox-fea`, `nonlinear-fea`, `modal-buckling-flutter`, `two-way-fsi`, `gnc-trim-lqr`, `gnc-tecs-l1-sim`, `gnc-hil-cosim`, `hil-probe`, `afc-x65-solve`, `invent-vehicle-sim`
  - `hil-probe` lists serial ports and checks the MAVLink software codec. Even in `live_serial` mode it opens no ports. Caller-supplied heartbeat bytes remain synthetic. Physical board connection and live heartbeat verification are unavailable.
- Verification & Reporting: `export-html-report`, `physical-vv-dossier`, `verify-release-bundle`
- Open-Source Ecosystem & Pro Tools Bridges: `compile-control-graph`, `run-python-session`, `export-y145-svg`, `import-vsp3`, `export-pvd`

`build-custom-part` requires `part_name` and explicit `density_source` provenance; freeform feature operations in `packages/geometry/freeform_cad.py` (`build_freeform_cad_model`) include `extrude_boss`, `extrude_cut`, `revolve`, `loft` / `aero_loft` (with optional `guide_points_m`), `sweep`, `draft`, `fillet` (constant `radius_m` or variable `radius_start_m` / `radius_end_m`), `chamfer`, `shell`, `subdiv_shell` / `tspline_cage`, `mirror_solid`, `linear_pattern_3d`, and `weldment_frame`.

---

## 3. Core C++20 Engineering Library (`packages/engineering-core`, namespace `lab`)

Linked into `apps/native/AerodynamicsLab.exe` and tested directly via CTest (`packages/engineering-core/tests/`):

| Header | Primary APIs & Types |
| --- | --- |
| `lab/viscous_3d_cfd.hpp` | `ViscousCfdConfig` (`closure`, `nx/ny/nz`, `align_axes_to_thin_features`, `wall_heat_flux_w_m2`, `turbulence_intensity`, `wall_roughness_m`, `outlet_gauge_pressure_pa`, `rotor_disks`, `.aerorst` checkpoints), `solve_viscous_3d_cfd(...)`, `export_viscous_vtk_legacy(...)`, `validate_poiseuille_channel_bc(...)` |
| `lab/nonlinear_fea.hpp` | Total Lagrangian H8, J2 radial-return plasticity, Hashin/Tsai-Wu progressive CDM, explicit bird-strike penalty contact |
| `lab/advanced_fea_adjoint.hpp` | `C3D10`, `MITC4` thin shell, Crisfield Riks arc-length, Neo-Hookean hyperelasticity, Hertzian contact, Basquin $S$-$N$ / $J$-integral fracture, AGARD 445.6 flutter, discrete adjoint $\mathrm{d}C_D/\mathrm{d}t$ |
| `lab/mesh_amr_prism.hpp` | 2:1 balanced Octree AMR, boundary-layer wall prism extrusion (`y+` sizing), Jacobian/skewness/non-orthogonality quality gates |
| `lab/units_and_sparse.hpp` | Compile-time `Quantity<M,L,T,K>` SI dimensional types, CSR sparse matrices, 2-level Galerkin AMG-PCG & BiCGSTAB (OpenMP) |
| `lab/verification_vv.hpp` | 4-grid FVM/FEA MMS spatial order verification, NASA TMR flat-plate & TM-4074 3-grid GCI dossiers |
| `lab/industrial_extensions.hpp` | SIMP 3D topology optimization + Gyroid lattice, Random Vibration PSD, Overset Rotor GCL, Closed-loop 4-bar/Gear reactions, Messinger Icing, Marching-Tetrahedra 3D iso-surfaces & point probes, RCB Schwarz halo check |
| `lab/unstructured_poly_fvm.hpp` | `solve_unstructured_poly_fvm(...)` (Green-Gauss gradients, Rusanov/Rhie-Chow flux across tet & polyhedral cells), `export_unstructured_vtu(...)`, `export_surface_gltf2_and_obj(...)` |
| `lab/hypersonic_multiphase.hpp` | `evaluate_hypersonic_real_gas(...)` (5-species equilibrium air, Fay-Riddell + Tauber-Sutton heating), `solve_vof_seaplane_planing(...)` (Development screen with a prescribed surface and a local Savitsky-form comparison), `evaluate_hygrothermal_creep(...)` |
| `lab/multiphysics_coupled.hpp` | `solve_coupled_4way_multiphysics(...)`, `solve_dynamic_mechanism_trajectory(...)`, `run_long_session_tier2_endurance(...)` |
| `lab/controls_and_systems.hpp` | `evaluate_flight_dynamics_and_control(...)`, `run_es_ekf15_sensor_fusion(...)`, `encode_mavlink_v2_frame(...)` / `verify_mavlink_v2_crc(...)`, `encode_mavlink_hil_sensor_v2(...)`, `decode_mavlink_hil_actuator_controls_v2(...)`, `run_mavlink_hil_loopback_step(...)`, `probe_serial_com_port(...)`, `simulate_multi_uav_swarm_3d(...)` |
| `lab/spatial_bvh.hpp` & `lab/cad_robustness_hil.hpp` | Gordon $G^0/G^1/G^2$ patches, BVH picking, topology fuzzer, mesh healing, deterministic UDP HIL jitter monitor, Saltelli Sobol UQ |
| `lab/solver_upgrades_g04_g30.hpp` | `solve_gamma_retheta_transition(...)`, `validate_naca0012_stall_polar()`, `solve_muscl_hllc_shock_and_wedge(...)`, `verify_mortar_load_conservation(...)`, `solve_fe_eigenvalue_buckling(...)`, `evaluate_rainflow_fatigue_spectrum(...)` |
| `lab/cad_enterprise_nx.hpp` | `solve_convergent_synchronous_edit(...)`, `sculpt_class_a_bezier_surface(...)`, `convert_2d_drawing_to_3d_pmi_and_fai(...)`, `solve_aerospace_sheet_metal_features(...)`, `solve_schematic_to_3d_routing_drc(...)`, `evaluate_knowledgeware_rules(...)` |
| `lab/cfd_multiphysics_pro.hpp` | `generate_wrapped_mosaic_mesh(...)`, `solve_tfm_combustion_flame(...)`, `solve_lagrangian_dpm_spray(...)`, `solve_newman_p2d_thermal_abuse(...)`, `solve_sph_cht_coupled(...)`, `solve_s2s_radiation_enclosure(...)`, `solve_fwh_acoustic_propagation(...)`, `run_insitu_filter_pipeline(...)` |
| `lab/fea_enterprise_pro.hpp` | `solve_fea_on_conformal_mesh_ext(...)` (`C3D8I_Hexahedron_8GP_IncompatibleModes`), `solve_bolt_pretension_joint(...)`, `solve_czm_dcb_delamination(...)`, `solve_cquad8_shell_mesh(...)` (8-node Mindlin-Reissner curved shell vs Navier), `solve_cyclic_sector_modes(...)`, `solve_mullins_viscoelastic(...)`, `solve_explicit_self_contact_crush(...)`, `solve_craig_bampton_and_vibroacoustic(...)`, `solve_fea_on_conformal_mesh(...)`, `solve_external_fea_deck(...)` |
| `lab/conformal_volume_mesher.hpp` | `generate_conformal_solid_fea_mesh(...)`, `generate_conformal_cfd_volume_mesh(...)`, `align_axis_coords_to_thin_spans(...)`, `heal_and_mesh_multi_part_dirty_cad(...)` (BVH dirty multi-part CAD shrink-wrap + BL prism), `parse_external_fea_deck(...)` (`GRID`/`CTETRA`/`CHEXA`/`CQUAD8`/`PSHELL`/`MAT8`/`PCOMP`/`PCOMPG`/`RBE2`/`RBE3`/`MPC`/`CGAP`/`PGAP`/`CBUSH`/`CREEP`/`FOLLOWER` + `.inp`), `parse_fluent_msh_ascii(...)` |
| `lab/hpc_compute_backend.hpp` | `solve_3d_poisson_opencl_gpu(...)`, `solve_csr_opencl_gpu(...)`, `solve_fvm_flux_opencl_gpu(...)` (GPU-resident OpenCL FVM Rusanov kernel + CSR SpMV), `solve_large_scale_csr_1m_dof(...)` (`1,000,000` DOFs in `~96 ms` / `26.2 MiB`), `solve_distributed_schwarz_domain_decomp(...)`, `solve_mpi_or_schwarz_large_scale(...)` (`LAB_HAS_MPI` / `LAB_HAS_CUDA`) |
| `lab/unstructured_compressible_rans.hpp` | `heal_and_shrinkwrap_stl(...)` (exact triangle-distance watertight voxel wrapper), `generate_curved_prism_bl_mesh(...)`, `solve_unstructured_compressible_rans(...)` (`RansLinearSolver::BlockLusgs`/`Gmres`, MRF Coriolis source, live `progress_cb` + cancellation) |
| `lab/multiphysics_domain_pro.hpp` | `solve_newman_p2d_thermal_abuse_3d(...)`, `solve_sph_cht_coupled_3d(...)`, `solve_s2s_radiation_enclosure_3d(...)`, `solve_multispecies_chemkin_flame(...)`, `solve_3d_motor_em_losses(...)` |
| `lab/cad_drafting_plm_pro.hpp` | `benchmark_50k_assembly_octree_lod(...)`, `solve_tolerance_stackup_1d_3d(...)`, `generate_iso_y14_5_production_drawing(...)` |
| `lab/live_aero_vlm_cad.hpp` | `solve_vlm_live_polar(...)` (`<1 ms` 3D VLM + Trefftz drag + neutral point), `evaluate_nurbs_surface(...)`, `brep_extrude_profile`/`revolve`/`loft`/`fillet`/`variable_fillet`/`shell`/`heal` + `brep_boolean_op` (`Union`/`Cut`/`Intersect`) + optional `LAB_HAS_OCCT`, `export_brep_to_step_ap214`/`import_step_ap214_to_mesh`, `project_orthographic_hlr`, `generate_parametric_hardware_catalog()` (`1,425` items) |
| `lab/control_compiler_pro.hpp` | `build_default_flight_control_graph()`, `compile_control_graph_c99(...)` (24-block DAG+FSM -> MISRA-C:2012 + `100%` MC/DC + PX4/STM32/CMake targets), `linearize_aircraft_trim_abcd(...)` |
| `lab/ecosystem_bridges.hpp` | Zero-Python C++20 bridges: `parse_openvsp_vsp3_cpp`, `export_openvsp_vsp3_cpp`, `parse_xfoil_polar_cpp`, `format_xfoil_polar_cpp`, `parse_ardupilot_param_cpp`, `parse_flight_telemetry_csv_cpp`, `export_paraview_pvd_cpp` |
| `lab/peer_bundle.hpp` | `$0/month` Serverless P2P Sharing: `sha256_hex`, `export_aerobundle_file`, `import_and_verify_aerobundle_file`, `compare_aerobundles`, `fetch_https_optional` |

---

## 4. MISRA-C:2012 Flight Codegen, Graph Compiler & DO-330 Qualification Kit
- `packages/physics/autonomy/misra_codegen.py`: `generate_misra_c_attitude_controller(...)`, `audit_misra_c2012_rules(...)`, and `verify_sil_compiled_equivalence(...)` (compiles C99 output locally and checks closed-loop parity `< 1e-11 Nm` + NaN fail-closed safety).
- `packages/physics/autonomy/control_block_compiler.py`: `ControlGraph`, `compile_control_graph_to_misra_c(...)`, and `verify_compiled_graph_sil_and_mcdc(...)` (arbitrary DAG + FSM -> MISRA-C:2012 C99 -> compiled `gcc` SIL `< 1e-11` + `100%` MC/DC structural coverage).
- `scripts/generate_do330_qual_kit.py`: Generates user-environment PSAC / TQP / TOR templates and bidirectional traceability matrix under `docs/certification/`.
- `packages/physics/bridges/opensource_ecosystem.py`: OpenVSP `.vsp3` reader/exporter, XFOIL `.pol` parser/formatter, ArduPilot/PX4 `.param`/CSV readers, Betaflight Blackbox CSV analyzer, and ParaView `.pvd` collection exporter.
- `scripts/package_unix_app.py`: Reproducible Linux `.AppDir`/`.deb`/`.tar.gz` and macOS `.app`/`.dmg` staging & CycloneDX SBOM packager.
