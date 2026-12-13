# Aerodynamics Lab — Original Phase 6: Structural Mechanics, Materials and Thermal Physics

**Starting commit:** `c8bf75970d31b26fc87265d2c6d15eb2378e8947`  
**Previous green CI:** [`48076244386`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/48076244386) (`6/6` jobs)  
**Scope:** Original Phase 6 only — targeted repairs, extensions, constitutive integrity, and analytical/negative verification across structural mechanics, materials provenance, thermoelasticity, solid heat transfer, J2 plasticity, composite laminate theory, buckling, creep, fatigue, and structural dynamics. Preserves frozen WP1–WP3 `1.0` contracts, frozen historical `vv_after_phase_*.json` evidence (`vv_after_phase_6a_structural.json` bit-identical), Phases 1–5 software baselines, and Electrophysics Lab isolation unchanged.

---

## 1. Preserved Credited Work & Historical Evidence

Preserved bit-identical under `docs/review/`:
- [`vv_after_phase_6a_structural.json`](vv_after_phase_6a_structural.json) (and all earlier [`vv_after_phase_geo.json`](vv_after_phase_geo.json) .. [`vv_after_phase_force_balance.json`](vv_after_phase_force_balance.json), [`vv_phase5_force_balance.json`](vv_phase5_force_balance.json))

Credited Phase 6A foundations preserved intact:
- Signed Gauss Jacobian validation & 6-mode rigid-body-motion (RBM) checks
- CSR skyline $L D L^T$ solver with Phase 4 solver failure propagation and true-residual verification
- Linear-elastic equilibrium, reaction force/moment recovery, stress invariants, and strain energy
- Conservative CFD-to-FEA conformal load transfer (`conformal_volume_mesher.cpp`)
- Analytical axial bar, distorted-element affine patch test, gravity/heterogeneous verification, cantilever & Mindlin plate refinement benchmarks, and 14 structural negative tests
- Earlier guards against fabricated composite ILSS/failure factors and unsupported creep outputs

Separate Phase 6 machine-readable numerical evidence added without altering any historical JSON:
- [`vv_phase6_structural_thermal.json`](vv_phase6_structural_thermal.json)

Phase 5 minor transcription correction applied (without touching committed `vv_phase5_force_balance.json`):
- Updated `PHASE_5_NATIVE_CFD_AERODYNAMICS_REPORT.md` and `GPT_6_2_INDEPENDENT_REVIEW_DOSSIER.md` §16 Sphere `58^3` row from `1.23149`, `783 iters`, `-7.72e-17 N` to `1.23159`, `761 iters`, `5.55e-17 N` to match committed [`vv_phase5_force_balance.json`](vv_phase5_force_balance.json).

---

## 2. Capability Classification (`RETAIN / EXTEND / REPAIR / ADD / DEFER`)

| Subsystem / File | Classification | Summary of Decision |
|---|---|---|
| H8 / C3D10 / CQUAD8 linear elasticity, Jacobian/RBM checks, 14 negative tests, adjoint sensitivities | **RETAIN** | Verified in `vv_after_phase_6a_structural.json`; preserved unchanged |
| Material catalog & provenance (`data/components/materials.json`, `packages/physics/structures/materials.py`, `thermal_physics.hpp/.cpp`) | **EXTEND / ADD** | Added schema `version = "1.0"`, `poisson_ratio`, thermal conductivity $k$, specific heat $c_p$, CTE $\alpha$ tagged `"UNVERIFIED_ESTIMATE"`, fail-closed temperature-bound & missing-property validators, C++ `lookup_structural_material` / `validate_structural_material` |
| Thermoelasticity (`nonlinear_fea.hpp/.cpp`, `conformal_volume_mesher.hpp`, `fea_enterprise_pro.cpp`) | **REPAIR** | Replaced `abs(thermal_delta_c) > 1.0` X-only hack (`alpha = 2.3e-5 / 4e-6`) with isotropic $\boldsymbol{\varepsilon}_{\text{th}}=\alpha(T-T_{\text{ref}})\mathbf{I}$, TL $\mathbf{F}^\theta=(1+\alpha\Delta T)\mathbf{I}$, CLT effective $\boldsymbol{\alpha}_{\text{eff}}$, consistent Gauss-point $\mathbf{B}^T\mathbf{D}\boldsymbol{\varepsilon}_{\text{th}}$ loads, and elastic stress recovery $\boldsymbol{\sigma}=\mathbf{D}(\boldsymbol{\varepsilon}-\boldsymbol{\varepsilon}_{\text{th}})$; fail closed when `thermal_delta_c != 0` lacks explicit/material CTE |
| Nonlinear J2 plasticity state lifecycle (`nonlinear_fea.hpp/.cpp`) | **REPAIR** | Replaced broken single-step `std::max(he.eq_p, d_ep)` and hardening-modulus clamps with committed vs trial Gauss-point $\boldsymbol{\varepsilon}_p, \kappa, \psi_p$, associated radial return ($\Delta\kappa \ge 0, H \ge 0$), elastic-unloading deadband `1e-8 * max(1, sigma_y)`, exact $\mathbb{C}^{\text{ep}}$, full step rollback on failure |
| Solid heat transfer & energy conservation (`thermal_physics.hpp/.cpp`) | **ADD** | Implemented 1D steady/transient $k(T)$ + Robin + Kelvin-$T^4$ radiation (Crank–Nicolson with exact heat-balance reporting), C3D8 conformal 3D conduction, and fail-closed negative input validation |
| Composite laminate theory & screening disclosure (`thermal_physics.cpp`, `nonlinear_composites_fea.py`) | **EXTEND / REPAIR** | Implemented exact CLT $[A,B,D]$ and thermal resultants $[\mathbf{N}^{\text{th}},\mathbf{M}^{\text{th}}]$ (`interlaminar_shear_available=false`); set `nonlinear_composites_fea.py` default `thermal_delta_c=0.0` with explicit `ANALYTICAL_REDUCED_ORDER_SCREENING` & `UNVERIFIED_ESTIMATE_SCREENING_MULTIPLIER_1_38X` flags |
| Structural buckling, creep, and fatigue (`fea_enterprise_pro.cpp`, `solver_upgrades_g04_g30.hpp/.cpp`) | **REPAIR** | Removed zero-stress `max(0.1, vm_mpa)` Norton creep floor and unloaded `0,0,0` fake buckling; replaced `(vm/E)*18*K` heuristic & `0.05` clamp with 8-GP 3D $K_G$ + generalized symmetric Jacobi subspace solver preserving negative eigenvalues; added fail-closed S-N Rainflow `evaluate_rainflow_fatigue_with_sn` |
| Modal & SDOF dynamics (`fea_enterprise_pro.cpp`, `thermal_physics.cpp`) | **REPAIR / ADD** | Replaced `sqrt(max(1.0, lam))` masking in `solve_craig_bampton_cms_3d` with explicit $\lambda \le 0$ / nonfinite failure; added verified SDOF Newmark ($\gamma=0.5, \beta=0.25$) integrator |
| Native callers (`engineering_suites_ui.cpp`, `app_workbench.cpp`) | **REPAIR** | Fixed `engineering_suites_ui.cpp` bug passing `load_peak_n` (`N`) as `ei_nm2` (`N·m^2`) to Euler buckling; wired `app_workbench.cpp` nonlinear & conformal FEA runs to explicit catalog materials (`alu_6061_t6` / `cfrp_quasi_iso`) |
| Large-strain finite-plasticity, 3D delamination/VCCT, physical coupon calibration | **DEFER** | Documented open boundaries; requires dedicated experimental coupon/structural data (`P0A-012`, `P0C-017`, `P0D-027`) and later multiphysics phases |

---

## 3. Baseline Defects Reproduced (Before Edits at `c8bf7597`)

Using a standalone baseline harness prior to code modifications:

| Case | Baseline Output (`c8bf7597`) | Expected / Root Cause |
|---|---|---|
| `FreeExp_50K` ($L=1\text{ m}, E=70\text{ GPa}, \alpha=23\times 10^{-6}\text{ K}^{-1}, \Delta T=50\text{ K}$) | `disp_mm=0.898221`, fake `peak_vm_mpa=89.723422`, `term=NOT_RUN` | X-only `fx` thermal loading omitted Y/Z thermal strain (`1.15 mm` expected along X, `0 MPa` stress) |
| `FreeExp_0.5K` ($\Delta T=0.5\text{ K}$) | `disp_mm=0.0` | Discarded by hardcoded `std::abs(cfg.thermal_delta_c) > 1.0` |
| `UniaxialRestrained_50K` ($\varepsilon_{xx}=0$, free $y,z$) | `peak_vm_mpa=105.331588 MPa` | Expected `80.5 MPa` ($\lvert -E\alpha\Delta T\rvert$); incorrect due to uniaxial load & unsubtracted thermal strain |
| `Fixed3D_50K` (all 3 axes restrained) | `peak_vm_mpa=0.0 MPa` | Zero displacement gave zero $\mathbf{B}\mathbf{d}$ while $\boldsymbol{\sigma}$ failed to subtract $\boldsymbol{\varepsilon}_{\text{th}}$ |
| `J2_H0` ($\sigma_{y0}=100\text{ MPa}, H=0$ past limit) | Fake `1555.653848 MPa` | Non-incremental `std::max` state + clamped hardening returned unbounded stress beyond elastic–perfectly-plastic limit |
| `MULTISTEP_ZERO` (`0,0,0` external load/temp) | `step2_creep_pct=3.431498e-08`, `step4_buckle_lf=38888.888889` | Hardcoded `std::max(0.1, vm_mpa)` stress floor created creep at zero stress; unloaded buckling returned arbitrary factor |
| `engineering_suites_ui.cpp` | Passed `load_peak_n` (`N`) as `ei_nm2` (`N·m^2`) | Argument mix-up in native UI Euler buckling helper |
| `nonlinear_composites_fea.py` | Default `thermal_delta_c = -155.0` | Assumed cure delta applied silently on default calls |

---

## 4. Implemented Formulations

1. **Thermoelasticity:**
   - Small strain: $\boldsymbol{\varepsilon}_{\text{th}} = \alpha (T - T_{\text{ref}}) \mathbf{I}$, $\boldsymbol{\varepsilon}_{\text{el}} = \boldsymbol{\varepsilon} - \boldsymbol{\varepsilon}_{\text{th}}$, $\boldsymbol{\sigma} = \mathbf{D}\boldsymbol{\varepsilon}_{\text{el}}$, equivalent nodal load $\mathbf{f}_{\text{th},e} = \int_{\Omega_e} \mathbf{B}^T \mathbf{D}\boldsymbol{\varepsilon}_{\text{th}}\,dV$.
   - Total Lagrangian finite-strain thermoelasticity: multiplicative thermal deformation $\mathbf{F}^\theta = (1+\alpha\Delta T)\mathbf{I}$ producing zero stress under free isotropic expansion and consistent tangent stiffness.
   - Conformal 3D mesh (`solve_fea_on_conformal_mesh_ext`) subtracts element/global $\boldsymbol{\varepsilon}_{\text{th}}$ during both load assembly and Gauss/element stress recovery.
2. **Solid Heat Transfer & Sensible Energy Balance:**
   - $\rho c_p \frac{\partial T}{\partial t} = \nabla \cdot (k(T)\nabla T) + Q_v$, Fourier flux $\mathbf{q} = -k\nabla T$, Robin convection $\mathbf{q}\cdot\mathbf{n} = h(T_s - T_\infty)$, and Kelvin radiation $q_{\text{rad}} = \varepsilon\sigma_{\text{SB}}(T_s^4 - T_{\text{sur}}^4)$ ($T_s, T_{\text{sur}} > 0\text{ K}$ enforced).
   - 1D transient Crank–Nicolson integrator reports $\Delta U_{\text{stored}}$, integrated boundary flux, source integral, and absolute energy-balance residual; conformal 3D steady conduction uses C3D8 hexahedra + `solve_spd_skyline_ldlt_csr`.
3. **Associated Small-Strain J2 Plasticity:**
   - Additive split $\boldsymbol{\varepsilon} = \boldsymbol{\varepsilon}_{\text{el}} + \boldsymbol{\varepsilon}_p$, Huber–von Mises equivalent stress $\sigma_{\text{eq}} = \sqrt{\tfrac{3}{2}\mathbf{s}:\mathbf{s}}$, yield function $f = \sigma_{\text{eq}} - (\sigma_{y0} + H\kappa)$ with $H \ge 0$.
   - Trial/committed Gauss-point state (`gp_eps_p_comm/_trial`, `gp_eq_p_comm/_trial`, `gp_diss_comm/_trial`); radial return $\Delta\kappa = \max[0, f_{\text{trial}}/(3G+H)]$, exact algorithmic tangent $\mathbb{C}^{\text{ep}}$, `1e-8 * max(1, sigma_y)` elastic-unloading deadband, commit only upon step convergence, and full rollback on failed Newton/load steps.
4. **Classical Laminate Theory, Buckling, Creep, Fatigue & Dynamics:**
   - CLT computes $A_{ij} = \sum_k \bar{Q}_{ij}^{(k)}(z_k - z_{k-1})$, $B_{ij} = \tfrac{1}{2}\sum_k \bar{Q}_{ij}^{(k)}(z_k^2 - z_{k-1}^2)$, $D_{ij} = \tfrac{1}{3}\sum_k \bar{Q}_{ij}^{(k)}(z_k^3 - z_{k-1}^3)$ and $\mathbf{N}^{\text{th}},\mathbf{M}^{\text{th}}$ with `interlaminar_shear_available = false`.
   - `solve_multistep_nonlinear_fea` assembles exact 8-Gauss-point 3D geometric stiffness $\mathbf{K}_G$ (`compute_h8_geom_stiffness`) and solves the projected generalized symmetric eigenproblem via Jacobi rotation (`solve_dense_sym_jacobi_checked`), separating positive compressive load factors from negative tensile eigenvalues without scalar clamping.
   - Norton creep integrates $\Delta\varepsilon_{\text{eq,cr}} = A \sigma_{\text{eq}}^n \Delta t$ strictly with zero stress floor (`0 -> 0`).
   - Rainflow fatigue splits explicit S-N inputs (`evaluate_rainflow_fatigue_with_sn`, failing closed when S-N parameters are missing) from the legacy Basquin helper tagged `UNVERIFIED_ESTIMATE_BENCHMARK_BASQUIN_920MPa_-0.095`.
   - SDOF dynamics uses average-acceleration Newmark ($\gamma=0.5, \beta=0.25$); `solve_craig_bampton_cms_3d` fails closed when $\lambda \le 0$ or nonfinite.

---

## 5. Verification Results (Observed From [`vv_phase6_structural_thermal.json`](vv_phase6_structural_thermal.json))

### 5.1 Thermoelasticity (Fixtures A–E + Conformal + Negative)
- **Fixture A (Free expansion $1\text{ m}, E=70\text{ GPa}, \alpha=23\times 10^{-6}\text{ K}^{-1}, \Delta T=50\text{ K}$):** `fixture_A_free_disp_x_mm = 1.15`, `fixture_A_free_vm_mpa = 3.09796e-11`, `fixture_A_conformal_disp_x_mm = 1.15` (`ok=true`)
- **Fixture B (Uniaxial restrained $\varepsilon_{xx}=0$, free $y,z$, expected $-80.5\text{ MPa}$):** `fixture_B_sigma_xx_mpa = -80.5463` (`ok=true`)
- **Fixture B2 (3D fixed $\varepsilon=0$, $\nu=0.33$, small-strain analytical reference $-3K\alpha\Delta T \approx -236.765\text{ MPa}$):** computed Total Lagrangian `fixture_B2_sigma_xx_mpa = -236.901` (`ok=true`)
- **Fixture C (Small $\Delta T = 0.5\text{ K}$):** `fixture_C_disp_x_mm = 0.0115` (`ok=true`)
- **Fixture D (Cooling $\Delta T = -50\text{ K}$):** `fixture_D_disp_x_mm = -1.15` (`ok=true`)
- **Fixture E (Distinct synthetic material expansion):** `fixture_E_disp_x_mm = 0.825819` (`ok=true`)
- **Negative (Missing CTE with $\Delta T \ne 0$):** `missing_cte_rejected_ok = true`

### 5.2 Heat Transfer & Energy Balance
- **1D Steady Slab:** `steady_1d_slab_ok = true`, `steady_flux_err_w_m2 = 0`
- **Temperature-dependent $k(T)$ + Robin convection:** `temp_dependent_robin_ok = true`, `robin_balance_err_w_m2 = 0`
- **Stefan–Boltzmann Kelvin $T^4$ radiation:** `radiation_kelvin_ok = true`, `rad_balance_err_w_m2 = 9.82254e-10`
- **Transient Lumped Cooling:** `lumped_cooling_ok = true`, `lumped_rel_err_pct = 0.000632466`, `lumped_energy_err_j_m2 = 5.82077e-10`
- **Insulated Uniform Volumetric Heating:** `insulated_heating_ok = true`, `insulated_err_k = 9.09495e-13`
- **Conformal C3D8 3D Steady Conduction:** `conformal_3d_ok = true`, `conformal_3d_max_temp_err_k = 1.7053e-13`
- **Negative Tests ($T \le 0\text{ K}$, $k \le 0$, $c_p \le 0$, nonfinite $Q_v$, nonpositive $h$):** `negative_tests_ok = true`

### 5.3 J2 Plasticity & History State Integrity
- **Elastic loading below yield:** `elastic_below_yield_ok = true`
- **Monotonic isotropic hardening ($E_t = EH/(E+H)$) & yield consistency:** `hardening_tangent_and_consistency_ok = true`, `yield_consistency_err_mpa = 7.45058e-14 MPa`
- **Load–unload–reload hysteresis:** `load_unload_reload_hysteresis_ok = true`, `unload_permanent_disp_mm = 2.85712 mm`, `plastic_dissipation_j = 18857 J`
- **Perfect plasticity ($H=0$) & rejected-step rollback:** `perfect_plasticity_and_rollback_ok = true`

### 5.4 Composites, Buckling, Creep, Fatigue & Dynamics
- **Symmetric CLT:** `clt_symmetric_and_ilss_ok = true`, `clt_b_norm = 8.18733e-12` (`interlaminar_shear_available=false`)
- **Euler Buckling & Multistep 3D $K_G$:** `buckling_euler_and_multistep_ok = true`, `buckling_euler_rel_err_pct = 0.000650112%`, `multistep_zero_creep_pct = 0`, `multistep_nom_buckle_lf = 1126.86`
- **Fail-closed S-N Fatigue:** `fatigue_missing_sn_refused_ok = true`
- **SDOF Newmark & CMS Dynamics:** `sdof_and_cms_dynamics_ok = true`, `sdof_energy_rel_err = 2.26034e-12`
- **Material Provenance & Temperature Limits:** `material_provenance_temp_bounds_ok = true`

---

## 6. Changed Files

- Added: `packages/engineering-core/include/lab/thermal_physics.hpp`, `packages/engineering-core/src/thermal_physics.cpp`, `docs/review/vv_phase6_structural_thermal.json`, `docs/review/PHASE_6_STRUCTURAL_MATERIALS_THERMAL_REPORT.md`, `tests/unit/test_phase6_structural_thermal.py`
- Modified C++/CMake/VV: `packages/engineering-core/CMakeLists.txt`, `packages/engineering-core/include/lab/{nonlinear_fea,fea_enterprise_pro,conformal_volume_mesher,solver_upgrades_g04_g30,verification_vv}.hpp`, `packages/engineering-core/src/{nonlinear_fea,fea_enterprise_pro,solver_upgrades_g04_g30,verification_vv}.cpp`, `packages/engineering-core/tests/test_mms_vv.cpp`
- Modified Native Callers: `apps/native/src/{app_workbench,engineering_suites_ui}.cpp`
- Modified Python/Data/Governance: `data/components/materials.json`, `packages/physics/structures/{materials,nonlinear_composites_fea}.py`, `data/registry.json`, `docs/CAPABILITY_MATRIX.md`, `docs/review/{PHASE_1_BASELINE_CLOSEOUT,PHASE_5_NATIVE_CFD_AERODYNAMICS_REPORT,GPT_6_2_INDEPENDENT_REVIEW_DOSSIER}.md`

---

## 7. Full Verification Ledger (Observed Results on Local `win32`)

1. **`packages/engineering-core/build` Release CTest:** **`16/16 passed` (`100%`, `491.37 sec`)**, including `engineering_mms_vv` (`474.67 sec`), `engineering_amr_sparse`, `engineering_g04_g30_solvers`, `engineering_arbitrary_3d_solvers`, `engineering_cpp_core_pro`, `engineering_release_assert_guard`.
2. **`apps/native/build` Release CTest:** **`17/17 passed` (`100%`, `580.89 sec`)**, including `native_cad_tests` (`123.21 sec`) and `engineering_mms_vv` (`439.68 sec`).
3. **Native GUI Smoke Modes (`AerodynamicsLab.exe --smoke-test --no-python`):** **`4/4` exited `0`** (`default`, `--viscous-cfd`, `--nonlinear-fea`, `--cfd-fea-demo`).
4. **Python Regressions (`python -m pytest`):**
   - Targeted Phase 6 + structural + material suite: **`75 passed in 10.63s` (`exit 0`)**.
   - Full host `python -m pytest -v --tb=short` (run prior to final `reconcile_registry.py`): **`1522 passed, 27 skipped, 2 failed` (`2362.80s`)**, where the only `2` failures were expected `data/registry.json` hash drift on `test_cli_register_protocol_and_reconcile_registry` and `test_complete_source_registry_matches_current_artifacts_and_catalogs` caused by extending `data/components/materials.json`. After running `scripts/reconcile_registry.py` and `scripts/generate_capability_matrix.py`, re-running those two tests passed **`8 passed in 2.87s` (`exit 0`)**; see also final CI full-suite run on `HEAD`.
5. **Locked `.local/cad-venv` CAD & Worker Suites (Host RAM observed: `2427.1 / 15865.6 MiB` free):**
   - `tests/cad tests/integration/test_project_assets.py`: **`43 passed, 12 failed` (`78.19s`)**; all `12` failures (`9` `test_reusable_worker.py` + `3` `test_worker_resources.py`) failed strictly on `RuntimeError: CAD worker failed to start: resource_admission_refused: insufficient_memory_headroom` without weakening resource guards.
   - Worker admission/locking/retirement suite: **`21 passed, 12 failed` (`15.80s`)** (all `11` admission + `6` record-locking + `2` retirement + `2` non-engine resource tests passed; same `12` live-engine spawns refused for low host RAM headroom).
6. **Governance & Contract Checks (`5/5` exited `0`):** `export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`.

---

## 8. Remaining Scientific Limitations & Acceptance Status

- **Software Acceptance Status:** Original Phase 6 (`Structural Mechanics, Materials and Thermal Physics`) is **`SOFTWARE_VERIFIED`** within its declared linear/small-strain/thermomechanical/CLT/eigenbuckling/SDOF software scope.
- **Open Physical & Modeling Limitations (Honest Disclosure):**
  - Full-integration H8 cantilever ($L/h=20$) retains documented shear locking (`52.9035% -> 23.0062% -> 11.2245%` vs Timoshenko).
  - J2 plasticity and thermoelasticity operate under small-strain radial return (not large-strain logarithmic/multiplicative crystal or finite-strain $J_2$ flow); creep is scalar secondary Norton without full tensorial creep-relaxation coupling; fatigue requires user-supplied S-N constants; CLT remains 2D without 3D transverse ILSS or calibrated progressive delamination.
  - All materials in `data/components/materials.json` / `lookup_structural_material` carry `"UNVERIFIED_ESTIMATE"` synthetic/typical property provenance.
  - Independent physical validation against sealed structural coupon/test campaigns (`P0A-012`, `P0C-017`, `P0D-027`, `0/20` registry campaigns) remains **UNVALIDATED**.
