# Aerodynamics Lab — Original Phase 5: Native CFD and Aerodynamics

**Starting commit:** `37dae6c8d5f0dfb96ff915044a7552f3b8b033f8`  
**Previous green CI:** [`48036777807`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/48036777807) (`6/6` jobs)  
**Scope:** Original Phase 5 only — native CFD and aerodynamic solver review, conservative momentum & control-volume force-balance repair in `solve_viscous_3d_cfd`, targeted operator/conservation verification extensions, capability classification (`RETAIN / EXTEND / REPAIR / ADD / DEFER`), honest qualification & provisional-reference enforcement, and cross-module provenance checks. Frozen WP1–WP3 `1.0` contracts, frozen historical `vv_after_phase_*.json` artifacts, Phases 1–4 implementations, and Electrophysics Lab isolation are preserved unchanged; Phases 6+ are untouched.

---

## 1. Preserved Credited Work & Historical Artifacts

Preserved bit-identical under `docs/review/`:
- [`vv_after_phase_geo.json`](vv_after_phase_geo.json)
- [`vv_after_phase_operator.json`](vv_after_phase_operator.json)
- [`vv_after_phase_steady.json`](vv_after_phase_steady.json)
- [`vv_after_phase_external_flow.json`](vv_after_phase_external_flow.json)
- [`vv_after_phase_force_balance.json`](vv_after_phase_force_balance.json)
- [`vv_after_phase_6a_structural.json`](vv_after_phase_6a_structural.json)

Separate Phase 5 machine-readable evidence artifact added without altering any historical JSON:
- [`vv_phase5_force_balance.json`](vv_phase5_force_balance.json)

Credited prior CFD foundations preserved cleanly:
- Conformal winding-number cut-cell geometry & split-cell/non-manifold rejection (`conformal_volume_mesher.cpp`, `MeshStatus`)
- Overlap-weighted $p=0$ redistribution (`CUTCELL_OP` Tests A–F, RANS flux pair)
- Isolated consistent-volume preconditioning ($V_{\text{stab}}$ vs physical $V_{\text{fluid}}$)
- Closed-domain hydrostatic equilibrium (`HydrostaticClosedBox`) & 3D Navier–Stokes / Couette / Poiseuille / Sod MMS suites
- Surface quadrature & Newtonian 6-face control-volume audit (`evaluate_control_volume_force_balance`, analytical CV Tests A–F)
- `.aerorst` (`AEROCFD2`) and `.aerorans` bit-exact `2N vs N+N` restart & corruption/incompatibility rejection
- Non-bypassable 9-predicate acceptance gates (`evaluate_production_qualification`, `qualify_3grid_viscous_study`)

---

## 2. Capability Classification Matrix (`RETAIN / EXTEND / REPAIR / ADD / DEFER`)

| Capability & Source Module(s) | Phase 5 Assessment | Decision | Action / Status |
|---|---|---|---|
| **Cut-Cell 3D Viscous FVM (`viscous_3d_cfd.{hpp,cpp}`)** | Baseline `eval_cell_mom` mixed non-conservative advective forms on regular cells (`u_c (u_+ - u_-)/(dx_+ + dx_-)`), stretched non-telescoping centered $\nabla p$, ignored $\beta_f < 1$ on regular-to-cut neighbors, omitted $\mu_f (\nabla \mathbf{u}_f)^T \cdot \mathbf{S}_f$, diverged between `wall_svec`+`wall_dist` vs Section 5 `y_norm`+log-law tractions, and never consumed projected `phi_xp..phi_zm` (`defect_x = -8.32e-3 N` on Sphere $28^3$, $52.5\%$ CV discrepancy). | **REPAIR + EXTEND** | Unified conservative momentum assembly across predictor `(a)`, post-correction early-exit guard, final residual audit, and interior CV telescoping audit (`-mdot_f u_f - p_f S_f + tau_f . S_f - F_wall + rho*V*b`); aligned stretched-grid `dpdx_c` and `step (c)` `grad pp`; aligned linear face velocity interpolation in `step (b)` / continuity norms; added two-pass stateless Rhie–Chow `d_p_rc` predictor flux consistency preserving `.aerorst` bit-identity. |
| **Cut-Cell Mesher & Geometry Gate (`conformal_volume_mesher.{hpp,cpp}`)** | Winding-number closure (`max_s_err = 1.08e-19` on Sphere `28^3`), fail-closed open/split-cell rejection (`7/7` invalid meshes refused). | **RETAIN** | Unchanged; extended direct CFD open-mesh fail-closed verification in `test_mms_vv.cpp`. |
| **Newtonian CV Force Balance (`evaluate_control_volume_force_balance`)** | Analytical CV Tests A–F passing; correctly surfaced outer-CV telescoping defects prior to Phase 5 fix. | **RETAIN** | Unchanged; now agrees with interior `eval_cell_mom` sum (`F_CV_disc - F_surf - sum(R_cons)`) to machine ULP (`~1e-17..-1e-13 N`). |
| **Qualification Gates & Benchmark Suites (`verification_vv.{hpp,cpp}`, `test_mms_vv.cpp`)** | `evaluate_production_qualification` and `qualify_3grid_viscous_study` enforced 9 predicates cleanly, but `d.sphere_re100_laminar` / `rep_sphere_cd` lacked `"PROVISIONAL"` blocker enforcement, and `test_mms_vv` asserted pre-fix non-conservative Sphere error `< 10%` and Wing $C_{M_y}$ `p > 9.0`. | **EXTEND + REPAIR** | Blocked any `"PROVISIONAL"` reference tag when `require_reference_comparison=true` (`provisional_reference_unverified`); harmonized all 3 Johnson–Patel entries (`3187`, `3775`, `4098`) to `COMPARABLE_3D_STEADY_LAMINAR_SPHERE_JP1999_PROVISIONAL`; added Phase 5 telescoping, $+1000\text{ Pa}$ gauge, provisional-reference, and open-mesh CTest assertions. |
| **3D Horseshoe VLM (`live_aero_vlm_cad.{hpp,cpp}`)** | Biot–Savart horseshoe matrix, Trefftz downwash induced drag, Prandtl–Glauert compressibility scaling. | **RETAIN** | Reviewed; no defect found (potential-flow attached regime only). |
| **Unstructured Compressible RANS (`unstructured_compressible_rans.{hpp,cpp}`)** | HLLC + MUSCL + SST-2003 + LU-SGS passes uniform freestream (`M=0.25, 1.65`, `L_inf = 1.46e-11`), 1D Sod shock tube (`L1 order = 0.934`), and compressible Sphere conservation (`0.31%` mass imb); pre-existing Swept Transonic $M=0.84$ 3-grid study still fails convergence (`conv=0`, fine `cd=0`). | **RETAIN / DEFER** | Preserved untouched per Phase 5 incremental policy; Swept Transonic $M=0.84$ 3-grid RANS convergence remains explicitly flagged FAIL / open. |
| **Pro Multiphysics & Real-Gas Hypersonics (`cfd_multiphysics_pro.{hpp,cpp}`, `hypersonic_multiphase.{hpp,cpp}`)** | Screening/reduced-order CHT/SPH/S2S/FW-H/RCS/VOF and equilibrium 5-species Sutton–Graves/Fay–Riddell stagnation heating estimators. | **RETAIN / DEFER** | Honest reduced-order screening scope preserved; not claimed as full 3D reacting/DNS physics. |
| **Native Workbench Provenance (`apps/native/src/app_workbench.cpp`)** | Refuses preview custom geometry before CFD/FEA via `reject_preview_custom_geometry_for_solver`; stamps `cfd_provenance` (`source_design_rev_hash`, `expected_design_rev_hash`, `cfd_qualified`) for downstream FEA. | **RETAIN** | Verified intact through `native_cad_tests` and `engineering_mms_vv`. |
| **Python Aerodynamics Modules (`packages/physics/aerodynamics/*.py`)** | `aero_sizing_cfd.py` (3D PG-VLM + 2D Euler Rusanov FVM + OpenFOAM/SU2 exporters), `embedded_3d_cfd_fea.py`, `axial_prop.py`, `drag.py`, `viscous_3d_cfd.py`. | **RETAIN** | Verified `20/20` Python aerodynamics tests (`test_aero_sizing_cfd.py`, `test_embedded_3d_cfd_fea.py`, `test_uiuc_axial_sweeps.py`, `test_vv.py`) passing cleanly. |

---

## 3. Root-Cause Diagnosis & Conservative Momentum Repair

### 3.1 Five Baseline Telescoping Defects Reproduced (`37dae6c8`)
Reproduction on `Sphere Re=100` (`28x22x22` and `36x28x28`) against `37dae6c8` showed `defect_x = -8.32461e-3 N` (`28^3`, `eps_star_disc = 0.52531`) and `-5.36565e-3 N` (`36^3`, `eps_star_disc = 0.34220`):
1. Regular cells (`alpha_cell >= 0.9999`) used non-conservative advective differences `-u_c (u_+ - u_-)/(dx_+ + dx_-)` and ignored `beta_f < 1` at faces shared with cut cells, while summing `ext_x` instead of `cons_ext_x` without projected `phi_xp..phi_zm`.
2. Regular cells used wide centered pressure differences `(p_+ - p_-)/(dx_+ + dx_-)*V` (non-telescoping on stretched grids), mismatching cut-cell `face_p_diff + wall_mx` across regular-cut interfaces.
3. Internal open faces lacked symmetric distance-weighted `mu_f` and symmetric viscous transpose term $\mu_f (\nabla \mathbf{u}_f)^T \cdot \mathbf{S}_f$.
4. Predictor wall traction (`wall_svec` + `wall_dist` linear law) differed from Section 5 surface integration (`CellWallPatch` `y_norm` + Spalding/log-law `u_tau`).
5. Predictor `(a)` used linear-weighted face velocity without Rhie–Chow while continuity `(b)` projected Rhie–Chow `phi_saved` (`0.5` average initially -> mismatched on stretched grids, resolved via linear interpolation + two-pass stateless `d_p_rc` flux consistency) and early-exit `break` ran prior to checking post-correction conservative residual `phys_mom_norm_l2`.

### 3.2 Conservative Unification (`viscous_3d_cfd.{hpp,cpp}`)
- Added `CellWallPatch` storage (`cell_walls`) and shared `eval_cell_wall_force` helper matching Section 5 surface quadrature identically (`f_pres_wall`, `f_visc_wall`, `diag_wall_ext`).
- Unified `eval_cell_mom` to assemble $-\dot{m}_f \mathbf{u}_f - p_f \mathbf{S}_f + \boldsymbol{\tau}_f \cdot \mathbf{S}_f - \mathbf{F}_{\text{wall}} + \rho V \mathbf{b}$ across all fluid cells (regular, cut, and tangent-wall) using symmetric internal face areas $\beta_f A_f$, symmetric $\rho_f$, symmetric $\mu_f$, and full symmetric viscous stress tensor $\mu_f (\nabla \mathbf{u}_f + \nabla \mathbf{u}_f^T) \cdot \mathbf{S}_f$.
- Preserved isolated $V_{\text{stab}}$ preconditioning (`assemble_cutcell_momentum_step`), aligned stretched-grid `compute_pressure_gradients` (`else` branch) and `step (c)` `grad pp` with face-interpolated `(pf_p - pf_m)/dxc`, aligned `step (b)`/`measure_cont_stage`/`dom_div` face velocity weights `(h_nb*phi_id + h_id*phi_nb)/(h_id+h_nb)`, added two-pass stateless `d_p_rc` Rhie–Chow flux consistency inside `eval_cell_mom` (preserving `.aerorst` `2N vs N+N` bit-identity), and added post-correction convergence check before early-exit `break`.

---

## 4. Before vs. After Benchmark Evidence

### 4.1 Sphere $Re_D = 100$ (`vv_after_phase_force_balance.json` vs. `vv_phase5_force_balance.json`)

| Metric | Baseline (`37dae6c8`) | Phase 5 (`HEAD`) | Interpretation |
|---|---|---|---|
| **Telescoping defect `defect_x` (`28^3`, `36^3`, `46^3`, `58^3`)** | `-8.32e-3 N` (`28^3`), `-5.37e-3 N` (`36^3`) | `2.13e-17`, `-6.08e-17`, `1.19e-16`, `-7.72e-17 N` | Machine-precision internal face cancellation (`~10^-17 N`). |
| **3-Grid `C_D` Sequence (`28^3 -> 36^3 -> 46^3`)** | `0.9760 -> 0.9907 -> 1.015?` (`p = -0.58`, divergent) | `1.34575 -> 1.28184 -> 1.26268` (`conv = 1/1/1`, `0` clamps) | Eliminates `-5e-3..-8e-3 N` non-conservative drag loss; sequence is now strictly `monotone_convergent` (`GCI = 1.16%`). |
| **Extra-Fine `58^3` `C_D` & `defect_x`** | — | `1.23149` (`conv=1`, `783` iters, `defect_x = -7.72e-17 N`) | Continues monotone downward refinement trend (`1.346 -> 1.282 -> 1.263 -> 1.231`). |
| **Fine `46^3` Outer CV Agreement (`eps_f_star_disc`, `eps_f_star_phys`)** | `~0.25` (failed CV consistency) | **`0.0310` (`disc`), `0.0435` (`phys`)** | Both `< 0.05` on `46^3`; `28^3` coarse stops at `tol=1e-3` with `0.174/0.195`, keeping 3-grid `force_balance_consistent = false`. |
| **$+1000\text{ Pa}$ Pressure Gauge Invariance (`28^3`)** | Gauge-invariant | `surface_dcd = 5.08e-14`, `cv_disc_dcd = 3.95e-13` | Machine-precision gauge invariance preserved. |
| **Qualification Verdict (`Sphere_Laminar_Re100_JohnsonPatel1999`)** | `passed = false` | **`passed = false`** (`blocker_reason`: `force_balance_consistency_failed; asymptotic_order_out_of_theoretical_range; provisional_reference_unverified; reference_comparison_failed`) | `p_obs = 4.583` (`> 2` pre-asymptotic), `1.08` explicitly gated `PROVISIONAL` (`err = 16.91%`, no parameter tuning). |

### 4.2 Controlled Subsonic Wing `S = 0.648` (`34x22x20 -> 44x28x26 -> 56x36x34`)

| Quantity | Baseline (`37dae6c8`) | Phase 5 (`HEAD`) | Interpretation |
|---|---|---|---|
| **Lift `C_L`** | `passed = true`, `GCI = 4.075%` | **`0.35119 -> 0.35473 -> 0.35713`**, `p_obs = 1.535`, **`GCI = 1.762%`**, **`passed = true`** | `eps_f_star_disc = 0.00425`, `eps_f_star_phys = 0.01057`, `3/3` converged cleanly. |
| **Drag `C_D`** | `oscillatory`, `passed = false` | `0.09866 -> 0.09675 -> 0.08833`, `monotone_divergent` (`p = -5.87`), `passed = false` | `force_balance_consistent = true` (`0.43%`/`1.06%`), spatial drag refinement still open (`spatial_requirements_failed`). |
| **Pitching Moment `C_{My}`** | `p_obs = 9.744`, `passed = false` | `-0.01212 -> -0.00535 -> -0.00900`, `p_obs = 2.432` (`oscillatory`), `passed = false` | Non-conservative telescoping `p=9.74` spike removed; still `oscillatory` -> honestly rejected. |

### 4.3 Operator, Hydrostatic, MMS & V&V Dossier Results (`engineering_mms_vv`)
- `CUTCELL_OP`: `passed=1 [A=1 B=1 C=1 D_devL2=0.561089 F=8/8 RANS_flux=1 CutMMS_p=1.27897 SteadyNoRed_p=1.49442 SmallCellMat=1]`
- `HYDRO` (`Reg/Stretch/CutCell/Rot`): `umax = (1.174e-08, 1.015e-05, 2.479e-06)`, `buoy_err = 0.000107%`, all 4 converged in `64` iterations.
- `PHASE5_CONSERVATION_FAST`: `passed=1` (stretched cut-cell `defect < 1e-11`, `+1000 Pa` gauge `|dcd| < 1e-9`, open-mesh fail-closed refusal).
- `VV_DOSSIER`: `core=1 direct_cfd=1 all=0 [tmr=1 tm4074=1(monotone_convergent) onera=0(unconverged_iter_monotone_divergent) nafems=1] ns_mms=2.032 sod=0.934 gci_tm4074=1.76% onera_cd=0.000 onera_gci=nan% restart_v=1 restart_r=1 neg=1`

---

## 5. Verification Ledger (Observed Run Results)

1. **`packages/engineering-core/build` Release CTest:** **`16/16` passed (`100%`, `466.92 sec`)** including `engineering_mms_vv` (`444.89 sec`), `engineering_arbitrary_3d_solvers`, `engineering_poly_hypersonic`, `engineering_g04_g30_solvers`, `engineering_document`, `engineering_release_assert_guard`.
2. **`apps/native/build` Release CTest:** **`17/17` passed (`100%`, `698.94 sec`)** including `native_cad_tests` (`169.99 sec`) and `engineering_mms_vv` (`507.07 sec`).
3. **Native Desktop GUI Smoke Modes (`--smoke-test --no-python`):** **`4/4` exited `0`** (`default`, `--viscous-cfd`, `--nonlinear-fea`, `--cfd-fea-demo`).
4. **Full Host Python Test Suite (`python -m pytest -v --tb=short`):** **`1522 passed, 27 skipped` (`exit 0`, `2085.71s`)**; targeted aero check `20/20` (`test_aero_sizing_cfd.py`, `test_embedded_3d_cfd_fea.py`, `test_uiuc_axial_sweeps.py`, `test_vv.py`).
5. **Locked `.local/cad-venv` CAD & Worker Suites (Host RAM observed: `2028.1 / 15865.6 MiB` free):**
   - Core CAD & project-assets (`--ignore=tests/cad/test_reusable_worker.py --ignore=tests/cad/test_worker_resources.py`): **`41 passed` (`exit 0`)**.
   - Worker lifecycle suite (`test_reusable_worker.py`, `test_worker_resources.py`, `test_worker_admission.py`, `test_worker_record_locking.py`, `test_worker_retirement.py`): **`21 passed`**, **`12 failed` due to `resource_admission_refused: insufficient_memory_headroom`** on the `9` live-engine tests in `test_reusable_worker.py` and `3` live-engine tests in `test_worker_resources.py` (guardrails preserved intact; verified on CI runners with standard headroom).
6. **Governance & Contract Checks (`5/5` exited `0`):** `check_master_plan.py --check`, `reconcile_registry.py --check`, `export_contracts.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`.

---

## 6. Open Physical & Spatial Qualification Limitations (Honestly Preserved)
- `Sphere_Laminar_Re100_JohnsonPatel1999`: `passed = false` (`p_obs = 4.583` pre-asymptotic, `28^3` coarse CV diff `0.174/0.195`, provisional unverified `1.08` reference).
- `Subsonic_Wing_Controlled_CD` & `_CMy`: `passed = false` (`monotone_divergent` & `oscillatory`).
- `Subsonic_Wing_CutCell_TrueRef_Stretched`: `FAIL` (`monotone_divergent`, coarse stretched `y+mean = 191.356`).
- `NASA_TMR_NACA0012_Re6e6_Alpha10_AR3`: `INCOMPATIBLE_REFERENCE` (AR=3 3D cut-cell cannot validate against 2D infinite-span CFL3D `1.0778`).
- `Swept_Transonic_Mach084_3Grid_GCI`: `FAIL` (`conv = 0`, fine `cd = 0`, `mom_imb = nan%` in `unstructured_compressible_rans`).
- Zero sealed external wind-tunnel or flight datasets have physical acceptance (`0/20` campaigns in `data/registry.json`).
