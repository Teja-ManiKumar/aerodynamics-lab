# Aerodynamics Lab — Independent Technical Review Dossier (GPT-6.2 Handoff)

**Project owner:** Teja-ManiKumar  
**Repository:** <https://github.com/Teja-ManiKumar/aerodynamics-lab>  
**License:** Elastic License 2.0 (ELv2) (`LICENSE`, `NOTICE`)  
**Primary platform:** Standalone offline native desktop (`apps/native/build/AerodynamicsLab.exe`, C++20 + OpenGL 3.3 Core + Dear ImGui + `lab_core`, `--no-python`-capable)  
**Baseline commit:** `504b25b443fae4c6ffe4fad68b1d80339a9ddb2a`  
**Next Phase baseline commit:** `0e557ffba9c7f27f7e0a8bd896fcaf2bd7c654d1` (Native CFD Numerical Correctness and Qualification)  

---

## 1. Executive Summary of Engineering Repairs Completed

This handoff documents all software, numerical, CAD/FEA/CFD, UI threading, test-harness, and documentation/licensing repairs implemented and verified against the `504b25b` baseline. No synthetic data, hardcoded validation percentages, relaxed assertions, or suppressed solver diagnostics were introduced; instead, every modified solver now surfaces genuine residual, stability, element-quality, and boundary-condition diagnostics fail-closed.

### 1.1 Release-Mode Assertion Protection (`-DNDEBUG`)
- Added [`packages/engineering-core/include/lab/test_assert.hpp`](../../packages/engineering-core/include/lab/test_assert.hpp) defining `LAB_CHECK` / `LAB_CHECK_MSG`, which never compile out under `-DNDEBUG`.
- Added intentional-failure guard test [`packages/engineering-core/tests/test_release_assert_guard.cpp`](../../packages/engineering-core/tests/test_release_assert_guard.cpp) registered in [`packages/engineering-core/CMakeLists.txt`](../../packages/engineering-core/CMakeLists.txt) as `engineering_release_assert_guard` (`WILL_FAIL TRUE`).
- Replaced `<cassert>` / `assert(...)` (and removed `#undef NDEBUG`) in [`apps/native/tests/native_cad_tests.cpp`](../../apps/native/tests/native_cad_tests.cpp), [`test_enterprise_nx_pro.cpp`](../../packages/engineering-core/tests/test_enterprise_nx_pro.cpp), [`test_arbitrary_3d_solvers.cpp`](../../packages/engineering-core/tests/test_arbitrary_3d_solvers.cpp), [`test_enterprise_tier1_suite.cpp`](../../packages/engineering-core/tests/test_enterprise_tier1_suite.cpp), and [`test_mms_vv.cpp`](../../packages/engineering-core/tests/test_mms_vv.cpp).

### 1.2 Verification & Validation (`verification_vv.hpp` / `.cpp`)
- Removed forced-positive clamping (`std::max(1.05, ratio)`, `std::clamp(..., 0.5, 4.0)`, fallback `2.0`) in Richardson extrapolation. Added [`lab::assess_richardson_order`](../../packages/engineering-core/include/lab/verification_vv.hpp) returning raw unclamped `observed_order_p` and explicit regime classification (`"monotone_convergent"`, `"oscillatory"`, `"monotone_divergent"`, `"indeterminate_zero_diff"`, `"invalid_input"`).
- Non-monotone and divergent GCI triplets no longer manufacture bounded `extrapolated_value` or `gci_fine_pct` (they emit `NaN` in C++ and `null` in JSON and mark `monotone_convergent = false`, `solver_gci_valid = false`, `passed = false`).
- Renamed `"NASA_TMR_Flat_Plate_Turbulent_Cf"` honestly to `"Analytical_Schultz_Grunow_Flat_Plate_Quadrature"` because it evaluates a 1D midpoint quadrature of the Schultz-Grunow boundary-layer correlation rather than a 3D RANS grid study.
- Unit tests for convergent, oscillatory, divergent (negative order), and zero-difference sequences added in [`test_mms_vv.cpp`](../../packages/engineering-core/tests/test_mms_vv.cpp).

### 1.3 Sparse Linear Solvers (`units_and_sparse.hpp` / `.cpp`)
- Added `nonfinite_detected` and `termination_reason` to sparse solver diagnostics and finite-input/matrix/residual checks in `solve_cg_amg` and `solve_bicgstab`.

### 1.4 Unstructured Compressible HLLC + SST RANS (`unstructured_compressible_rans.hpp` / `.cpp`)
- **Fixed physical & numerical bugs:**
  1. `grad_prim` previously used `q_inf` on Wall/Outlet/Symmetry boundary faces (`neighbor < 0`); repaired to enforce no-slip velocity (`u=v=w=0`) on `Wall`, symmetry reflection on `Symmetry`, and zero-gradient on `Outlet`.
  2. `generate_curved_prism_bl_mesh` previously tagged the outer prism BL shell (`l + 1 == n_layers`) as `PolyPatchType::Outlet`, blocking freestream characteristic inflow; corrected to `PolyPatchType::Inlet` (characteristic Riemann farfield).
  3. `generate_anisotropic_feature_cfd_mesh` snapped boundary vertices onto sharp ridges without updating face centroids, area-normals, or cell volumes (violating GCL); recomputed face centroids/normals (preserving `owner -> neighbor` sign) and divergence cell volumes.
  4. `van_leer_limiter` previously evaluated `(2r)/(1+r)` up to `2.0` on centroid-to-face delta `dL`, extrapolating past the face; replaced with smooth TVD-bounded Van Albada limiting in `[0, 1]`.
  5. LU-SGS sweeps now use neighbor cell spectral radius consistently for diagonal dominance.
- **Honest convergence & diagnostics:**
  - Fixed dimensionally inconsistent `energy_residual` normalization using total enthalpy flux `(gamma / (gamma - 1)) * p_inf * u_mag * mean_face_area` and initial residual `r_en_init`.
  - Decoupled `valid` (clean finite completion without user cancel) from `converged` (requires `mass_residual <= 0.15`, `energy_residual <= 0.25`, no cancel, no nonfinite values). Added `clamp_activations`, `nonfinite_detected`, `iters_completed`, `termination_reason`, and input validity checks.
  - Confirmed real convergence in [`test_enterprise_tier1_suite.cpp`](../../packages/engineering-core/tests/test_enterprise_tier1_suite.cpp) (`40` iters) and [`test_top_grade_suite.cpp`](../../packages/engineering-core/tests/test_top_grade_suite.cpp) (`120` iters for reacting combustion transient, updated from the previously un-converged `24`-iter cap), and honest `valid = 1, converged = 0, reason = ITERATION_LIMIT` on the `20`-iter callback test in [`test_cpp_core_pro.cpp`](../../packages/engineering-core/tests/test_cpp_core_pro.cpp).

### 1.5 Viscous 3D Cartesian SIMPLE CFD (`viscous_3d_cfd.hpp` / `.cpp`)
- Added `raw_mass_imbalance_pct` computed using uncorrected `i = 1` outlet velocity alongside `outlet_flux_correction_applied`, `clamp_activations`, `nonfinite_detected`, `termination_reason`, and explicit `warnings`.
- Tightened `converged` gate from `0.25` to `< 0.08` continuity & momentum residuals with finite checks.
- Removed the discontinuous `comp_factor` switch at `mach_inf == 0.85` (now continuous across subsonic/transonic) and added an explicit warning whenever `mach_inf > 0.30` that empirical compressibility / wave-drag scaling is active on top of the incompressible SIMPLE solver.
- Closed cylinder end caps in `build_verification_cylinder_mesh`.

### 1.6 Structural FEA & Conformal/BDF Solvers (`nonlinear_fea.hpp/.cpp`, `fea_enterprise_pro.hpp/.cpp`)
- Removed silent `std::abs(detJ)` masking in `hex_b_matrix`; `solve_nonlinear_fea_and_composites` now checks signed Jacobians across all hex elements and fails closed (`INVERTED_OR_DEGENERATE_ELEMENT`) if `inverted_elements > 0` or `min_jacobian <= 0.0`.
- Removed `std::max(5.0, cfg.aero_lift_n)` (supports `0.0 N` and signed loads accurately), made root `Y=mid` BC explicit (`enforce_default_root_y_mid_bc`, `used_default_root_fixture`, `fixed_node_indices`), checked explicit bird-strike dynamics for nonfinite aborts, and counted `clamp_activations`.
- `solve_fea_on_conformal_mesh` now fails closed (`UNMATCHED_OR_UNDERCONSTRAINED_BC_FACE_IDS`) if caller-supplied `fixed_face_ids` resolves `< 3` fixed nodes rather than silently substituting a `min_x` cantilever; default cantilever fallback only runs when `fixed_face_ids` is empty and sets `used_default_cantilever_bc = true` plus a warning.
- `solve_external_fea_deck` now fails closed (`UNCONSTRAINED_RIGID_BODY`) when `fixed_dofs == 0` and flags small-strain Norton creep `> 10%` with an explicit validity warning.

### 1.7 Native Workbench Async Threading, Cancel Safety & Honest UI (`apps/native/src/`)
- Moved `run_viscous_3d_cfd_cpp`, `run_nonlinear_fea_cpp`, and `run_conformal_3d_arbitrary_solve_cpp` off the OpenGL/ImGui thread onto `native_solver_thread_` with mutex-staged `PendingNativeSolve` & progress updates polled per frame in `render_ui_and_scene`; added `wait_for_native_solver()` for headless `--smoke-test` determinism and clean thread join on `shutdown()` / destructor.
- Canceled or superseded (`design_rev_hash` mismatch) conformal solves no longer publish `has_field = true` or overwrite cached results.
- Replaced misleading `"ACTIVE"` status for unconverged CFD in [`engineering_suites_ui.cpp`](../../apps/native/src/engineering_suites_ui.cpp) with `"NOT CONVERGED (<termination_reason>)"`.
- Removed blocking synchronous V&V/AMR/Adjoint/Fuzz/HIL/Sobol execution on V&V tab open; V&V now runs asynchronously on explicit button press.
- Wired `rebuild_isosurface_and_vectors` in [`pro_panels_ui.cpp`](../../apps/native/src/pro_panels_ui.cpp) to sample solved volumetric CFD velocities (`viscous_res.field_u/v/w` or `last_unstruct_rans.cell_vel_m_s`) when present instead of always drawing freestream-tangent vectors.
- Updated `README.md` (`"An open-source"` -> `"An Elastic License 2.0 (ELv2)"`), fixed stale `god88844-hub` community hub URL in [`viewport_post_and_sharing.cpp`](../../apps/native/src/viewport_post_and_sharing.cpp) to `Teja-ManiKumar`, and updated [`docs/CAPABILITY_MATRIX.md`](../CAPABILITY_MATRIX.md).

---

## 2. Explicit Disclosed Gaps & Unresolved Conditions

Per the non-negotiable honesty rules, these remain open and are explicitly disclosed to GPT-6.2:
1. **Validation Maturity (`DEVELOPMENT` / `UNVALIDATED_CUSTOM`):** All 20 registered external datasets in `data/registry.json` remain classified `DEVELOPMENT` with no independent third-party physical wind-tunnel/flight-test acceptance receipts (`P0A-027`–`P0A-033`, `P0A-040` open).
2. **3D FVM GCI Diagnostics:** `ctest_mms_vv` reports `core=1, all=0` cleanly: 4-grid CFD MMS (`p_obs = 2.0001`), 4-grid FEA MMS (`p_obs = 2.0005`), CQUAD8 vs Navier (`2.523%`), Schultz-Grunow 1D quadrature (`3.613%`), conservation, and bitwise restart PASS, while `Subsonic_Wing_FVM_3Grid_GCI` reports `FAIL` (`oscillatory`) and `Swept_Transonic_Mach084_3Grid_GCI` reports `FAIL` (`monotone_divergent`). Immersed Cartesian FVM grid refinement requires body-fitted boundary convergence improvements before claiming 3D GCI pass.
3. **Model Scope Caveats Retained:**
   - `packages/physics/structures/wingbox_fea_fsi.py` emits `"heuristic_divergence_cap"` fallback when divergence speed exceeds `900.0 m/s`.
   - `solve_external_fea_deck` reports Norton creep `> 10%` (`52602.6%` in synthetic `test_top_grade_suite` BDF) with a small-strain limit warning rather than capping output.
   - Open Master Plan builder backlog remains (`next_build_task = P0D-018` for physical HIL firmware/hardware integration; multi-machine 8 GB / Tier-2 PC hardware benchmarks `P0D-027` / `P0D-031`).

---

## 3. Observed Post-Edit Verification Evidence

All commands below were executed on the final edited tree:

| Verification Check | Observed Result |
|---|---|
| `cmake --build apps/native/build --config Release --parallel` + `ctest --test-dir apps/native/build -C Release --output-on-failure` | `16/16` passed (`native_cad_tests` 82.06s, `engineering_release_assert_guard` via `WILL_FAIL TRUE`, all negative solver checks in `engineering_arbitrary_3d_solvers`) |
| Standalone `cmake -S packages/engineering-core -B packages/engineering-core/build -DCMAKE_BUILD_TYPE=Release` + build + `ctest` | `15/15` passed in `34.66s` |
| `.\apps\native\build\engineering_core_build\ctest_mms_vv.exe` | `CFD_MMS order=2.000 passed=1`, `FEA_MMS order=2.000 passed=1`, `VV_DOSSIER core=1 all=0 [tmr=1 tm4074=0(oscillatory) onera=0(monotone_divergent) nafems=1]` |
| `AerodynamicsLab.exe --smoke-test --no-python`, `--viscous-cfd-demo --no-python --smoke-test`, `--nonlinear-fea-demo --no-python --smoke-test` | Exited `0` |
| `python -m pytest tests/physics/test_aero_sizing_cfd.py tests/autonomy/test_gnc_autopilot_hil.py tests/structures/test_fea_aeroelasticity_fsi.py tests/cad/test_composites_and_cam.py tests/integration/test_desktop_app_matrix.py -q` | `21 passed` (including all 10 desktop visual combinations and 200/2000-part GPU benchmarks) |
| `python -m pytest tests/unit -q` | `17 passed` |
| `python -m pytest tests/audit tests/geometry tests/regression -q` | `24 passed` |
| `scripts/check_master_plan.py --check`, `reconcile_registry.py --check`, `export_contracts.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check` | All `0` exit after regenerating `docs/CAPABILITY_MATRIX.md` |

---

## 4. Next Phase: Native CFD Numerical Correctness & Qualification (`0e557ff` -> HEAD)

Building on the `0e557ff` handoff (Section 1–3 above), the Next Phase audited and upgraded both native 3D CFD engines (`viscous_3d_cfd`, `unstructured_compressible_rans`), V&V infrastructure, and Native UI solver reporting without weakening any convergence gates or manufacturing passing GCI results.

### 4.1 Before/After 3-Grid Wing Reference Baseline (`docs/review/baseline_vv_0e557ff.json` vs `docs/review/vv_after_phase.json`)

| Study / Grid Level | Baseline (`0e557ff`) | Post-Phase (`vv_after_phase.json`) | Root Cause / Outcome |
|---|---|---|---|
| `Subsonic_Wing_FVM_3Grid_GCI` Coarse (`34x22x20`) | `64` iters, `ITERATION_LIMIT`, `cont=0.3753`, `raw_m_imb=9.76%`, `m_scale=1.15`, `clamps=114,917`, `cl=0.4073`, `cd=0.8167` | `432` iters, `CONVERGED`, `cont=4.19e-5` (init `0.5080`), `mom=9.99e-4`, `raw_m_imb=0.159%`, `m_scale=1.0`, `clamps=0`, `cl=0.362326`, `cd=0.269116` | Full iterative convergence, zero clamps, raw mass conservation |
| `Subsonic_Wing_FVM_3Grid_GCI` Medium (`44x28x26`) | `64` iters, `ITERATION_LIMIT`, `cont=0.3650`, `raw_m_imb=6.03%`, `m_scale=1.105`, `clamps=503,333`, `cl=0.4031`, `cd=0.6468` | `537` iters, `CONVERGED`, `cont=3.81e-5` (init `0.5204`), `mom=1.00e-3`, `raw_m_imb=0.213%`, `m_scale=1.0`, `clamps=0`, `cl=0.365689`, `cd=0.224025` | Same; tip-cap & winding-number classification fixed mesh |
| `Subsonic_Wing_FVM_3Grid_GCI` Fine (`56x36x34`) | `64` iters, `ITERATION_LIMIT`, `cont=0.3629`, `raw_m_imb=3.55%`, `m_scale=1.059`, `clamps=1,709,732`, `cl=0.4165`, `cd=0.4758` | `740` iters, `CONVERGED`, `cont=2.85e-5` (init `0.6873`), `mom=9.97e-4`, `raw_m_imb=0.154%`, `m_scale=1.0`, `clamps=0`, `cl=0.270507`, `cd=0.223645` | **Still `FAIL` (`oscillatory`)**: Cartesian staircase transitions across thin LE keep 3-grid GCI `UNQUALIFIED` |
| `Swept_Transonic_Mach084_3Grid_GCI` (`24x14x12` / `32x18x16` / `42x24x20`) | Previously routed through incompressible SIMPLE (`64` iters, `clamps=32k..558k`, `peak_M=0.981`) | Routed exclusively through `solve_unstructured_compressible_rans` (`360` iters, `ITERATION_LIMIT`, `clamps=0`, fine `peak_M=1.18736`, `global_mass_imb=0.503%`, `cd=2.412, 1.696, 1.137`) | **Still `FAIL` (`unconverged_iter_monotone_convergent`)**: coarse hexcore conformal transonic wing lacks steady residual convergence for GCI |

### 4.2 Production Solver & V&V Repairs Completed

1. **Viscous 3D SIMPLE + SST Solver ([`viscous_3d_cfd.hpp`](../../packages/engineering-core/include/lab/viscous_3d_cfd.hpp), [`viscous_3d_cfd.cpp`](../../packages/engineering-core/src/viscous_3d_cfd.cpp)):**
   - Replaced bloated shell-radius triangle test with closed-mesh Van Oosterom–Strackee solid-angle winding-number classification (`no shell_r bloat`) and closed wing tip caps via chordwise vertical strips in `build_verification_wing_mesh`.
   - Added Rhie–Chow momentum-weighted face velocity interpolation with one-sided boundary pressure-gradient extrapolation (`dpdx_c/dpdy_c/dpdz_c`), expanded Z-domain with windward/leeward farfield BCs, Patankar semi-implicit SST destruction (`mut <= 50000*mu_mol`), and Patankar viscous-diagonal SIMPLE stabilization (`denom_visc` consistent with `d_p`).
   - Eliminated outlet scaling & SST clamps (`clamps = 0`, `m_scale = 1.0`) while achieving genuine steady iterative convergence (`residual_history` persisted).
   - Added `disable_immersed_solid`, `use_central_advection`, `mms_source_cb` (`mms_mass_src` in `div_u`), `mms_dirichlet_cb`, exact Couette/Poiseuille channel BCs, opt-in `integrate_forces_on_cad_surface`, and `"AEROCFD2"` checkpoint binary persistence with FNV-1a digest.

2. **Unstructured Compressible HLLC + SST RANS Solver ([`unstructured_compressible_rans.hpp`](../../packages/engineering-core/include/lab/unstructured_compressible_rans.hpp), [`unstructured_compressible_rans.cpp`](../../packages/engineering-core/src/unstructured_compressible_rans.cpp)):**
   - Removed artificial `u_mag >= 5.0`, `max_iters [12, 120]`, and tight `[0.05, 15] / [5000, 2e6]` state clips, replacing them with explicit positivity floors (`rho >= 1e-4, e_int >= 100, p >= 10, T >= 5`), structured `RansClampCounts`, exact steady PDE mass (`kg/s`), momentum (`N`), and energy (`W`) residuals/reductions, viscous diagonal stability (`visc_spec_sum`) in `dt_aniso` and `lusgs_diag`, Patankar SST destruction (`0` SST clamps), wind-axis force integration, `inviscid_euler_only`, `unsteady_global_dt` / `fixed_dt_s`, `initial_state_cb`, `mms_source_cb`, and `"AERORANS"` checkpoint + `inspect_rans_checkpoint`.
   - Lifted arbitrary grid cap in [`conformal_volume_mesher.cpp`](../../packages/engineering-core/src/conformal_volume_mesher.cpp) (`(8..36, 6..24, 6..20)` -> `(8..96, 6..64, 6..64)`).

3. **Direct 3D Solver Mathematical Verification & Unequal-Ratio GCI ([`verification_vv.hpp`](../../packages/engineering-core/include/lab/verification_vv.hpp), [`verification_vv.cpp`](../../packages/engineering-core/src/verification_vv.cpp), [`test_mms_vv.cpp`](../../packages/engineering-core/tests/test_mms_vv.cpp)):**
   - Added `assess_richardson_order_unequal` (Celik ASME 2008 fixed-point `p` for actual `(r21, r32)` ratios) and `iterative_converged` / `blocker_reason` gating in `make_gci_report`.
   - Explicitly labeled `cfd_poisson_mms` as `"Scalar_Convection_Diffusion_Poisson_Linear_Solver_MMS_Only"` (`p_obs = 2.0001`).
   - Added `run_direct_cfd_solver_verification()` executing directly through `solve_viscous_3d_cfd` and `solve_unstructured_compressible_rans`:
     - Viscous Uniform Flow Preservation: `L_inf = 4.3808e-07` (`PASS`)
     - Viscous Channel Couette & Poiseuille: `Couette L2 = 0.00369334`, `Pois L2 = 0.000645691` (`PASS`)
     - Direct 3D Laminar Div-Free Trig Navier-Stokes MMS: `p_obs = 2.0186` (`L2 = 0.000714027 -> 0.000365238 -> 0.000177783`, `clamps = 0`, `PASS`)
     - Comp-RANS Uniform Freestream (`M = 0.25` & `M = 1.65`): `L_inf = 0` (`PASS`)
     - Comp-RANS 1D Sod Shock Tube Riemann (unsteady HLLC+MUSCL across `40/80/160` cells vs exact Toro Riemann): `L1 order = 0.934419`, `clamps = 0` (`PASS`)
   - Updated `nafems_le1_membrane` to an honest `"single_grid_analytical_comparison"` (`2.52331%`, coarse/medium/GCI = `NaN`).
   - Verified `2N vs N+N` checkpoints + corrupted/incompatible rejection for BOTH solvers (`Viscous=1 RANS=1 Reject=1`).

4. **Native UI Solver Separation, Cancel Safety & Honest Diagnostics (`apps/native/src/`, `apps/native/tests/native_cad_tests.cpp`):**
   - Wired `run_viscous_3d_cfd_cpp()` with live `progress_cb` cancellation & `LiveRansProgress` residual streaming; separated `Comp-RANS Conformal` from `Potential Screening` in [`app_workbench.cpp`](../../apps/native/src/app_workbench.cpp); surfaced `M > 0.30` warning, initial->final residuals, raw vs corrected mass imbalance, clamp counts, termination reason, direct CFD checks, and honest wing GCI blockers in [`engineering_suites_ui.cpp`](../../apps/native/src/engineering_suites_ui.cpp); added Test #22 in `native_cad_tests.cpp` verifying live cancellation & progress==final residual consistency for both solvers.

### 4.3 Observed Next-Phase Verification Evidence

| Verification Check | Observed Result |
|---|---|
| `.\apps\native\build\engineering_core_build\ctest_mms_vv.exe` | `SCALAR_LINEAR_MMS order=2.000 scalar_only=1 passed=1`, `FEA_MMS order=2.000 passed=1`, `VV_DOSSIER core=1 direct_cfd=1 all=0 [tmr=1 tm4074=0(oscillatory) onera=0(unconverged_iter_monotone_convergent) nafems=1] ns_mms=2.019 sod=0.934 gci_tm4074=nan% onera_cd=1.137 onera_gci=nan% restart_v=1 restart_r=1 neg=1` |
| `cmake --build apps\native\build --config Release --parallel` + `ctest --test-dir apps\native\build -C Release --output-on-failure` | `16/16` passed (`154.82 sec`, including Test #22 cancel/residual checks & `engineering_release_assert_guard`) |
| Standalone `cmake -S packages\engineering-core -B packages\engineering-core\build -DCMAKE_BUILD_TYPE=Release` + build + `ctest --test-dir packages\engineering-core\build -C Release --output-on-failure` | `15/15` passed (`67.81 sec`) |
| `AerodynamicsLab.exe --smoke-test --no-python`, `--viscous-cfd-demo --no-python --smoke-test`, `--nonlinear-fea-demo --no-python --smoke-test` | Exited `0` |
| `python -m pytest tests/physics/test_aero_sizing_cfd.py tests/autonomy/test_gnc_autopilot_hil.py tests/structures/test_fea_aeroelasticity_fsi.py tests/cad/test_composites_and_cam.py tests/integration/test_desktop_app_matrix.py tests/unit tests/audit tests/geometry tests/regression -q` | `62 passed` (`100%`) |
| `scripts/check_master_plan.py --check`, `reconcile_registry.py --check`, `export_contracts.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check` | All `0` exit |

---

## 5. Geometry-Conforming CFD Meshing, Wall Treatment & Force Qualification (`d3d1643` -> HEAD)

Building directly on Sections 1–4 above (`d3d16439848c4c22698d5d9389e99bae04a479ab`, CI `47656010029`), this phase resolved geometric representation, boundary discretisation, wall distance/$y^+$ treatment, 3D force/moment integration, full 3D conservation diagnostics, `.vtu` polyhedral export, and native UI fail-closed gating without inventing solid cells, faking prism counts, or softening GCI qualification gates. All tolerances were locked in advance in [`docs/review/CFD_QUALIFICATION_ACCEPTANCE_SPEC.md`](CFD_QUALIFICATION_ACCEPTANCE_SPEC.md).

### 5.1 Geometric, Topological & Discretisation Architecture (Path B Cut-Cell + SRD)

1. **Removed Fabricated Geometry & Fake Prism Metadata ([`conformal_volume_mesher.hpp`](../../packages/engineering-core/include/lab/conformal_volume_mesher.hpp), [`conformal_volume_mesher.cpp`](../../packages/engineering-core/src/conformal_volume_mesher.cpp)):**
   - Removed the synthetic AABB/center solid-cell fallback; under-resolved or invalid surfaces now fail closed with explicit `MeshStatus` (`INVALID_SURFACE`, `INSUFFICIENT_MESH_RESOLUTION`, `GEOMETRY_UNRESOLVED`, `UNSUPPORTED_GEOMETRY`).
   - Removed the fake `prism_bl_cells += 3` counter on staircase Cartesian cells. `prism_bl_cells` (`actual_bl_prism_cells`) now reports `> 0` **only** when actual VTK wedge (`VTK_WEDGE = 13`) boundary-layer prism cells are generated (`generate_curved_prism_bl_mesh`); cut-cell hexcore meshes honestly report `prism_bl_cells == 0` alongside `cut_cells > 0`.
   - Retained `Staircase_Cartesian_Approximate` only as an explicitly labeled approximate baseline (`use_cut_cells = false`) without fabricated solid geometry.
   - Implemented Path B Conservative Embedded-Boundary Cut-Cell Polyhedral meshing (`build_cutcell_cfd_mesh`), winding-number + surface-intersection integrity (`validate_cad_surface_integrity`), Divergence-Theorem face closure checks (`validate_cfd_mesh_connectivity`, `max_closure_error == 0`), stretched axis clustering (`build_stretched_axis`), and BVH closest-triangle wall distances (`compute_cad_wall_distances`).
2. **XML `.vtu` Polyhedral Roundtrip & Surface Export ([`unstructured_poly_fvm.hpp`](../../packages/engineering-core/include/lab/unstructured_poly_fvm.hpp), [`unstructured_poly_fvm.cpp`](../../packages/engineering-core/src/unstructured_poly_fvm.cpp)):**
   - Added `export_conformal_cfd_mesh_vtu` writing `Float64` coordinates, `VTK_HEXAHEDRON (12)` and `VTK_POLYHEDRON (42)` cells with outward-oriented per-cell `<faces>` and `<faceoffsets>`, and `inspect_vtu_file` independently verifying point/cell counts, polyhedron topology, positive volumes, and Divergence-Theorem volume conservation (`max_cell_volume_rel_diff < 1e-3`).
3. **Viscous 3D SIMPLE & Unstructured Compressible HLLC+LUSGS Upgrades ([`viscous_3d_cfd.cpp`](../../packages/engineering-core/src/viscous_3d_cfd.cpp), [`unstructured_compressible_rans.cpp`](../../packages/engineering-core/src/unstructured_compressible_rans.cpp), [`cfd_multiphysics_pro.cpp`](../../packages/engineering-core/src/cfd_multiphysics_pro.cpp)):**
   - **Berger–Giuliani (2020) Increment SRD:** Added strictly conservative State Redistribution (`SRD`) acting on solver increments ($\Delta \mathbf{u}$ in SIMPLE, $\Delta \mathbf{q}$ in Comp-RANS), preserving discrete $\sum V_i \Delta \mathbf{q}_i$, exact uniform freestream, and cut-cell steady residuals (`clamps = 0` in viscous 3D CFD). Added implicit advection diagonal `diag_adv_acc` for transient DDES stability and a cut-cell MUSCL guard (`alpha < 0.999` uses piecewise-constant cut-cell reconstruction while keeping full 2nd-order MUSCL on all regular hex cells) fixing unsteady negative sphere wave-drag artifacts in Comp-RANS.
   - **Honest Wall Treatment & Reference Areas:** Computed real BVH wall distances `min_wall_distance_m` and area-weighted Spalding wall-function $y^+$ statistics (`wall_y_plus_available`, `min`, `mean`, `median`, `p95`, `max`, or `NaN` / `N/A` when no wall faces exist). Removed hidden `s_ref` clamping (`cfg.ref_area_m2 <= 0` or zero dynamic pressure sets `coeffs_available = false` and `NaN` coefficients while leaving dimensional forces/moments finite).
   - **Full 3D Wind Axes, Moments & Conservation:** Standardized orthogonal wind triad $(\mathbf{e}_D, \mathbf{e}_Y, \mathbf{e}_L)$, Comp-RANS `-X` wind inflow alignment (`flow_from_pos_x = true`), `CompThermalBc` (Adiabatic, Isothermal, Prescribed Heat Flux), full 3D moments `(moment_nm, cm)`, and strict 3D conservation (`conservation_ok` checks raw mass, 3D momentum vector imbalance `momentum_imbalance_vec_pct`, and enthalpy when energy is solved). Repaired polar triangle welding and outward winding in canonical sphere/wing generators and `heal_and_shrinkwrap_stl` / `generate_curved_prism_bl_mesh`.
4. **Native UI Fail-Closed Gating & Diagnostics ([`cad_types.hpp`](../../apps/native/src/cad_types.hpp), [`app_workbench.cpp`](../../apps/native/src/app_workbench.cpp), [`engineering_suites_ui.cpp`](../../apps/native/src/engineering_suites_ui.cpp), [`native_cad_tests.cpp`](../../apps/native/tests/native_cad_tests.cpp)):**
   - Gated native `run_conformal_3d_solve` and `Engineering Suites` Comp-RANS against invalid/unresolved meshes (`!cfd_mesh.valid || cfd_mesh.mesh_status != lab::MeshStatus::OK`), exposing `mesh_status_name` + `status_detail` refusals in the UI instead of running on broken meshes.
   - Surfaced mesh type label, numerical/solid/cut/actual-prism/wall-face counts, CAD-vs-mesh volume/area/closure errors, zero-prism wall-model notes, turbulence & wall-treatment labels, $d_w$ & $y^+$ distributions (or `N/A`), 3D forces & moments, 3D conservation imbalances, and explicit `Qualified` vs `Unqualified` tags. Added Test #23 in `native_cad_tests.cpp`.

### 5.2 Wing Benchmark & Staircase vs Path B Cut-Cell Comparison (`docs/review/vv_after_phase_geo.json`)

| Study / Solver Engine | Level (`nx x ny x nz`) | Mesh / Cut / Prism | Volume Err / Closure Err | Iter / Termination | `cl` / `cd_total` (or `cd`) | `Cf_mean` / `y+_mean` (`d_w,min` m) | Conservation (`m`, `mom3D`, `E`) | Status / Blocker |
|---|---|---|---|---|---|---|---|---|
| `Subsonic_Wing_FVM_3Grid_Staircase` (`Staircase_Cartesian_Approximate`) | `34x22x20` -> `44x28x26` -> `56x36x34` | `0` cut / `0` prism (`232`->`728` wall) | `12.02%` / `8.45%` / `10.02%`; `0` | `600` (`ITER_LIM`), `784` (`CONV`), `1200` (`ITER_LIM`) | `CL = 0.2017 -> 0.2006 -> 0.0826`, `CD = 0.2226 -> 0.1820 -> 0.1786` | `Cf = 0.00186..0.00113`, `y+ = 477.5` (`0.00826`) | `m = 0.155%`, `mom3D = 2.70%` | **Baseline Failure Repro**: `-0.118` staircase lift cliff |
| `Subsonic_Wing_FVM_3Grid_CutCell` (`Conservative_CutCell`) | `34x22x20` -> `44x28x26` -> `56x36x34` | `312`->`444`->`688` cut / `0` prism (`616`->`1368` wall) | `4.10%` -> `3.14%` -> `2.42%`; `0` | `600` / `800` / `1200` (`ITER_LIM`) | `CL = 0.3802 -> 0.3900 -> 0.3771`, `CD = 0.1200 -> 0.1099 -> 0.1030` | `Cf = 0.00995` (`fine`), `y+ = 642.5` (`1.0e-6`) | `m = 0.067%`, `mom3D = 0.178%`, `clamps = 0` | `UNQUALIFIED` (`unconverged_iter_oscillatory`; spreads reduced to `0.013`) |
| `Subsonic_Wing_CutCell_TrueRef_Stretched` (`S = 0.648`, clustered) | `34x22x20` -> `44x28x26` -> `56x36x34` | `850`->`1508`->`2360` cut / `0` prism (`4712` wall fine) | `1.42%` -> `0.51%` -> `0.58%`; `0` | `600` / `800` / `1200` (`ITER_LIM`) | `CL = 0.2509 -> 0.2680 -> 0.2306`, `CD = 0.0736 -> 0.0636 -> 0.0516` | `Cf = 0.01069` (`fine`), `y+ = 181.8` (`7.21e-6`) | `m = 0.068%`, `mom3D = 0.607%`, `clamps = 0` | `UNQUALIFIED` (`unconverged_iter_oscillatory`, `dom_dCL = 0.0289`) |
| `NASA_TMR_NACA0012_Re6e6_M015_a10` (`AR=3`, `Re=6e6, M=0.15, a=10`) | `42x20x30` (`23,454` fluid) | `1202` cut / `0` prism (`2396` wall) | `1.09%`; `0` | `950` (`ITER_LIM`) | `CL = 0.5265` (coarse/med `0.6082, 0.5739` vs 2D TMR `1.0778`), `CD = 0.0897` | `Cf = 0.00661`, `y+ = 791.9` (`9.96e-5`) | `m = 0.200%`, `mom3D = 0.982%`, `clamps = 0` | `FAIL` (3D AR=3 downwash + isotropic `y+ ~ 792` vs $y^+ \sim 1$ requirement) |
| `Swept_Transonic_Mach084_3Grid_CutCell` (`Comp-RANS HLLC+LUSGS`) | `24x14x12` (`4012`) -> `32x18x16` (`9146`) -> `42x24x20` (`19906`) | `278`->`472`->`812` cut / `0` prism (`548`->`1624` wall) | `8.67%` -> `7.87%` -> `3.68%`; `3.27e-17` | `500` (`ITER_LIM` all 3) | `CD = 0.07024 -> 0.06998 -> 0.07571`, `CL = 0.1131 -> 0.1247 -> 0.0569`, `Peak M = 1.0708` | `y+ = 284.7` (`3.26e-5` fine) | `m = 0.054%`, `mom3D = 0.063%`, `E = 0.051%` | `UNQUALIFIED` (`unconverged_iter_oscillatory`, real shock & drag drop from `2.41`->`0.076`) |

### 5.3 Observed Post-Edit Verification & Honest Status Separation

1. **Software, Geometric & Analytical Verification (`PASS`):**
   - Standalone `packages/engineering-core` CTest (`cmake --build packages\engineering-core\build -j 4 && ctest --test-dir packages\engineering-core\build --output-on-failure`): **`15/15` passed (`278.15 sec`)**, including `engineering_mms_vv` (`246.52 sec`: `[box=1 sph=1 cyl=1 thin=1 rig=1 inv=1(7/7) bvh=1 vtu=1]`, `[unif=1 lin=1 mom=1 wind=1 ref=1 cou=1 poi=1]`, Uniform Flow, Couette/Poiseuille, 3D Laminar NS MMS Central & Upwind, Comp-RANS Uniform M=0.25/1.65, 1D Sod Riemann, Cut-Cell SRD Sphere Conservation, FEA MMS, CQUAD8 Navier, and bitwise `2N vs N+N` checkpoints + rejection) and `engineering_release_assert_guard` (`WILL_FAIL TRUE`).
   - Native desktop Release build + CTest (`cmake --build apps\native\build --config Release -j 4 && ctest --test-dir apps\native\build -C Release --output-on-failure`): **`16/16` passed (`311.64 sec`)**, including `native_cad_tests` Tests #1–#23 (`84.15 sec`; Test #23 verifies invalid surface rejection, cut-cell vs zero prism reporting, $d_w$ / $y^+$, 3D conservation, and zero-$q$ / zero-$S_{\text{ref}}$ `NaN` coefficient refusal).
   - Native smoke tests (`AerodynamicsLab.exe --smoke-test`, `--smoke-test --no-python`, `--viscous-cfd-demo --no-python --smoke-test`, `--nonlinear-fea-demo --no-python --smoke-test`): **all 4 exited `0`**.
   - Python suites: `python -m pytest tests/physics/test_aero_sizing_cfd.py tests/autonomy/test_gnc_autopilot_hil.py tests/structures/test_fea_aeroelasticity_fsi.py tests/cad/test_composites_and_cam.py tests/integration/test_desktop_app_matrix.py tests/unit tests/audit tests/geometry tests/regression -o addopts='' -q` (`62 passed in 225.09s`); `tests/cad tests/integration/test_project_assets.py` exited `0` and worker resource/admission suite `19 passed, 2 skipped` (`cadquery` optional in host env).
   - Governance checks (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **all exited `0`**.
2. **Discretization & Benchmark Qualification (`FAIL / UNQUALIFIED` preserved cleanly):** Both 3-grid wing benchmarks and NASA TMR 3D NACA 0012 remain explicitly `FAIL / UNQUALIFIED` until iterative residual convergence ($10^{-4}$ / plateaued QoI), body-fitted anisotropic BL prism resolution ($y^+ \sim 1$), and monotone Celik 3-grid convergence are achieved.
3. **Physical Validation (`DEVELOPMENT`):** All 20 registered external campaigns remain `DEVELOPMENT`; physical wind-tunnel / flight-test custodian and external reviewer gates (`P0A-027`–`P0A-033`, `P0A-040`) remain separate open non-software gates.

---

## 6. Conservative Cut-Cell Operator Verification & Benchmark Integrity (`67d0916` -> HEAD)

Building cleanly on Sections 1–5 (`67d0916702a39ab62d9089a111c647f80ef3270a`, CI `47669831079`) without altering frozen baseline [`vv_after_phase_geo.json`](vv_after_phase_geo.json), this focused phase establishes exact mathematical correspondence, removes silent geometry/bounds/reference discrepancies, and upgrades conservation, positivity, and 5-stage continuity diagnostics across both production 3D CFD solvers.

### 6.1 Literature Correspondence & Operator Naming
- **Overlap-Weighted $p=0$ Redistribution ([`conformal_volume_mesher.cpp`](../../packages/engineering-core/src/conformal_volume_mesher.cpp)):** Implements $\widehat{V}_k = \sum_{i\in M_k} (V_i / N_i)$, $\widehat{U}_k = \frac{1}{\widehat{V}_k}\sum_{i\in M_k} (V_i / N_i) U_i$, $U_{i,\text{new}} = \frac{1}{N_i}\sum_{k:i\in M_k} \widehat{U}_k$. Order-independent across cell permutations, neighborhood orderings, and OpenMP thread counts (`1, 2, 4`). Because it uses cell averages without Berger–Giuliani linear gradient reconstruction $\widehat{p}_k(\mathbf{x})$, Test D measures nonzero deviation `0.561089` on linear field $U(\mathbf{x}) = 2x - 3y + 0.5z + 4$, confirming honest $p=0$ order rather than claiming full Berger–Giuliani $p=1$ SRD.
- **Viscous 3D SIMPLE Solver ([`viscous_3d_cfd.cpp`](../../packages/engineering-core/src/viscous_3d_cfd.cpp)):** Labeled `FirstOrder_OverlapWeighted_VelIncrement_Redistribution` (velocity increments $\Delta \mathbf{u}$ in collocated SIMPLE).
- **Unstructured Compressible RANS ([`unstructured_compressible_rans.cpp`](../../packages/engineering-core/src/unstructured_compressible_rans.cpp)):** Separates `Pairwise_Conservative_Increment_Smoother` ($c_{ij} = \theta V_i V_j / (V_i + V_j)$ pair exchange on $\Delta \mathbf{q}$) from opt-in `FirstOrder_OverlapWeighted_Increment_Redistribution` via `RansRedistributionMode`.

### 6.2 Geometric, Stretched-Grid, Mapping & Split-Cell Bugs Resolved
1. **Stretched-Grid Bounds Overwrite Fixed (`viscous_3d_cfd.cpp`):** Removed the overwrite `res.domain_max_m = {dom_min.x + nx * dx, ...}` (which previously used minimum stretched cell spacing `dx` and corrupted exported bounds) and updated `slice_cells` and `mms_source_cb` coordinates from uniform offsets to actual cell midpoints `xmid[i], ymid[j], zmid[k]`. Validated explicitly with `validate_axis_and_bounds`.
2. **Double-Precision Polyhedron Nodes Fixed (`conformal_volume_mesher.cpp`):** Maintained exact `double` `nodes_d` during polyhedral face/centroid/Divergence-Theorem volume construction (previously `float` vertex quantization in `nodes_m` could push uncut/grazing `raw_alpha` to `1.000001`), preventing false `CELL_VOLUME_FRACTION_OUT_OF_BOUNDS` while keeping strict non-clamping validation on apertures (`0 <= beta <= 1 + 1e-4`) and cell mapping (`DUPLICATE_CUTCELL_TO_BG_MAPPING`, `MAPPED_FLUID_VOLUME_MISMATCH`).
3. **Split-Cell Multi-Fragment Detection (`reject_split_cell_fragments = true`):** Counts connected vertex components among open fluid faces in each background brick. Detects & refuses synthetic diagonal-bar pockets (`Test F6`) and honestly halts `Swept_Transonic_Mach084` fine (`42x24x20`) at 4 sharp trailing-edge bricks (`UNSUPPORTED_GEOMETRY:MULTI_FRAGMENT_SPLIT_CELL_DETECTED (4 bricks)`).

### 6.3 Direct Tests A–F, CutMMS Refinement & Residual / Continuity Findings ([`vv_after_phase_operator.json`](vv_after_phase_operator.json))
- **Cut-Cell Operator Tests A–F (`[A=1 B=1 C=1 D_devL2=0.561089 F=8/8 RANS_flux=1 CutMMS_p=1.21084]`):**
  - Exact 3-cell fixture (`V={0.25,0.25,1.0}, U={1,3,5}`) reproduces exact analytical `26/7, 5, 29/7` (`sum = 6.0`, `< 1e-13`), 14 matrix edge/permutation/thread-count cases, constant & uniform flow preservation (`B=1, C=1`), and `8/8` fail-closed failure cases (`F1–F8`, including negative `rho`/`e_int` rejection with `enable_positivity_floors = false`).
  - Sphere stability test renamed `CutCell_Sphere_Stability_And_Conservation` with `observed_order_l2 = NaN` (removed hardcoded `1.0`).
  - **Embedded-Sphere CutMMS Spatial Refinement (`CutCell_Embedded_Sphere_NoSlip_DivFree_3D_NavierStokes_MMS`):** Stationary sphere ($R_0 = 0.20\text{ m}$ in $[0,1]^3$, zero-wall-slip curl-potential Navier–Stokes MMS) refines monotonically: `16^3: L2=3.693802e-03, Linf=2.940475e-02`; `24^3: L2=1.949985e-03, Linf=2.175063e-02`; `32^3: L2=1.528682e-03, Linf=1.607852e-02` (**measured `p_obs = 1.210844`**).
- **Controlled Subsonic Wing & 5-Stage Continuity Diagnosis (Medium `44x28x26`, `chord=0.36, S_ref=0.648`):**
  - Aligning reference area (`0.34/0.60` historical -> `0.36/0.648` controlled) and iteration limits (`600/800/1200`) gives Controlled Cut-Cell `CL = 0.449786 -> 0.371376 -> 0.368169` vs Controlled Staircase `CL = 0.201672 -> 0.200644 -> 0.0825904`.
  - **Single-Factor Ablation (`44x28x26`) Explaining Steady Momentum Stagnation:**
    - `Post-PP Redist` (default): `before_pp=9.38e-10` -> `after_pp_pre_redist=1.95e-9` -> **`after_redist=0.1745`** -> `final=0.1745`; `mom=0.4391` (`ITERATION_LIMIT`, `cl_tail_delta_5=1.07e-9`, `CL=0.371376`).
    - `Pre-PP Redist`: `after_pp_pre_redist=1.89e-9` -> `after_redist=0.0996`; `mom=0.3328` (`ITERATION_LIMIT`, `CL=0.363472`).
    - `NoRedist`: `before_pp=7.73e-5` -> `after_pp=7.25e-5` -> `final=7.24e-5`; **`CONVERGED` in `219` iters** (`mom=9.78e-4`, `recomputed_final=9.54e-4`, `raw_m_imb=0.106%`, `CL=0.361375`). Root cause: in small cut cells already implicitly damped by `v_eff = max(0.25*V_full, V_fluid)`, per-iteration neighborhood increment redistribution injects a steady limit-cycle mismatch between redistributed cell updates and pointwise un-redistributed momentum residuals.
- **NASA TMR NACA 0012 Reclassification:** 3D finite `AR=3` wing (`CL = 0.6770 -> 0.4825 -> 0.5275`) is explicitly classified `INCOMPATIBLE_REFERENCE_3D_AR3_VS_2D_AIRFOIL` with `has_independent_reference = false`, `reference_value = NaN`, and `error_vs_reference_pct = NaN` (no invalid comparison against 2D TMR `1.0778`).
- **Comp-RANS Interior-Face Flux Pair & Per-Variable Positivity Audits:** Verified `interior_face_conservation_verified = true` (`max_err <= 1.14e-5`, $\sim 10^{-13}$ relative to summed face fluxes) and `redistribution_conservation_verified = true` (`<= 1.49e-8`) across both `Pairwise_Conservative_Increment_Smoother` (`CL=0.1247, CD=0.06998` medium) and `FirstOrder_OverlapWeighted_Increment_Redistribution` (`CL=0.1330, CD=0.06969` medium), with full per-variable correction counts (`k=4512`, `omega=15`, `rho=0`, `rhoE=0`, `muscl_limiter=0`, `mut_cap=0`).

### 6.4 Final Post-Edit Verification Evidence
- Standalone `packages/engineering-core`: `cmake --build packages/engineering-core/build -j 4 && ctest --test-dir packages/engineering-core/build --output-on-failure`: **`15/15` passed (`370.44 s`; `engineering_mms_vv` `341.04 s`)**.
- Native Release desktop build + CTest (`apps/native/build`, `Release`): **`16/16` passed (`490.72 s`; `native_cad_tests` `103.22 s`)**, including updated Test #23 stretched-grid spacing, `FirstOrder_OverlapWeighted_VelIncrement_Redistribution`, Comp-RANS `interior_face_conservation_verified`, and 5-stage UI readouts.
- Native smoke runs (`--smoke-test`, `--smoke-test --no-python`, `--viscous-cfd-demo --no-python --smoke-test`, `--nonlinear-fea-demo --no-python --smoke-test`): **all 4 exited `0`**.
- Python suites (`tests/cad tests/integration/test_project_assets.py tests/physics/test_aero_sizing_cfd.py tests/autonomy/test_gnc_autopilot_hil.py tests/structures/test_fea_aeroelasticity_fsi.py tests/cad/test_composites_and_cam.py tests/integration/test_desktop_app_matrix.py tests/unit tests/audit tests/geometry tests/regression`: **`72 passed, 15 skipped in 242.45 s`**; worker lifecycle suite: **`19 passed, 2 skipped in 3.50 s`**, optional `cadquery` in host Python).
- Governance scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **all 5 exited `0`**.
- **Qualification & Physical Status Unchanged:** Core math/operator/conservation checks pass (`core=1`), while 3-grid wing GCI and NASA TMR AR=3 remain honestly `FAIL / UNQUALIFIED / INCOMPATIBLE_REFERENCE`, and all 20 datasets remain `DEVELOPMENT`.

---

## 7. Steady Incompressible Cut-Cell Solver Consistency, Convergence & Aerodynamic Qualification (`9484b05` -> HEAD)

Building on Sections 1–6 (`9484b053208ae9ff586dc4b7be173a31b1f58603`, CI `47691837255`) while keeping frozen [`vv_after_phase_geo.json`](vv_after_phase_geo.json) and [`vv_after_phase_operator.json`](vv_after_phase_operator.json) strictly unchanged, this phase resolves the cut-cell small-cell momentum/preconditioning coupling defect, repairs open-face polygon centroids and curved-wall pressure moments, adds pure-Neumann hydrostatic closed-box qualification, separates convergence/admissibility/applicability/validation status semantics, and integrates the steady solver cleanly into `apps/native`.

### 7.1 Mathematical & Geometric Repairs Verified
1. **Consistent Fluid-Volume Balance vs. Isolated Stabilization Preconditioner (`viscous_3d_cfd.cpp`):** Replaced inconsistent mixed volume divisors (`0.20 * V_full` for pressure gradient, `0.25 * V_full` for advection/diffusion/wall, and implicit `1.0 * V_fluid` for body force) with shared `assemble_cutcell_momentum_step(...)`: physical extensive balance $\mathbf{R}_i = \mathbf{F}_{\text{other},i} + \mathbf{F}_{\text{press},i} + \rho_i V_{\text{fluid},i}\mathbf{b}_i$ [N] is evaluated identically in step (a) and post-loop verification, while $V_{\text{stab},i} = \max(c_{\text{vol}} V_{\text{full},i}, V_{\text{fluid},i})$ enters exclusively in the implicit denominator and pressure-correction coefficient $d_{p,i} = \text{urf}_u V_{\text{fluid},i} / (\rho_i(V_{\text{stab},i}/\Delta t + D_{\text{ext}}))$.
2. **Exact Cut-Cell Centroid, Polygon Face Centroid, and 3x3 Wall Moment Tensor (`conformal_volume_mesher.cpp`, `viscous_3d_cfd.cpp`):**
   - Replaced unweighted vertex-average `ref_c` on `VTK_POLYHEDRON` cells with exact Divergence-Theorem `vol_centroid`.
   - Fixed `poly_area_and_ctr` from unweighted vertex averaging `1/poly.size()` to exact signed-triangle area-weighted planar polygon centroids (eliminating up to ~15% centroid bias on pentagon/hexagon clipped cut faces and removing `0.41 m/s` parasitic vortices on curved hydrostatic spheres).
   - Accumulated per-triangle 3x3 wall moment tensors (`wall_mx, wall_my, wall_mz`) instead of collapsing non-coplanar wall triangles to scalar-area `wall_ctr`, paired with 26-neighbor $1/\|d\|^2$ LSQ pressure gradients (`det > 1e-4 * tr^3/27`) across cut cells and 1-ring fluid neighbors (`fp_ext_x = -fx_net` directly; bounded LSQ `gp_c` used for Rhie–Chow interpolation).
3. **Pure-Neumann Nullspace & Closed-Box Hydrostatic Equilibrium (`ViscousBoundaryMode::HydrostaticClosedBox`):** Enforces zero outer wall flux/Poisson face coefficients, exact hydrostatic ghost extrapolation, volume-weighted mean $p'$ projection (`neumann_pp_mean_pa`), Poisson compatibility sum, and closed control-volume global momentum balance.
4. **Steady vs. Transient Stabilization Policy & Force Integration:** Steady runs default to `enable_cut_cell_redistribution = false`, `use_consistent_volume_preconditioning = true`, while `DDES_SST` and `LES_Smagorinsky` retain `enable_transient_cut_cell_redistribution = true`. Removed Prandtl-Glauert $1/\sqrt{1-M^2}$ inflation for $M \le 0.30$ unless `apply_subsonic_prandtl_glauert = true` is set, removed negative drag clipping in the convergence monitor, required both $C_L$ and $C_D$ tail stability, and exposed `numerical_admissibility_ok`, `spatial_convergence_qualified`, `model_applicability_ok`, `physical_validation_ok`, `cont_flux_projected`, and `phys_mom_*` regional/extensive/acceleration diagnostics.
5. **Native Desktop Workflow Integration (`apps/native/src/`):** Updated `cad_types.hpp`, `app_workbench.cpp`, `engineering_suites_ui.cpp`, `menus_and_panels.cpp`, `viewport_post_and_sharing.cpp`, and `worker_ipc.cpp` with scientific iteration budgets (`240/420/720`), tolerance controls, honest `NOT CONVERGED` banners, separated statuses, `NaN` unavailable coefficients (never coerced to `0.0` in cache or JSON bundles), and backward-compatible legacy `.aerolab` project migration.

### 7.2 Quantitative Verification Results ([`vv_after_phase_steady.json`](vv_after_phase_steady.json))
- **Fast Production Operators & Hydrostatic Diagnostics (`ctest_mms_vv --diag-fast`):**
  - `FORCE_CHANNEL passed=1 [unif=1 lin=1 mom=1 wind=1 ref=1 cou=1 poi=1]`
  - `CUTCELL_OP passed=1 [A=1 B=1 C=1 D_devL2=0.561089 F=8/8 RANS_flux=1 CutMMS_p=1.21699 SteadyNoRed_p=1.40378 SmallCellMat=1]`
  - `DIRECT_CFD passed=1 sphere=1 hydro=(1,1,1,1) fixtures=(1,1)`
  - Hydrostatic Closed-Box (`64` iters uniform `p=100` start): Regular `umax = 1.1704e-08 m/s` (`mom3d = 3.51e-10%`); Stretched `mom3d = 1.855e-06%` (`physMom = 1.877e-08`); Cut-Cell Sphere `umax = 9.54441e-06 m/s`, `physMom = 5.583e-08`, Archimedean buoyancy error **`0.00027486%`**, `mom3d = 1.389e-06%`; oblique $\mathbf{b} = (3.0, -1.5, -9.81)\text{ m/s}^2$ passed (`hydro_multi_direction_ok = 1`).
- **Controlled Subsonic Wing (`S_ref = 0.648`, `34x22x20`, `44x28x26`, `56x36x34`):**
  - **Steady Consistent-Volume Cut-Cell (default `redist=false`):** **3/3 `CONVERGED`** (`333`, `217`, `293` iters; `0` clamps), `CL = (0.382181, 0.390593, 0.396393)` monotone convergent, **`GCI = 4.075033%`**, `CD = (0.106583, 0.107360, 0.098404)`, `physMom = (9.84e-4, 9.73e-4, 9.86e-4)`, `mom3d = (0.494%, 0.286%, 0.057%)`.
  - **Post-PP Redistribution Comparison (`redist=true`):** **0/3 converged** (`ITERATION_LIMIT`, `CL = (-0.496109, 0.372974, 0.396746)`, `54,167` coarse clamps, `physMom = (1.408, 0.286, 0.269)`).
  - **Controlled Staircase (`redist=false`):** **1/3 converged** (`CL = (0.199391, 0.198374, 0.081656)`, non-convergent cliff).
  - **Stretched Farfield TrueRef Cut-Cell:** **3/3 converged** (`200`, `242`, `379` iters; `CL = (0.262347, 0.279099, 0.231088)`, `CD = (0.072898, 0.062731, 0.051912)`, `oscillatory`, `dom_dCL = 0.014364`).
- **Compatible 3D Steady Laminar Benchmark (Johnson & Patel 1999 $Re_D = 100$ Sphere, $C_D = 1.08$):**
  - Low-blockage (`[-1.2, 2.0] x [-1.0, 1.0]^2`, `28x22x22 -> 36x28x28 -> 46x34x34`): `CD = (0.944733, 0.941577, 0.999868)` (**7.41967% error** on fine vs `1.08`, `0` clamps, `mImb = 0.323%`, `mom3d = 0.413%`); honestly recorded as `DIAGNOSTIC` (`conv = 0/0/0`).
- **Unchanged Out-of-Scope / Unresolved Gates:** NASA TMR `AR=3` remains `INCOMPATIBLE_REFERENCE_3D_AR3_VS_2D_AIRFOIL`; Swept Transonic `M = 0.84` fine (`42x24x20`) remains blocked at `UNSUPPORTED_GEOMETRY:MULTI_FRAGMENT_SPLIT_CELL_DETECTED (4 bricks)` (`onera=0`, `mom_imb = nan%`).

### 7.3 Full Post-Edit Test Suite Receipts
- Standalone `packages/engineering-core` CTest (`ctest --test-dir packages/engineering-core/build --output-on-failure`): **`15/15` passed (`607.01 s`, `engineering_mms_vv` `555.87 s`)**.
- Native Release desktop build + CTest (`apps/native/build`, `Release`): **`16/16` passed (`688.56 s`, `native_cad_tests` Tests #1–#23 `71.39 s`)**.
- Native GUI smoke runs (`--smoke-test`, `--smoke-test --no-python`, `--viscous-cfd --no-python --smoke-test`, `--nonlinear-fea --no-python --smoke-test`): **all 4 exited `0`**.
- Python suites: full `python -m pytest -q` exited **`0`** (`100%` of collected suite completed with zero failures, running `ctest_mms_vv` inside `test_cpp20_core_builds_and_passes`); `tests/cad tests/integration/test_project_assets.py` **`14 passed, 15 skipped in 8.60s`**; worker lifecycle suite **`19 passed, 2 skipped in 6.68s`** (optional `cadquery` in host Python).
- Governance scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **all 5 exited `0`**.
- Frozen historical review JSONs (`docs/review/vv_after_phase_geo.json`, `docs/review/vv_after_phase_operator.json`): **unmodified**.
- All 20 registered external datasets remain `DEVELOPMENT`; physical custodian/reviewer gates remain open.

---

## 8. External-Flow Benchmark Qualification & Scientific Acceptance Integrity (`438b00e` -> HEAD)

Building on Sections 1–7 (`438b00e82972128b02e569ff83e4b8af9835823b`, CI [`47711463193`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47711463193)) while keeping frozen [`vv_after_phase_geo.json`](vv_after_phase_geo.json), [`vv_after_phase_operator.json`](vv_after_phase_operator.json), and [`vv_after_phase_steady.json`](vv_after_phase_steady.json) strictly unmodified, this phase closes the remaining acceptance-gate bypasses, physical-model metadata mislabeling, sliver cut-cell Jacobi convergence defect on $Re_D=100$ laminar external flow, gauge-pressure offset drift, and quantity-specific wing qualification gaps, exporting full structured evidence in [`vv_after_phase_external_flow.json`](vv_after_phase_external_flow.json).

### 8.1 Acceptance-Logic & Physical-Model Metadata Repairs
1. **9-Predicate Authoritative Qualification Contract (`verification_vv.hpp/.cpp`):** Replaced ad-hoc `.passed` assignments with `evaluate_production_qualification(report, thresh)` enforcing:
   - `geometry_ok`, `model_applicability_ok`, `numerical_admissibility_ok`, `iterative_converged`, `!partial_iterative_convergence_detected`, `conservation_ok` (requiring finite `mass_imbalance_pct` and `momentum_imbalance_vec_pct`), `spatial_requirements_ok` (monotone convergence, positive $p_{\text{obs}}$, valid finite `gci_fine_pct <= threshold`), `reference_compatibility_ok` (rejecting any `INCOMPATIBLE*` tag), `reference_comparison_ok`, and `required_diagnostics_available`.
   - Fixed a discovered defect where `make_gci_report` left `momentum_imbalance_vec_pct` as `NaN` prior to `apply_3grid_viscous_gates_and_qualify`, leaving stale `"conservation_gate_failed"` in `blocker_reason` on otherwise passing studies. Passed studies now clear `blocker_reason` cleanly; failed studies report exact failing predicate keys.
   - Verified with 12 unit/negative tests in `test_mms_vv.cpp` Section 1b (`1` passing candidate + `9` single-predicate failure rejections + `1` partial iterative convergence rejection + `1` incompatible-reference rejection with `0%` error).
2. **Closure, Turbulence, Viscosity & Wall-Model Metadata (`viscous_3d_cfd.hpp/.cpp`, `engineering_suites_ui.cpp`):**
   - Changed default `ViscousCfdResult` fields (`closure_name`, `turbulence_model_label`, `wall_treatment_label`, `effective_viscosity_model`, etc.) from SST strings to `"Unspecified"` prior to execution.
   - Populated explicit `requested_closure`, `executed_closure`, `turbulence_equation_status`, `eddy_viscosity_enabled`, `molecular_viscosity_pa_s`, `effective_viscosity_model`, `wall_function_active`, `y_plus_applicable`, `compressibility_treatment_label`, `boundary_condition_label`, `fallback_occurred`, and `fallback_reason`.
   - Forced $\mu_t = 0$ identically throughout `ViscousClosureMode::Laminar` (and Hydrostatic closed-box runs) with `turbulence_model_label="None_Laminar"`, `wall_treatment_label="NoSlip_Viscous_Wall_Direct"` (or `"NoSlip_ClosedBox_Direct"`), `eddy_viscosity_enabled=false`, `wall_function_active=false`, `y_plus_applicable=false`.
   - Updated `apps/native/src/engineering_suites_ui.cpp` and `apps/native/tests/native_cad_tests.cpp` Test #23 to display and assert the actual closure/viscosity/wall metadata and show `y+: N/A (laminar/no-WF)` rather than spurious $y^+$ values.

### 8.2 $Re_D = 100$ Laminar Sphere Diagnosis, Repairs & Sensitivity Isolation ([`vv_after_phase_external_flow.json`](vv_after_phase_external_flow.json))
1. **Literature Reference & Access Scope:** Benchmarked against Johnson & Patel (1999), *"Flow past a sphere up to a Reynolds number of 300"*, *J. Fluid Mech.* 378:19–70, `doi:10.1017/S0022112098003206` ($Re_D=100$ steady axisymmetric wake below $\approx 210$, canonical $C_D \approx 1.08$, $L_w/D \approx 0.86\text{--}0.88$, approximate pressure/viscous split $\sim 0.68\text{--}0.70 / 0.38\text{--}0.40$), cross-referenced with the open DOE MFIX-Exa steady sphere benchmark (Schiller–Naumann $C_D = 1.0917$, domain `[-8, 16] x [-8, 8]^2 D`, wake $L_w/D \approx 0.88\text{--}0.89$). *Honest disclosure:* the full JFM PDF was paywall-restricted from direct retrieval, so exact primary JFM table precision/experimental uncertainty bars are not fabricated; benchmark values are treated strictly as `DEVELOPMENT` computational reference targets.
2. **Root Causes Found & Fixed:**
   - **Sliver-cell Jacobi starvation (`36x28x28` `physMom=0.992472`, `conv=0/0/0`):** At `36x28x28` a grazing cut cell had $\alpha_{\min} = 4.924\times 10^{-11}$ ($V_{\text{fluid}} = 1.008\times 10^{-16}\text{ m}^3$). With default $c_{\text{vol}} = 0.25$, $V_{\text{stab}} = 0.25\,V_{\text{full}}$ inflated the Jacobi preconditioner by $\sim 5\times 10^9\times$ relative to $V_{\text{fluid}}$, starving that cell's decay ($0.99877/\text{iter}$) while inflating `phys_mom_accel_l2_m_s2`. Enabling `small_cell_precond_floor_frac = 0.0` (exact steady point-implicit fluid-volume diagonal on low-Re laminar sphere) eliminated the spike cleanly (`physMom <= 9.98e-4`, `0` clamps).
   - **Farfield $z$-slip & hidden gauge clamp (`viscous_3d_cfd.cpp`):** Fixed asymmetric `w_inf == 0` $z$-boundary handling (`pa[idb]=pa[idi]`), removed the silent `outlet_gauge_pressure_pa` clamp, and introduced internal gauge-reference isolation `p_solve_offset` during solver iterations so `outlet_gauge_pressure_pa = 1000 Pa` preserves bit-exact convergence history and surface $C_p$.
3. **Observed Sphere Results (Untuned, `mu = 0.002 Pa s`, `S_ref = pi*0.1^2`, Domain `[-6,10]x[-5,5]^2 D`):**
   - **4-Grid Refinement (`28x22x22`, `36x28x28`, `46x34x34`, `58x44x44`):**
     - `28x22x22` (coarse): **CONVERGED (`598` iters, `0` clamps)**, `CD = 0.976029` (`CDp=0.531725`, `CDf=0.444304`), `CL = -2.69e-4`, `CY = 5.10e-5`, `Cm = [-6.81e-5, 1.85e-4, 7.19e-5]`, `Lw/D = 0.856572`, `raw_m_imb = 0.940%`, `mom3d = 1.118%`, `outer_cv_cd = 2.33178` (`138.9%` diff).
     - `36x28x28` (medium): **CONVERGED (`1579` iters, `0` clamps)**, `CD = 0.990710` (`CDp=0.529058`, `CDf=0.461652`), `CL = 4.14e-5`, `CY = -4.70e-4`, `Lw/D = 0.840414`, `raw_m_imb = 0.753%`, `mom3d = 0.950%`, `outer_cv_cd = 1.99814` (`101.7%` diff).
     - `46x34x34` (fine): **CONVERGED (`522` iters, `0` clamps)**, `CD = 1.03266` (`CDp=0.542718`, `CDf=0.489944`, **`4.38%` vs `1.08`**), `CL = -3.86e-4`, `CY = 9.82e-5`, `Lw/D = 0.770628`, `raw_m_imb = 0.560%`, `mom3d = 0.664%`, `outer_cv_cd = 1.76624` (`71.0%` diff).
     - `58x44x44` (4th grid): **CONVERGED (`762` iters, `0` clamps)**, `CD = 1.02473` (`CDp=0.527261`, `CDf=0.497467`), `Lw/D = 0.816543`, `raw_m_imb = 0.495%`, `mom3d = 0.817%`, `outer_cv_cd = 1.36929` (`33.6%` diff).
   - **Honest Qualification Verdict (`sphere_re100_laminar`):** Despite `4/4` iterative convergence, zero clamps, valid conservation, and `4.38%` agreement with `1.08`, the 3-grid sequence `(0.976029, 0.990710, 1.03266)` has $|\varepsilon_{21}| > |\varepsilon_{32}|$ (`monotone_divergent`, $p_{\text{obs}} = -0.5808$ before reversing toward `1.02473` on `58^3`), so `evaluate_production_qualification` honestly returns **`passed = false` (`spatial_requirements_failed`)** — demonstrating the non-bypassable contract in action.
   - **Controlled Sensitivities at `36x28x28` (Exact `use_custom_axis_coords` Near-Body Grid):**
     - **Domain expansion (`[-8,16]x[-8,8]^2 D`, `39x32x32`):** `converged=true` (`474` iters), `CD = 0.975991` (**`1.49%` diff** vs `0.990710`), `m_imb = 0.078%`, `mom3d = 0.039%`.
     - **Tessellation (`72x40` vs `36x20`):** `converged=true` (`409` iters), `CD = 1.00186` (`dCD = 0.01115`).
     - **Fixed-grid cut-cell shift (`+0.0025 m`):** `converged=true` (`1056` iters), `CD = 0.99126` (`dCD = 0.000549`; slight sub-cell asymmetry `CL = -0.0129, CY = -0.01065`).
     - **Gauge pressure offset (`1000 Pa`):** `converged=true` (`1579 == 1579` iters), `CD = 0.990710` (**`dCD = 1.20e-12`**, **`max |dCp| = 0`**).
   - **Outer-CV vs. Surface Drag Discrepancy Root Cause:** The naive interior-boundary CV momentum integral `accum_face_flux` uses central `0.5*(u_in+u_out)` without Rhie–Chow velocity interpolation or outer-face viscous stresses, creating an $O(\Delta x_{\text{outer}})$ offset relative to the discrete upwind+viscous solver momentum balance; as the grid refines (`28^3 -> 36^3 -> 46^3 -> 58^3`), `outer_cv_cd` converges monotonically toward `CD_surf` (`2.33 -> 2.00 -> 1.77 -> 1.37`, `diff 138.9% -> 33.6%`), while the controlled wing medium/fine grids agree closely (`0.26%` / `4.09%`).

### 8.3 Quantity-Specific Subsonic Wing Qualification Summary (`S_ref = 0.648`)
- `subsonic_wing_controlled_cl` (`CL = 0.382181, 0.390593, 0.396393`): **`passed = true`** (`monotone_convergent`, $p_{\text{obs}} = 1.4621$, `GCI = 4.0750%`, `blocker_reason = ""`; `physical_validation_ok = false`).
- `subsonic_wing_controlled_cd` (`CD = 0.106583, 0.107360, 0.098404`): **`passed = false`** (`oscillatory`, `blocker_reason = "spatial_requirements_failed"`).
- `subsonic_wing_controlled_cm` (`CMy = -0.014698, -0.007835, -0.007257`): **`passed = true`** (`monotone_convergent`, `GCI = 0.9200%`, `blocker_reason = ""`).

### 8.4 Full Post-Edit Verification Receipts
- Fast MMS/V&V diagnostics (`ctest_mms_vv --diag-fast`: `FORCE_CHANNEL passed=1`, `CUTCELL_OP passed=1`, `DIRECT_CFD passed=1`) and JSON export (`--dump-wing-json docs/review/vv_after_phase_external_flow.json`): **EXITED `0`**.
- Standalone `packages/engineering-core` CTest (`ctest --test-dir packages/engineering-core/build --output-on-failure`): **`15/15` passed (`626.58 s`; `engineering_mms_vv` `582.37 s`)**.
- Native Release desktop build + CTest (`apps/native/build`, Release): **`16/16` passed (`729.01 s`; `native_cad_tests` `123.37 s`, `engineering_mms_vv` `553.13 s`)**, including Test #23 Laminar vs SST metadata checks.
- Native GUI smoke runs (`--smoke-test`, `--smoke-test --no-python`, `--viscous-cfd --no-python --smoke-test`, `--nonlinear-fea --no-python --smoke-test`): **all 4 exited `0`**.
- Python suites: full `python -m pytest -q` exited **`0`** at `[100%]` (zero failures); `tests/cad tests/integration/test_project_assets.py -ra -q` exited **`0`** (`s.sss......ss.sssss......`, `15` optional `cadquery` skips); worker lifecycle suite (`-o addopts='' -ra -s`) **`19 passed, 2 skipped in 3.40 s`** (optional `cadquery`).
- Governance scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **all 5 exited `0`**.
- Frozen review JSONs (`docs/review/vv_after_phase_geo.json`, `docs/review/vv_after_phase_operator.json`, `docs/review/vv_after_phase_steady.json`): **unmodified**.
- All 20 registered external datasets remain `DEVELOPMENT`; physical custodian/reviewer gates remain open.

---

## 9. Aerodynamic Force-Balance Integrity & Final CFD Handoff (`040f97d` -> HEAD)

Building on Sections 1–8 (`040f97d7713549da5c2656e3419b6b84b14e926b`, CI [`47754676674`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47754676674)) while keeping historical review JSONs ([`vv_after_phase_geo.json`](vv_after_phase_geo.json), [`vv_after_phase_operator.json`](vv_after_phase_operator.json), [`vv_after_phase_steady.json`](vv_after_phase_steady.json), and [`vv_after_phase_external_flow.json`](vv_after_phase_external_flow.json)) strictly frozen and untouched, this bounded engineering task isolates the cause of the sphere outer control-volume (CV) force disagreement, repairs the CV integration contract, exposes discrete vs. physical force balances and interior discretization defects, and enforces all-grid qualification and non-asymptotic order detection across [`vv_after_phase_force_balance.json`](vv_after_phase_force_balance.json).

### 9.1 Outer Control-Volume Audit Root Causes & Repairs (`viscous_3d_cfd.hpp/.cpp`)
1. **Six Repaired Control-Volume Integration Defects:**
   - Removed artificial normal-velocity zeroing (`slip_zero_vn` on Y/Z outer boundaries), which omitted lateral convective momentum efflux across Y/Z CV faces.
   - Added full Newtonian viscous stress tensor tractions $\int_{\Gamma} (\mu_{\text{eff}}(\nabla \mathbf{u} + \nabla \mathbf{u}^T) \cdot \mathbf{n})\,dA$ across all six CV faces.
   - Replaced arithmetic unweighted neighbor averaging with exact stretched-grid distance-weighted face interpolation $w_{\text{in}} = h_{\text{out}} / (h_{\text{in}} + h_{\text{out}})$.
   - Projected stored Poisson-corrected Rhie–Chow face fluxes (`phi_xp..phi_zm`) consistently at solver exit, reducing discrete CV mass imbalance to $\le 5.97\times 10^{-5}\text{ kg/s}$ across all 4 sphere grids.
   - Restricted `body_fx/y/z` integration strictly to the enclosed CV interior cells `[i0,i1) x [j0,j1) x [k0,k1)` (excluding boundary ghost layers `0` and `n-1`).
   - Added fail-closed `DiagnosticState` (`Available`, `Unavailable`, `NotApplicable`, `Invalid`) refusing open/missing-face boxes, inverted normals, solid/cut-cell CV boundary intersections, unenclosed immersed bodies, nonfinite fields, and explicit source-region mismatches (`evaluate_control_volume_force_balance(...)`).
2. **Dual Discrete vs. Physical Diagnostics & Interior Defect Decomposition (No Primary Solver Tuning):**
   - Exposed BOTH **Discrete FVM balance** (`disc_cv_*`, using projected $\dot{m}_{\text{RC}}$ and scheme velocity) AND **Independently reconstructed physical balance** (`phys_cv_*`), plus near-body `tight_cv_report`, vector discrepancies ($\Delta\mathbf{F}, \varepsilon_F, \varepsilon_F^*$), `interior_cell_mom_residual_sum_n`, and `interior_noncons_mom_defect_n`.
   - Displayed `Force Balance CV [status]` (`eps_phys*`, `eps_disc*`, `m_net_phys`, `m_net_disc`) in `apps/native/src/engineering_suites_ui.cpp`.
3. **Analytical CV Verification Tests A–F (`run_force_and_channel_verification`, `ctest_mms_vv --diag-fast`):**
   - All `6` analytical CV suites pass: **A** uniform freestream zero force (`< 1e-11 N`), **B** `+1000 Pa` constant pressure offset invariance (`< 1e-10 N`), **C** hydrostatic linear pressure-gradient vs body-force balance on nonuniform stretched grid, **D** Couette individual face viscous tractions (`< 1e-12` analytical + `< 2%` solved channel), **E** Poiseuille body-force vs top/bottom wall shear balance (`< 2%`), and **F** `6/6` invalid CV surface rejections.

### 9.2 Controlled $Re_D = 100$ Sphere Force-Balance Decomposition ([`vv_after_phase_force_balance.json`](vv_after_phase_force_balance.json))
- **Repaired Outer CV vs. Historical Baseline (`surface_cd`, `margin=1` box):**
  - `28x22x22`: `surf_CD = 0.976029` | prior baseline `2.33178` (`138.905%`) -> repaired `outer_phys_CD = 1.284470` (`31.602%`, `eps* = 0.3084`), `outer_disc_CD = 1.501340` (`53.821%`), `m_phys = 3.127e-3 kg/s`, `m_disc = -5.650e-7 kg/s`, `tight_CD (margin=2) = 1.20332` (`23.287%`), `res_sum_x = +7.306e-5 N`, `noncons_x = -8.325e-3 N`.
  - `36x28x28`: `surf_CD = 0.990710` | prior baseline `1.99814` (`101.687%`) -> repaired `outer_phys_CD = 1.157490` (`16.834%`, `eps* = 0.1668`), `outer_disc_CD = 1.332910` (`34.541%`), `m_phys = 2.581e-3 kg/s`, `m_disc = +2.429e-7 kg/s`, `tight_CD = 1.15367` (`16.449%`), `res_sum_x = -9.638e-6 N`, `noncons_x = -5.366e-3 N`.
  - `46x34x34`: `surf_CD = 1.032660` | prior baseline `1.76624` (`71.037%`) -> repaired `outer_phys_CD = 1.093350` (`5.877%`, `eps* = 0.0607 > 0.05`), `outer_disc_CD = 1.232700` (`19.371%`), `m_phys = 2.031e-3 kg/s`, `m_disc = -1.062e-5 kg/s`, `tight_CD = 1.10980` (`7.470%`), `res_sum_x = +9.715e-5 N`, `noncons_x = -3.239e-3 N`.
  - `58x44x44`: `surf_CD = 1.024730` | prior baseline `1.36929` (`33.625%`) -> repaired `outer_phys_CD = 0.787326` (`23.167%`, `eps* = 0.2374`), `outer_disc_CD = 0.905671` (`11.619%`), `m_phys = 1.716e-3 kg/s`, `m_disc = -5.966e-5 kg/s`, `tight_CD = 1.10122` (`7.465%`), `res_sum_x = +3.272e-3 N`, `noncons_x = -1.402e-3 N`.
- **Nested CV Margin Ablation on `28x22x22` & Exact Root Cause:** `margin=1` (`31.602%`) -> `margin=2` (`50.777%`) -> `margin=3` (`47.724%`) -> `margin=4` (`27.728%`) -> `margin=5` (**`CD = 0.975702`, `0.033%` diff, `eps* = 0.0005`**). Near the body (`margin=5`), surface and CV drag match to `0.033%`; the remaining outer-annulus discrepancy is caused by the primary solver's non-conservative `(u.grad)u` convection, non-telescoping cell-centered `grad(p)` on stretched cells, and arithmetic vs. Rhie–Chow face velocity interpolation, NOT by the force integration kernel.
- **1000 Pa Gauge Invariance (`28x22x22`):** `surface dCD = 9.859e-13`, `outer_cv_phys dCD = 2.323e-12`, `outer_cv_disc dCD = 2.323e-12`.
- **Honest External Reference Status:** Johnson & Patel (1999) $Re_D=100$ (`doi:10.1017/S0022112098003206`, commonly cited $C_D \approx 1.08$) remains an indicative `DEVELOPMENT` literature reference (paywall-restricted PDF not directly retrieved); our solver achieves `4/4` iterative convergence (`1.03266` on `46x34x34`, `1.02473` on `58x44x44`) but fails both spatial convergence and outer force-balance consistency.

### 9.3 All-Grid Qualification & Non-Asymptotic Order Integrity (`verification_vv.cpp`)
- `qualify_3grid_viscous_study` + `apply_3grid_viscous_gates_and_qualify` now check geometry errors (`nonfinite`), conservation, required `DiagnosticState::Available`, and `force_balance_consistent` ($\varepsilon_F^* \le 0.05$) across ALL three grids (`coarse`, `medium`, `fine`), failing negative tests 13–17 in `test_mms_vv.cpp` Section 1b (`17/17` total).
- When `observed_order_p > 2.5` (`MAX_PLAUSIBLE_ORDER_P`), the raw $p_{\text{obs}}$ and raw GCI are preserved transparently while marking `asymptotic_range_verified = false` and failing `spatial_requirements_ok` (`asymptotic_order_out_of_theoretical_range`).
- **Updated Qualification Outcomes in [`vv_after_phase_force_balance.json`](vv_after_phase_force_balance.json) (`physical_validation_ok = false`):**
  - `subsonic_wing_controlled_cl`: **`passed = true`** (`CL = 0.382181, 0.390593, 0.396393`, `p_obs = 1.46213`, `GCI = 4.07503%`, `eps*_phys = 0.007210`, `eps*_disc = 0.011371`).
  - `subsonic_wing_controlled_cd`: **`passed = false`** (`oscillatory`, `blocker_reason = "spatial_requirements_failed"`).
  - `subsonic_wing_controlled_cm`: **`passed = false`** (`CMy = -0.0146976, -0.00783525, -0.00725661`, raw `p_obs = 9.74429`, raw `GCI = 0.920024%`, `asymptotic_range_verified = false`, `blocker_reason = "asymptotic_order_out_of_theoretical_range"`).
  - `sphere_re100_laminar`: **`passed = false`** (`monotone_divergent`, `blocker_reason = "force_balance_consistency_failed; spatial_requirements_failed"`).
  - **CQUAD8 Structural Check (`nafems_le1_membrane`):** Preserves `err = 2.52331% < 5.0%` (`passed = true`) after explicitly populating `geometry_diag_status`, `mass_cons_diag_status`, `momentum_cons_diag_status = Available`, and `force_balance_status = NotApplicable`.

### 9.4 Full Post-Edit Verification Receipts
- Fast MMS/V&V diagnostics (`ctest_mms_vv --diag-fast`: `FORCE_CHANNEL passed=1 [unif=1 lin=1 mom=1 wind=1 ref=1 cou=1 poi=1 cvA=1 cvB=1 cvC=1 cvD=1 cvE=1 cvF=6/6]`, `CUTCELL_OP passed=1`, `DIRECT_CFD passed=1`) and JSON export (`--dump-force-balance-json docs/review/vv_after_phase_force_balance.json`): **EXITED `0`**.
- Standalone `packages/engineering-core` CTest (`ctest --test-dir packages/engineering-core/build --output-on-failure`): **`15/15` passed (`267.34 s`; `engineering_mms_vv` `238.77 s`)**.
- Native Release desktop build + CTest (`apps/native/build`, Release): **`16/16` passed (`348.99 s`; `native_cad_tests` `84.49 s`, `engineering_mms_vv` `236.81 s`)**.
- Native GUI smoke runs (`--smoke-test`, `--smoke-test --no-python`, `--viscous-cfd --no-python --smoke-test`, `--nonlinear-fea --no-python --smoke-test`): **all 4 exited `0`**.
- Python suites: full `python -m pytest -q` exited **`0`** at `[100%]` (zero failures); `tests/cad tests/integration/test_project_assets.py -ra -q` exited **`0`** (`s.sss......ss.sssss......`, `15` optional `cadquery` skips); worker lifecycle suite (`-o addopts='' -ra -s`) **`19 passed, 2 skipped in 4.65 s`** (optional `cadquery`).
- Governance scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **all 5 exited `0`**.
- Frozen historical review JSONs (`docs/review/vv_after_phase_geo.json`, `docs/review/vv_after_phase_operator.json`, `docs/review/vv_after_phase_steady.json`, `docs/review/vv_after_phase_external_flow.json`): **unmodified**.
- All 20 registered external datasets remain `DEVELOPMENT`; physical custodian/reviewer gates remain open.

---

## 10. Phase 6A: Structural Load Integrity, Elastic Equilibrium & FEA Verification (`745cd40` -> HEAD)

Building on Sections 1–9 (`745cd403b374b492e3f4a72ccc12b532dd9c8f60`, previous CI [`47771314803`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47771314803)) while keeping all five historical CFD review JSONs ([`vv_after_phase_geo.json`](vv_after_phase_geo.json), [`vv_after_phase_operator.json`](vv_after_phase_operator.json), [`vv_after_phase_steady.json`](vv_after_phase_steady.json), [`vv_after_phase_external_flow.json`](vv_after_phase_external_flow.json), and [`vv_after_phase_force_balance.json`](vv_after_phase_force_balance.json)) strictly frozen and untouched, and preserving open CFD aerodynamic limitations (`sphere_re100_laminar`, `subsonic_wing_controlled_cd`, `subsonic_wing_controlled_cm`) explicitly `UNQUALIFIED`, Phase 6A audits and repairs structural mechanics load transfer, elastic equilibrium, element quality, constitutive applicability, and failure reporting across [`vv_after_phase_6a_structural.json`](vv_after_phase_6a_structural.json).

### 10.1 Repaired Phase 6A Structural Defects & Formulation Contracts
1. **Fabricated Surface Pressure & Double-Counted / Arbitrarily Scaled Loads (`nonlinear_fea.cpp`, `conformal_volume_mesher.cpp`, `app_workbench.cpp`):**
   - Removed the hardcoded `-0.45` `tri_cp` synthetic fallback, simultaneous addition of surface pressure + spanwise lift + ungrounded inertial forces, arbitrary `max(1.0, g_scale) / 4.5` lift scaling, `0.12` gravity multiplier, and `std::max(0.0, g)` clamp (negative-`g` load factors now act cleanly in the signed direction).
   - Introduced explicit `StructuralLoadSource` (`ExplicitNodalAndBodyLoads`, `CfdSurfacePressure`, `IntegratedForceElliptical`, `SyntheticTeachingDemo`) and `CfdLoadProvenance` (`source_design_rev_hash`, `expected_design_rev_hash`, `dynamic_pressure_pa`, `cfd_qualified`), rejecting missing `tri_cp` or stale revision mismatches fail-closed and transferring surface tractions via a moment-conserving 4x4 minimum-norm projector (`distribute_point_load_moment_conserving`).
2. **Signed Gauss-Point Jacobians & Rigid-Body / BC Validation (`conformal_volume_mesher.cpp`, `fea_enterprise_pro.cpp`, `advanced_fea_adjoint.cpp`, `nonlinear_fea.cpp`):**
   - Removed `std::abs(detJ)` masking in `compute_h8_ke_me`, `compute_tet4_ke`, `compute_quad8_shell_ke`, `tet10_shape_grad_xyz`, and repaired an inverted right-hand winding tet (`{2,5,7,6}` -> `{2,7,5,6}`) in `solve_c3d10_patch_test`. All Gauss points require strictly positive `detJ > 1e-18`.
   - Added connected-component 6-mode rigid-body Gram eigenvalue checking (`analyze_rigid_body_constraints_3d`) and conflicting Dirichlet checks (`CONFLICTING_BOUNDARY_CONDITIONS`), rejecting unconstrained, collinear, or partially constrained multi-component meshes unless explicitly permitted.
3. **Partitioned SPD Skyline $L D L^T$ Equilibrium, J2 Consistent Tangent & Honest Clamps/Residuals (`conformal_volume_mesher.cpp`, `nonlinear_fea.cpp`, `fea_enterprise_pro.cpp`):**
   - Replaced unreliable small-system iterative PCG stagnation (e.g., thin composite wings stalling at `res=0.0156` masked by `< 0.08`) with sparse CSR symmetric skyline $L D L^T$ + iterative refinement (`solve_spd_skyline_ldlt_csr`) for $n \le 2500$, exact free-DOF residual verification (`final_post_update_res_ratio <= nr_tol`), partitioned reaction force/moment recovery, and Gauss-vs-global strain-energy checks.
   - Repaired J2 radial-return consistent tangent operator in `nonlinear_fea.cpp` (eliminating double softening) and augmented-Lagrangian non-collinear bolt contact in `solve_multistep_nonlinear_fea`. Displacement clamping (`clamp_activations > 0`) now forces `!valid`, `!converged`, and `DISPLACEMENT_CLAMP_TRIGGERED`.
4. **Honest Stress Separation, Failure Criteria, Creep Applicability & Non-Fluid CQUAD8 Classification (`nonlinear_fea.cpp`, `fea_enterprise_pro.cpp`, `verification_vv.cpp`, `engineering_suites_ui.cpp`):**
   - Separated raw Gauss-point VM, element-averaged VM, and nodal-extrapolated contour VM across results and UI.
   - Removed fabricated `ilss = vm * 0.14`, fake `fpf = 1.5 / lpf = 1.875` defaults (`NaN` + `FIRST_PLY_FAILURE_NOT_OBSERVED_WITHIN_TESTED_RANGE` / `UNAVAILABLE_3D_TRANSVERSE_ILSS_NOT_MODELED_BY_2D_CLT`), and arbitrary zero-stress FoS caps (`UNBOUNDED_ZERO_EQUIVALENT_STRESS` / `UNAVAILABLE_MISSING_YIELD_STRENGTH`).
   - Marked Norton creep `> 5%` in `solve_external_fea_deck` as `!creep_within_small_strain_regime` and `!model_within_applicability`.
   - Renamed `nafems_le1_membrane` to `"Rectangular_Mindlin_CQUAD8_vs_Navier_Plate"` with `mass_cons_diag_status = NotApplicable`, `momentum_cons_diag_status = NotApplicable`, and `NaN` fluid conservation fields (replacing previously hardcoded `0.0` values).

### 10.2 Phase 6A Analytical, Refinement & Negative Verification Results ([`vv_after_phase_6a_structural.json`](vv_after_phase_6a_structural.json))
- **Uniform Axial Bar (`L=1 m, A=1e-4 m^2, E=200 GPa, F=1000 N`):** `disp = 0.05 mm` (exact `0.05 mm`), `VM = 10.0 MPa` (exact `10.0 MPa`), `R_x = -1000 N`, energy discrepancy `4.67e-14 J`.
- **Distorted H8 Constant-Strain Affine Patch Test:** Max nodal displacement error `4.34e-19 m`.
- **Slender Rectangular Cantilever (`L/h = 20`, 3-grid refinement `12x2x2 -> 24x3x3 -> 40x3x3`):** Raw displacements `[0.431456, 0.705347, 0.813281] mm` vs Euler–Bernoulli `0.914286 mm` / Timoshenko `0.916110 mm` (`[52.90%, 23.01%, 11.22%]` Timoshenko error — monotonic shear-locking relief preserved without artificial scaling).
- **Gravity, Rotation Invariance & Heterogeneous 2-Material Solid:** Mass error `1.49e-13 kg`, gravity reaction error `2.37e-10 N`, rigid-rotation displacement difference `1.83e-10%`, shifted composite CoM exact.
- **Closed-Body Uniform Pressure (`-p*n`) & Manufactured Wing CFD Load Transfer:** Closed box/wing net force `4.37e-11 N` / `1.76e-12 N`; CFD-to-FEA transfer force error `4.55e-13 N`, moment error `1.49e-13 N-m`.
- **Cauchy vs Principal Stress Invariants & CQUAD8 Navier Shell (`3x2 -> 6x4 -> 12x8`):** Triaxial/shear/hydrostatic VM exact to `< 1e-10`; CQUAD8 Mindlin error `[7.41707%, 2.52283%, 2.06978%]` (`trunc_diff = 2.016e-7 mm`, fluid conservation `NotApplicable`).
- **14/14 Mandatory Negative Fail-Closed Tests Passed:** Invalid `E <= 0`, invalid `nu`, inverted hex, zero-volume geometry, unconstrained/collinear/disconnected rigid body, conflicting Dirichlet BCs, missing `tri_cp`, stale CFD revision hash, `NaN` loads, failed linear solve, triggered displacement clamp, missing yield strength (`FoS = NaN`), large-strain creep (`> 5%`), and unobserved composite FPF/LPF/ILSS (`NaN`).

### 10.3 External Literature & Code References Checked
- **MFEM** ([`mfem.org`](https://mfem.org), BSD-3-Clause, `ex2.cpp` linear elasticity weak form and Voigt bilinear assembly patterns).
- **NAFEMS Background Documents / Standard Benchmarks** (NAFEMS LE1 elliptic membrane vs Mindlin–Reissner Navier series Series classification; constant-strain MacNeal–Harder patch test formulation).
- **NASA-STD-7009B** (Standard for Models and Simulations — separation of code verification, solution verification, constitutive applicability, and external physical validation).

### 10.4 Observed Post-Edit Verification Receipts (Final Tree)
- Phase 6A suite (`ctest_mms_vv --structural-fast`) and JSON export (`--dump-structural-json docs/review/vv_after_phase_6a_structural.json`): **`STRUCTURAL_PHASE6A passed=1 ... neg=14/14` (`exit 0`)**.
- Standalone `packages/engineering-core` Release CTest (`ctest --test-dir packages/engineering-core/build --output-on-failure`): **`15/15` passed (`271.74 s`; `engineering_mms_vv` `244.61 s`)**.
- Native Release desktop build + CTest (`apps/native/build`, Release): **`16/16` passed (`351.68 s`; `native_cad_tests` `85.49 s`, `engineering_mms_vv` `239.06 s`)**, including Test #24 conformal CFD provenance & stale-hash rejection.
- Native GUI smoke runs (`--smoke-test`, `--smoke-test --no-python`, `--viscous-cfd --no-python --smoke-test`, `--nonlinear-fea --no-python --smoke-test`): **all 4 exited `0`**.
- Python suites: full `python -m pytest -q` exited **`0`** at `[100%]`; `tests/cad tests/integration/test_project_assets.py -ra -q` exited **`0`** (`15` optional `cadquery` skips); worker lifecycle suite (`-o addopts='' -ra -s`) **`19 passed, 2 skipped in 4.45 s`**.
- Governance scripts (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`): **all 5 exited `0`**.
- Historical CFD JSONs (`vv_after_phase_geo/operator/steady/external_flow/force_balance.json`): **unmodified**.
- Physical wind-tunnel/flight validation & multi-PC hardware gates remain `DEVELOPMENT` / open (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`–`P0D-032`).

---

## 11. Original Phase 1: Baseline Recovery & Audit Close-Out (`4b28942` -> HEAD)

Building on Section 10 (`4b2894285955713823f883f4a13d2481ae0450b2`, CI [`47786697361`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47786697361)) without modifying solver source code, frozen review JSONs, or Electrophysics Lab, the complete Phase 1 baseline recovery, planning reconciliation, twelve-phase crosswalk, defect classification (A–E), and confirmed Phase 2 entry state are recorded in [`PHASE_1_BASELINE_CLOSEOUT.md`](PHASE_1_BASELINE_CLOSEOUT.md):
- **Canonical registry reconciled (`tasks.json`):** `150` tasks (`81` done, `69` todo, `next_build_task = P0D-018`; `70` sources, `20` `DEVELOPMENT` campaigns), with explicit disclosure of stale pointers (`AGENTS.md:86`, `WORKSPACE.md:10`), early deliverables (`P1-002..P4-006`, CFD, Phase 6A) vs pending gates behind `P0D-032`, and future stage ordering differences (`1->3->4->2` vs `1..12`).
- **CFD & Phase 6A credited & scoped:** All 5 CFD JSONs and `vv_after_phase_6a_structural.json` preserved verbatim; cantilever Timoshenko errors (`52.9035% -> 23.0062% -> 11.2245%`) strictly classified as refinement regression evidence rather than universal structural accuracy.
- **Phase 2 entry findings confirmed from code (`project.py`, `project_workflow.py`, `project.schema.json`, `worker_ipc.cpp`, `menus_and_panels.cpp`, `app_workbench.cpp`, `lab_project.py`):** Deterministic `uuid5` project IDs, `.aerolab-recovery`/`.local/recovery` shared-directory snapshot overwrite collisions, 4-vs-15 vehicle-family schema restrictions, 2-literal `Experiment.backend_id` restriction, and native flat JSON vs structured `EngineeringProject` `1.0` schema divergence.

---

## 12. Original Phase 2: Universal Engineering Document Architecture (`0649869` -> HEAD)

Building cleanly on Section 11 (`06498698aed181bd755a24c296f6ba53bc60d703`, CI [`47814352482`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47814352482)) while keeping frozen WP1–WP3 `1.0` contracts (`docs/contracts/wp1-wp3-1/`), historical CFD/FEA review JSONs, numerical solvers, and Electrophysics Lab completely untouched:

1. **Authoritative `document_version = "2.0"` Schema & Contract (`aeroforge.engineering_document.v2`):**
   - Added [`packages/shared-schemas/aeroforge_schemas/document_v2.py`](../../packages/shared-schemas/aeroforge_schemas/document_v2.py), exported JSON schema [`docs/contracts/phase2-doc-v2/document_v2.schema.json`](../contracts/phase2-doc-v2/document_v2.schema.json), and pure C++20 [`lab::engineering_document`](../../packages/engineering-core/include/lab/engineering_document.hpp) ([`src`](../../packages/engineering-core/src/engineering_document.cpp)).
   - Lossless migration across `0.1`, `1.0`, `native-flat-1.x`, and `2.0`, plus reversible `export_v2_to_v1` preserving frozen `1.0` tools (`scripts/export_contracts.py --check` green).
2. **Strict RFC 8259 Parser & Cross-Language RFC 8785 JCS + SHA-256 Parity:**
   - Replaced fragile substring `find_val` scanning in `apps/native/src/worker_ipc.cpp` (`WorkerIPC::load_project_payload_json` -> `WorkerIPC::load_document_v2_json`) with strict RFC 8259 parsing (rejecting duplicate keys, truncated inputs, trailing tokens, `NaN`/`Infinity`, invalid escapes/surrogates, overflow, and depth `> 128`).
   - Verified byte-for-byte RFC 8785 JCS (UTF-16 code-unit sorting + ES6 IEEE-754 shortest number serialization) and SHA-256 parity between Python and C++20 against frozen [`jcs_golden_vectors.json`](../../tests/fixtures/phase2_documents/jcs_golden_vectors.json).
3. **Independent UUIDv4 Identity, Classification & Domain Separation:**
   - Replaced deterministic `uuid5` generation in [`project_workflow.py`](../../packages/desktop_worker/project_workflow.py) with RFC 9562 UUIDv4 (`uuid.uuid4()` / `BCryptGenRandom` / `/dev/urandom`); added Save Copy (preserves ID) and Fork (new project + revision UUIDv4 with `forked_from_*` lineage).
   - Separated vehicle categories from non-vehicle templates/benchmarks (`design_template`, `benchmark_preset`), reusable `part_definitions` from placed cycle-free `instances` (`wxyz` active Hamilton unit quaternions), and cyclic mechanical/electrical graphs from containment hierarchies; segregated `presentation_preferences` from `engineering_input_sha256` and preserved previously omitted `fuselage_*`, `composite_layup`, `control_graph`, `boundary_conditions`, `inserted_parts[].rot_deg`, and unknown historical `experiment.backend_id` strings.
4. **Transactional Persistence, Symlink-Safe Assets, Isolated Recovery & Dependency Invalidation:**
   - Implemented unique-temp + `FlushFileBuffers`/`fsync` + `ReplaceFileW`/`MoveFileExW`/`rename` atomic writes (`lab::atomic_write_file`) with deterministic fault-injection verification; blocked `..` traversal, symlinks, and Win32 reparse points/junctions in [`project_assets.py`](../../apps/api/app/services/project_assets.py) and `lab::verify_safe_relative_asset_path`.
   - Isolated recovery snapshots and version histories by `project_id` UUID across C++ (`--no-python` compatible) and Python, updated [`PHASE_1_BASELINE_CLOSEOUT.md`](PHASE_1_BASELINE_CLOSEOUT.md) crosswalk IDs (`80/80` valid), documented all fields and 17 frozen fixtures in [`PHASE_2_FIELD_INVENTORY_AND_FIXTURES.md`](PHASE_2_FIELD_INVENTORY_AND_FIXTURES.md) and [`PHASE_2_DOCUMENT_ARCHITECTURE_REPORT.md`](PHASE_2_DOCUMENT_ARCHITECTURE_REPORT.md).

---

## 13. Original Phase 2 Final Acceptance Correction (`7e5f5b1` -> HEAD)

Building on Section 12 (`7e5f5b1ee7d07f8614725b0db2654dc1d1a0736c`, CI [`47855092461`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47855092461)) to resolve every data-loss, export-mutation, recovery, history-immutability, and C++/Python schema parity gap documented in [`PHASE_2_DOCUMENT_ARCHITECTURE_REPORT.md`](PHASE_2_DOCUMENT_ARCHITECTURE_REPORT.md):

1. **Authoritative V2 Surgical Merge & Asset Staging (`worker_ipc.cpp`, `app_workbench.cpp`, `cad_mesh_builder.cpp`):**
   - Replaced lossy full-rebuild serialization with authoritative V2 document backing + baseline diff merge (`has_authoritative_doc`, `authoritative_doc`, `baseline_owned_state`), preserving `geometry.assets`, `legacy_parts`, `legacy_rotors`, unreferenced `part_definitions`, `geometry_asset_id`, `parent_instance_id`, exact `q`/`-q` signs, `bodies[].parent_body_id`, `electrical_connections`, `experiment.parameters`, `evidence_records[].metrics`/`artifacts`, and unedited optional sections verbatim.
   - Added `stage_document_assets_cpp` across save, copy, fork, version snapshot, and recovery staging, plus hierarchical SE(3) composition (`compose_transform_wxyz`, `compute_assembly_world_transforms`) in C++20 and `cad_mesh_builder.cpp`.
2. **Fail-Closed V1 Export Contract & Cross-Language Parity (`document_v2.py`, `engineering_document.cpp`):**
   - Preserved `"helicopter"` cleanly in `V1_SUPPORTED_FAMILIES`, refused lossy V1 exports via `LegacyExportIncompatibilityError` unless `allow_lossy=True` (without mutating the caller document), synced `WorkplaneV2.picked_face_id`, `FreeformFeatureV2.target_indices`, `PresentationPreferencesV2.section_cut`, `allow_inf_nan=False`, and `blades >= 0` across Pydantic/JSON Schema and `validate_v2_document_strict`.
3. **Generation-Staged Atomic Recovery & Immutable Version History (`project_workflow.py`, `engineering_document.cpp`, `app_workbench.cpp`):**
   - Implemented `gen_00000N/` atomic recovery commits with asset staging, deterministic fault hooks, session conflict checks, strict fail-closed manifest/digest/asset verification, explicit `SaveStatus` (`PartialRecoveryFailed`) propagation, and immutable `versions/<pid>/` write guards.
4. **Verified Post-Edit Local Receipts (`win32`, Python `3.11.9`, Release C++20):**
   - Standalone `packages/engineering-core/build`: **`16/16` passed (`611.71 sec`)**.
   - Native Release desktop `apps/native/build`: **`17/17` passed (`724.85 sec`; `native_cad_tests` `92.15 sec` incl. Tests A–K)**.
   - Four `AerodynamicsLab.exe --smoke-test` runs: **all 4 exited `0`**.
   - Full `python -m pytest -q`: **`1522 passed, 23 skipped`** (all skips optional `cadquery`).
   - Phase 2 & project suites (`-ra`): **`32 passed in 97.58s`**; worker lifecycle (`-ra`): **`19 passed, 2 skipped in 3.30s`**; governance checks (`export_contracts`, `reconcile_registry`, `check_master_plan`, `build_scientific_dossier`, `generate_capability_matrix`, `sync_issue_checklists`): **all 6 exited `0`**.
   - Phase 3+ and physical validation gates (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`, `P0D-022`) remain honestly open.

---

## 14. Original Phase 3: Professional CAD, Geometry and Assemblies (`5ec370c` -> HEAD)

Building on Section 13 (`5ec370cd348d533b4c556be4b5d1155b5eda5c23`, CI [`47881787382`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47881787382)) while preserving frozen WP1–WP3 `1.0` contracts (`docs/contracts/wp1-wp3-1/`), historical `vv_after_phase*.json` files, existing CFD/FEA solver implementations, and Electrophysics Lab isolation, detailed in [`PHASE_3_CAD_GEOMETRY_REPORT.md`](PHASE_3_CAD_GEOMETRY_REPORT.md):

1. **Narrow Phase 2 Entry Safeguard (`engineering_document.{hpp,cpp}`, `app_workbench.cpp`, `project_workflow.py`):**
   - Added `ScopedProjectLock` (process mutex + OS file lock with `std::shared_ptr<std::mutex>` keepalive destroyed after `unique_lock`), `check_project_write_conflict_cpp`, unique staging recovery snapshot promotion (`.s<pid>_<seq>` / `.staging_<pid>_<uuid8>`), Win32 `\\?\` extended-length path helpers (`to_win32_long_path`, `create_directories_long_safe`, `remove_all_long_safe`) + `1500 ms` sharing/access-denied retries so stale/concurrent writers and deep (>270 char) Windows paths succeed cleanly without corrupting primary files or `gen_*` recovery directories.
2. **Preview vs Authoritative Geometry, Sketch Classification & Continuity (`cad_types.hpp`, `cad_mesh_builder.cpp`, `freeform_sketch_cad.cpp`, `freeform_cad.py`, `class_a_surfacing.py`, `part_designer.py`):**
   - Isolated responsive bounding-box previews (`GeometryValidityStatus`, zeroed authoritative custom mass when `Pending`/`ApproximatePreview`/`Failed`, `last_valid_*` snapshot retention + restoration, `design_rev_hash` stale OCCT checks, and `reject_preview_custom_geometry_for_solver` refusal on CFD/FEA launchers).
   - Fixed the `normalize_workplane({"preset": "XY"})` 90-degree X/Y axis rotation defect; added 5-way sketch constraint classification (`UnderConstrained`, `FullyConstrained`, `RedundantlyConstrained`, `Inconsistent`, `Singular`) via central-difference column-pivoted QR (C++) and normalized SVD rank (Python) while preserving last valid geometry on failure; disclosed `ShapeFix_Shape` deltas; enforced G2 curvature jump verification in Class-A surfacing; and computed per-vertex UV/triangle normals.
3. **Topological History, SE(3) Assembly Orientation, Mates & Exchange (`freeform_cad.py`, `cad_mesh_builder.cpp`, `mechanical_mates.{hpp,cpp,py}`, `live_aero_vlm_cad.cpp`, `viewport_post_and_sharing.cpp`):**
   - Routed OCCT Booleans through `BRepAlgoAPI_Fuse`/`BRepAlgoAPI_Cut` history tracking (`Modified`, `Generated`, `IsDeleted`, face splits `::splitK`, merges, and `AMBIGUOUS_*` / `DELETED_UNRESOLVED` flags).
   - Applied full active Hamilton `wxyz` quaternion rotation to `inserted_parts` vertices and normals (`transform_scene_range_se3`), removed silent authoritative dimension clamps, added mate closing-loop residual & disconnected-body checks, and added explicit AP214 STEP length unit export/import scaling (`SI_UNIT(.MILLI.,.METRE.)` etc.) and Section 19 A–F / Section 20 Boolean / Section 14 SE(3) / Benchmark200 & 2000 tests.
4. **Verified Local Receipts (`win32`, Release C++20, `CadQuery 2.8.0 / OCP 7.9.3.1`):**
   - Native Release `apps/native/build`: **`17/17 passed` (`363.58 sec`; `native_cad_tests` `106.17 sec`; `Benchmark200` `build=2.0858 ms / save=39.4412 ms / open=9.5026 ms`, `Benchmark2000` `build=4.5123 ms / save=41.7108 ms / open=13.394 ms`)**.
   - Standalone `packages/engineering-core/build`: **`16/16 passed` (`275.18 sec`)**; MSVC `19.52` `native_cad_tests` + `ctest_engineering_document` passed.
   - `.local/cad-venv` CAD & assets (`tests/cad tests/integration/test_project_assets.py -ra`): **`55 passed in 127.54s` (`0 skipped`)**.
   - Full host `python -m pytest -q`: exited `0` (optional `cadquery` tests verified in `.local/cad-venv`).
   - Four `AerodynamicsLab.exe --smoke-test --no-python` runs + all 5 local governance `--check` scripts: **all exited `0`**.
   - Physical flight/bench gates (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`, `P0D-022`) and Phase 5+ remain honestly open.

---

## 15. Original Phase 4: Mathematics and Numerical Computing (`2db60d7` -> HEAD)

Building on Section 14 (`2db60d79b041f1665d1e19e5d75d5d5cb068271c`, CI [`48008360626`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/48008360626)) while preserving frozen WP1–WP3 `1.0` contracts, historical `vv_after_phase*.json` dossiers, Phases 1–3 implementations, existing CFD/FEA discretizations, and Electrophysics Lab isolation, detailed in [`PHASE_4_MATHEMATICS_NUMERICAL_COMPUTING_REPORT.md`](PHASE_4_MATHEMATICS_NUMERICAL_COMPUTING_REPORT.md):

1. **SI Dimensional Safety & Overflow-Free IEEE-754 Hygiene (`units_and_sparse.{hpp,cpp}`):**
   - Removed the silent `std::max(1e-18, mu.si())` clamp in `reynolds_number` (throwing `std::invalid_argument` on non-positive viscosity/density/length and preserving `v=0 -> Re=0`), added `KinematicViscosity`, `Energy`, `joules`, `m2_per_s`, `kinematic_viscosity`, and non-throwing `try_*` helpers.
   - Replaced naive norms/dots with LAPACK `DLASSQ`-style two-pass `vector_norm2` (preserving `NaN`/`Inf`), `vector_norm_inf`, `matrix_norm_inf`, `compute_linear_residual`, `normwise_backward_error_inf`, and exponent-separated `frexp`/`ldexp` `ScaledDot`/`scaled_cosine_magnitude`.
2. **CSR Safety, Linear SPD Pair-AMG V-Cycle & BiCGSTAB (`units_and_sparse.{hpp,cpp}`):**
   - Added `CsrMatrix::valid_assembly` / `assembly_error`, `build_from_triplets_checked`, `validate`, throwing aliasing-safe `matvec` / `matvec_checked`, and accurate `omp_threads_used` reporting (`1` when `n < 8192`).
   - Replaced nonlinear inner-CG coarse solving in `solve_cg_amg` (and exposed `apply_cg_amg_preconditioner`) with a provably linear SPD recursive pair-aggregation Galerkin V-cycle ($P^T A P$, symmetric Gershgorin-safe damped Jacobi smoothing $\omega \le \min(0.67, 1.85 / \rho_{\text{G}})$, coarsest congruence-scaled $LDL^T$ with per-row pivot check $d_i > 10^{-14} A_{ii}$, global $LDL^T$ SPD certification for `n <= 16`), operator symmetry check, mixed `(abs_tol, rel_tol)` and zero-RHS support, and independent true residual verification.
   - Hardened `solve_bicgstab` with scale-invariant cosine breakdown checks (`<= 1e-30`) and true-residual checks, and added `solve_dense_linear_checked` + `solve_dense_sym_jacobi_checked` with eigenpair residual verification.
3. **Production Caller Failure Propagation (`hpc_compute_backend.cpp`, `conformal_volume_mesher.cpp`, `fea_enterprise_pro.cpp`, `advanced_fea_adjoint.cpp`, `industrial_extensions.cpp`, `multiphysics_domain_pro.cpp`, `verification_vv.cpp`, `live_aero_vlm_cad.cpp`, `solver_upgrades_g04_g30.cpp`):**
   - Propagated `!converged || nonfinite_detected` across all sparse/dense/eigen callers, eliminated `1e-30`/`1e-18` floors in OpenCL/Schwarz CG, switched `solve_mitc4_cantilever` from `1e16` penalty (`9.3e-8` float64 residual floor) to symmetric Dirichlet BC zeroing + `rel_tol = 1e-8`, and aligned `solve_craig_bampton_cms_3d` (`rel_tol = 1e-9`).
4. **Verified Local Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - Native Release `apps/native/build`: **`17/17 passed` (`383.61 sec`)**; standalone `packages/engineering-core/build`: **`16/16 passed` (`304.87 sec`)**.
   - `ctest_amr_sparse` `12x12x12` 3D Laplacian (`n=1728, nnz=11232`): `conv=1 iters=13 rel=3.552e-11 eta=1.060e-12 ms=5.883 threads=1`; Fixture G `n=256`: `iters=33 true_rel=4.36e-12 eta=4.13e-16 max_x_rel=3.53e-15`.
   - `tests/unit/test_phase4_numerical_computing.py`: **`4 passed in 0.63s`**; full host `python -m pytest -q --tb=short`: exited **`0`**; `.local/cad-venv` core CAD & project assets (`--ignore=tests/cad/test_reusable_worker.py --ignore=tests/cad/test_worker_resources.py`): **`41 passed in 56.05s`** (unfiltered `13` worker tests refused admission with `insufficient_memory_headroom` while host free RAM was `2042 MiB`).
   - Four `AerodynamicsLab.exe --smoke-test --no-python` runs + all 5 governance `--check` scripts: **all exited `0`**.

---

## 16. Original Phase 5: Native CFD and Aerodynamics (`37dae6c` -> HEAD)

Building on Section 15 (`37dae6c8d5f0dfb96ff915044a7552f3b8b033f8`, CI [`48036777807`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/48036777807)) while preserving frozen WP1–WP3 `1.0` contracts, all historical `vv_after_phase_*.json` files, Phases 1–4 implementations, `unstructured_compressible_rans.cpp` baseline logic, and Electrophysics Lab isolation, detailed in [`PHASE_5_NATIVE_CFD_AERODYNAMICS_REPORT.md`](PHASE_5_NATIVE_CFD_AERODYNAMICS_REPORT.md) and [`vv_phase5_force_balance.json`](vv_phase5_force_balance.json):

1. **Unified Conservative Momentum & Wall Force Assembly (`viscous_3d_cfd.{hpp,cpp}`):**
   - Replaced non-conservative advective/pressure forms in `eval_cell_mom` with unified internal-face conservative assembly ($-\dot{m}_f \mathbf{u}_f - p_f \mathbf{S}_f + \boldsymbol{\tau}_f \cdot \mathbf{S}_f - \mathbf{F}_{\text{wall}} + \rho V \mathbf{b}$) using symmetric face areas $\beta_f A_f$, symmetric $\rho_f$ and $\mu_f$, symmetric $\mu_f (\nabla \mathbf{u}_f + \nabla \mathbf{u}_f^T) \cdot \mathbf{S}_f$, and shared `eval_cell_wall_force` matching Section 5 surface integration (`CellWallPatch`).
   - Unified stretched-grid face-interpolated pressure gradients (`compute_pressure_gradients` + `step (c)` `grad pp`), aligned face velocity weighting across `step (b)`/`measure_cont_stage`/`dom_div`, added two-pass stateless Rhie–Chow `d_p_rc` predictor flux consistency (preserving `2N vs N+N` checkpoint bit-identity), and added a post-correction early-exit residual check on `phys_mom_norm_l2`.
   - Eliminated the baseline Sphere $Re_D=100$ non-conservative outer-CV defect (`defect_x`: `-8.32e-3 N` -> `2.13e-17 N` on `28^3`, `-5.37e-3 N` -> `-6.08e-17 N` on `36^3`, `1.19e-16 N` on `46^3`, `-7.72e-17 N` on `58^3`).
2. **Benchmark Re-Evaluation & Provisional Reference Governance (`verification_vv.cpp`, `test_mms_vv.cpp`):**
   - Enforced rejection of any `"PROVISIONAL"` reference tag when `require_reference_comparison=true` (`provisional_reference_unverified`) across `evaluate_production_qualification`, updating all 3 Johnson–Patel entries (`1.08`) to `COMPARABLE_3D_STEADY_LAMINAR_SPHERE_JP1999_PROVISIONAL`.
   - Sphere $Re_D=100$ `CD` changed from non-conservative `p = -0.58` divergence to strictly `monotone_convergent` `1.34575 -> 1.28184 -> 1.26268` (`58^3 = 1.23159`, `GCI = 1.16%`, fine `46^3` `eps_f_star_disc = 0.0310`, `eps_f_star_phys = 0.0435`) while remaining honestly `passed = false` (`p_obs = 4.583`, coarse `28^3` CV diff `0.174`, `err = 16.91%` vs provisional `1.08`, zero parameter tuning).
   - Controlled Subsonic Wing `C_L` improved from `GCI = 4.075%` to **`1.762%`** (`0.35119 -> 0.35473 -> 0.35713`, `p_obs = 1.535`, `passed = true`, `eps_f_star_disc = 0.00425`, `eps_f_star_phys = 0.01057`); `C_D` (`monotone_divergent`), `C_{My}` (`oscillatory`), `TrueRef_Stretched`, NASA TMR `AR=3` (`INCOMPATIBLE_REFERENCE`), and Swept Transonic $M=0.84$ (`FAIL`) remain honestly flagged.
   - `CUTCELL_OP`: `CutMMS_p = 1.27897`, `SteadyNoRed_p = 1.49442`; `HYDRO` (`Reg/Stretch/Cut/Rot`): `4/4` converged in `64` iterations (`umax <= 1.015e-5`).
3. **Verified Local Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - Standalone `packages/engineering-core/build`: **`16/16 passed` (`466.92 sec`)**; Native Release `apps/native/build`: **`17/17 passed` (`698.94 sec`)**; `4/4` `AerodynamicsLab.exe --smoke-test --no-python` modes exited `0`.
   - Host `python -m pytest -v --tb=short`: **`1522 passed, 27 skipped`** (`exit 0`, `2085.71s`); `.local/cad-venv` core CAD (`41 passed`) + worker lifecycle (`21 passed`, `12 failed` with `resource_admission_refused: insufficient_memory_headroom` at `2028.1 / 15865.6 MiB` free host RAM); `5/5` governance `--check` scripts exited `0`.

---

## 17. Original Phase 6: Structural Mechanics, Materials and Thermal Physics (`c8bf759` -> HEAD)

Completed bounded Original Phase 6 review, repairs, extensions, and independent analytical/negative verification in [`PHASE_6_STRUCTURAL_MATERIALS_THERMAL_REPORT.md`](PHASE_6_STRUCTURAL_MATERIALS_THERMAL_REPORT.md) and machine-readable [`vv_phase6_structural_thermal.json`](vv_phase6_structural_thermal.json) while preserving frozen [`vv_after_phase_6a_structural.json`](vv_after_phase_6a_structural.json), WP1–WP3 contracts, Phases 1–5 baselines, and Electrophysics Lab isolation unchanged (and correcting the minor Phase 5 Sphere `58^3` transcription typo from `1.23149`/`783`/`-7.72e-17` to `1.23159`/`761`/`5.55e-17` matching [`vv_phase5_force_balance.json`](vv_phase5_force_balance.json)):

1. **Thermoelasticity, J2 State Lifecycle & Heat Transfer (`nonlinear_fea.{hpp,cpp}`, `thermal_physics.{hpp,cpp}`, `conformal_volume_mesher.hpp`):**
   - Replaced the X-only `abs(thermal_delta_c) > 1.0` thermal hack with consistent Gauss-point thermal strain $\boldsymbol{\varepsilon}_{\text{th}}=\alpha(T-T_{\text{ref}})\mathbf{I}$ (plus Total Lagrangian $\mathbf{F}^\theta = (1+\alpha\Delta T)\mathbf{I}$ and composite CLT $\boldsymbol{\alpha}_{\text{eff}}$), consistent nodal load $\mathbf{f}_{\text{th},e}=\int_{\Omega_e}\mathbf{B}^T\mathbf{D}\boldsymbol{\varepsilon}_{\text{th}}\,dV$, and elastic stress recovery $\boldsymbol{\sigma}=\mathbf{D}(\boldsymbol{\varepsilon}-\boldsymbol{\varepsilon}_{\text{th}})$ (`Fixture A: 1.15 mm, vm=3.10e-11 MPa`; `Fixture B: -80.5463 MPa`; `Fixture B2: -236.901 MPa`; `Fixture C 0.5K: 0.0115 mm`; `Fixture D -50K: -1.15 mm`; `Fixture E: 0.825819 mm`; missing-CTE rejection passed).
   - Replaced broken J2 state updates with committed vs trial Gauss-point $\boldsymbol{\varepsilon}_p, \kappa, \psi_p$, associated radial return ($H \ge 0$), `1e-8 * max(1, sigma_y)` unloading deadband, consistent $\mathbb{C}^{\text{ep}}$, and full failed-step rollback (`yield_consistency_err = 7.45e-14 MPa`, `unload_permanent_disp = 2.85712 mm`, `plastic_dissipation = 18857 J`).
   - Added 1D steady/transient $k(T)$ + Robin + Kelvin-$T^4$ Crank–Nicolson conduction (`steady_flux_err=0`, `rad_balance_err=9.82e-10`, `lumped_rel_err=6.32e-4%`, `insulated_err=9.09e-13 K`), C3D8 conformal 3D conduction (`max_err=1.71e-13 K`), and negative input rejection.
2. **Materials Provenance, Composites, Buckling, Creep, Fatigue & Dynamics (`fea_enterprise_pro.{hpp,cpp}`, `solver_upgrades_g04_g30.{hpp,cpp}`, `materials.{json,py}`, `nonlinear_composites_fea.py`, `app_workbench.cpp`, `engineering_suites_ui.cpp`):**
   - Extended `materials.json` / `materials.py` with `version = "1.0"`, thermo-mechanical properties tagged `"UNVERIFIED_ESTIMATE"`, fail-closed service-temperature bounds, and C++ `lookup_structural_material`.
   - Removed the `max(0.1, vm_mpa)` zero-stress Norton creep floor (`multistep_zero_creep_pct = 0`), replaced heuristic scalar buckling (`(vm/E)*18*K`) with 8-GP 3D geometric stiffness + Jacobi subspace eigensolve (`multistep_nom_buckle_lf = 1126.86`, `buckling_euler_rel_err = 6.50e-4%`), added fail-closed `evaluate_rainflow_fatigue_with_sn`, added verified CLT ($B_{\text{norm}}=8.19\times 10^{-12}$, `interlaminar_shear_available=false`) and Newmark SDOF (`energy_rel_err=2.26e-12`), failed closed on $\lambda \le 0$ CMS modes, fixed `engineering_suites_ui.cpp` `ei_nm2` argument mix-up, and defaulted `nonlinear_composites_fea.py` `thermal_delta_c = 0.0` with screening flags.
3. **Observed Local Receipts (`win32`, Release C++20, Python `3.11.9`) & Open Boundaries:**
   - `packages/engineering-core/build`: **`16/16 passed` (`491.37s`)**; `apps/native/build`: **`17/17 passed` (`580.89s`)**; `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**.
   - Host `pytest`: `75/75` targeted Phase 6/structural/material passed (`10.63s`); full `pytest` prior to `reconcile_registry.py` ran `1522 passed, 27 skipped, 2 failed` (registry hash drift only), and post-reconcile registry tests passed **`8/8` (`2.87s`)**; `5/5` governance `--check` scripts exited `0`.
   - `.local/cad-venv` CAD & project-assets (`43 passed, 12 failed`) + worker suite (`21 passed, 12 failed`): all `12` failures on `insufficient_memory_headroom` (`2427.1 / 15865.6 MiB` free RAM). H8 cantilever shear locking (`52.90%->23.01%->11.22%`), small-strain J2/CLT assumptions, `"UNVERIFIED_ESTIMATE"` catalog data, and `0/20` physical acceptance campaigns remain honestly open.

---

## 18. Original Phase 7: Propulsion, Electronics, Flight Dynamics and Control (`63528f6` -> HEAD)

Completed bounded Original Phase 7 review, repairs, extensions, and independent verification in [`PHASE_7_PROPULSION_ELECTRONICS_FLIGHT_CONTROL_REPORT.md`](PHASE_7_PROPULSION_ELECTRONICS_FLIGHT_CONTROL_REPORT.md) and [`vv_phase7_propulsion_flight_control.json`](vv_phase7_propulsion_flight_control.json) while preserving Phases 1–6 baselines, frozen WP1–WP3 contracts, frozen historical `vv_*` JSONs, and Electrophysics Lab isolation unchanged (plus Phase 6 report Fixture B2 $\nu=0.33$ analytical reference distinction `-236.765 MPa` vs computed `-236.901 MPa`):

1. **2-RC Battery Energy Balance, Propulsion, Motor/ESC & Kirchhoff Network (`thevenin_battery.py`, `electrical_network.py`, `axial_prop.py`):**
   - Replaced steady $I^2(R_0+R_1+R_2)$ heating in `thevenin_battery.py` with exact interval-integrated RC dissipation $\int_0^{\Delta t} v_j^2/R_j\,ds$, exact ZOH affine thermal balance, SOC-exhaustion cutoff, and strict parameter validation ($t=0^+$ `28.800 W`, steady `34.200 W`, electrical/thermal balance residuals `< 1e-10 J` across timestep refinement).
   - Added SI lumped motor/ESC power conservation (`Pin=285.42 W, Pout=233.60 W, Ploss=44.22 W, Pstor=7.60 W, err=0`) with fail-closed convention/torque/current/voltage checks, nodal KCL/KVL DC wiring network (`kcl_res=3.245e-12 A`, `p_err=4.093e-12 W`), and explicit $\eta_{\text{prop}}=J C_T/C_P$ on `axial_prop.py`.
2. **Flight Dynamics, Fixed-Wing Applicability, Control Stability, Estimators & MAVLink (`flight_rk4.{hpp,cpp}`, `controls_and_systems.{hpp,cpp}`, `control_compiler_pro.cpp`, `sixdof_fixed_wing.py`, `eigen_lqr_bode.py`, `ekf_estimator.py`, `gnc_autopilot_hil.py`, `hil_serial.py`):**
   - Rejected nonfinite/zero quaternions instead of identity fallback; blocked reversed (`u <= 0`) and near-zero (`< 2 m/s`) flow in C++ and Python fixed-wing aero; added full $3\times 3$ SPD inertia & component-rotor coupled `run_coupled_multirotor_rk4` (hover force/torque err `0`, torque-free $L$/$KE$ rel err `9.13e-13`/`9.87e-14`, partial-dt const-accel err `2.22e-16 m`, degraded `r0` bus voltage `24.37 V -> 19.91 V`).
   - Removed negative static-margin and positive damping masking (`SM=-0.15 -> cm_alpha=+0.735, max_eig_real=+1.96724, modes_stable=false`), added exact closed-form CARE Riccati verification (`1.78e-15` C++, `4.62e-14` Python), fine crossover Bode detection without `24/75` defaults, and removed hardcoded `ekf15_pos_std_m=0.24` / `hil_mavlink_ready=true`.
   - Fixed `EsEkf15.update_gps_baro` attitude injection `dx[6:9]`, routed autopilot rate feedback to delayed bias-corrected gyro, fixed MAVLink `#93` `<QQ16fB` 16-channel wire order + incompatible-flag rejection + golden-packet test, and classified static `serial_rx_bytes` as `synthetic_packet_injection`.
3. **Observed Local Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - `packages/engineering-core/build`: **`16/16 passed` (`347.77s`)**; `apps/native/build`: **`17/17 passed` (`438.69s`)**; `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**.
   - Host full `python -m pytest -v --tb=short`: **`1529 passed, 27 skipped` (`0 failures`, `1247.04s`)**; `.local/cad-venv` CAD & project-assets: **`55 passed` (`110.51s`)**; worker lifecycle: **`33 passed` (`60.83s`)**; `5/5` governance `--check` scripts exited `0`.
   - `P0D-018` hardware FC bench, battery dyno campaigns (`0/20` registry physical acceptance), and windmilling/deep-stall/Phase-8 multiphysics remain honestly open.

---

## 19. Original Phase 8: Multiphysics and Environmental Laboratory (`9ceeeeab` -> HEAD)

Completed bounded Original Phase 8 review, repairs, extensions, and independent verification in [`PHASE_8_MULTIPHYSICS_ENVIRONMENT_REPORT.md`](PHASE_8_MULTIPHYSICS_ENVIRONMENT_REPORT.md) and [`vv_phase8_multiphysics_env.json`](vv_phase8_multiphysics_env.json) while preserving Phases 1–7 baselines, frozen WP1–WP3 contracts, historical `vv_*` JSONs, and Electrophysics Lab isolation unchanged:

1. **ISA-1976 Atmosphere, Unified Wind Field, Turbulence, Rain/Dust & Icing (`isa_atmosphere.py`, `adverse_weather.py`, `industrial_extensions.cpp`):**
   - Replaced silent `50.0 K` floor and `0.95*p_pa` vapor saturation clipping with fail-closed validation on `(75 K, 1200 K]` and `pv < p_pa`, geometric-to-geopotential conversion (`geometric_to_geopotential_m`), exact hydrostatic layer continuity (`p_11`, `p_20`), and explicit `LOCAL_NON_HYDROSTATIC_TEMP_OFFSET_AT_STD_PRESSURE` / `AGL` rejection.
   - Unified `WindField` (power-law shear, deterministic `1-cos` gust, signed Oseguera–Bowles microburst with `SEVERE_SHEAR_ENV_WARNING_ONLY`, divergence-free Taylor-advected Fourier modes) without double counting; repaired zero-`TI` turbulence behavior and calm-wind `TI > 0` reference separation; added `evaluate_dust_impingement` with explicit unsupported erosion/clogging flags; repaired `evaluate_icing_and_shedding` mass conservation (`0.048 kg` collected / `0.024 kg` frozen exact match) and `Q/L_f` melt bound while separating melt from unsupported mechanical shedding; added `update_mass_and_cog_with_accretion`; removed lower clamps (`0.08` / `0.15`) in C++ `solve_messinger_icing_accretion` (`n0=0.00068542`).
2. **4-Way Multiphysics, Aeroelastic Flutter/FSI & Coupled Aircraft Environment (`multiphysics_coupled.{hpp,cpp}`, `flutter_and_fracture.py`, `wingbox_fea_fsi.py`, `flight_sciences_ext.{hpp,cpp}`, `engineering_suites_ui.cpp`):**
   - Repaired `solve_coupled_4way_multiphysics`: ISA-1976 density/ambient temperature defaults (`1.225 -> 0.8193 kg/m^3` at `4 km`), forced-convection boundary-layer recovery wall balance, Irons–Tuck vector Aitken (`4` iterations), unclipped twist divergence detection, multi-field residual stopping, and fail-closed refusal when `V_oc^2 - 4RP < 0` (`P_req=2129.87 W > P_max=144.165 W`).
   - Fixed Theodorsen `A[1,1]` non-circulatory pitch damping sign `-(i/k)*(0.5 - a)`, removed `0.92*V_div` / `0.88*V_div` / `0.55*q_hh` heuristic overrides in Python and C++, reported `NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE` cleanly when uncrossed, added discrete virtual-work balance error and `solve_scalar_fixed_point_aitken`, and implemented & UI-wired 4-case `run_coupled_aircraft_environment_suite` (`Nominal_SL_Hover`, `Severe_1MinusCos_Gust`, `HighAlt_Cold_Soak`, `Combined_Adverse_Icing_Gust`).
3. **Observed Local Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - `packages/engineering-core/build`: **`16/16 passed` (`623.96s`)**; `apps/native/build`: **`17/17 passed` (`792.08s`)**; `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**.
   - Host full `python -m pytest -v --tb=short`: **`1537 passed, 27 skipped` (`0 failures`, `1203.46s`, including `test_phase8_multiphysics_env.py`)**; `.local/cad-venv` CAD & project-assets: **`55 passed` (`248.31s`)**; worker lifecycle: **`33 passed` (`96.04s`)**; `5/5` governance `--check` scripts exited `0`.
   - `P0D-010/011` icing/weather physical validation campaigns (`0/20` registry physical acceptance), mechanical ice shedding, dust wear/blockage, and Phase 9+ remain open.

---

## 20. Original Phase 9: Universal Invention and Experimentation (`3478de76` -> HEAD)

Completed bounded Original Phase 9 review, Phase 8 continuity/abort safeguards, repairs, native workflow extension, and full verification in [`PHASE_9_UNIVERSAL_INVENTION_EXPERIMENTATION_REPORT.md`](PHASE_9_UNIVERSAL_INVENTION_EXPERIMENTATION_REPORT.md) and [`vv_phase9_invention_experimentation.json`](vv_phase9_invention_experimentation.json) while preserving Phases 1–8 baselines, frozen WP1–WP3 contracts, `vv_phase8_multiphysics_env.json` & historical `vv_*` JSONs, and Electrophysics Lab isolation unchanged:

1. **Narrow Phase 8 Entry Safeguards (`flight_rk4.{hpp,cpp}`, `multiphysics_coupled.{hpp,cpp}`):**
   - Added resumable `initial_time_s`, `initial_soc_fraction`, `initial_pack_temp_c`, and `initial_energy_consumed_j` in `CoupledMultirotorConfig`; eliminated inter-segment battery/thermal/time reset (`Continuous_1Seg` vs `Segmented_4Seg`: `538.446 J` exact parity, `diff_E < 1e-9 J`, `SOC = 99.939%`, `161` RK4 steps each).
   - Propagated segment aborts (`voltage_cutoff_triggered`, `charge_exhausted`, `thermal_limit_exceeded`, `ok = false`) immediately (`completed_segments < n_segments`) without battery restart; replaced 4-endpoint error approximation with RK4 continuous trapezoidal `e_RMS` / `e_max` integration over declared intervals; clarified `|f^T u - u^T K u|` structural equilibrium-work scope and unqualified reduced-order flutter.
2. **Universal Inventor, Experiment Clock/Comparisons, Bounded Sweeps & Native Workflow (`universal_inventor.py`, `desktop_runner.py`, `learning_experiments.py`, `bounded_sweep.py`, `batch.py`, `worker_ipc.{hpp,cpp}`, `engineering_suites_ui.cpp`):**
   - Eliminated silent `hybrid_quad_afc_vtol` substitution on empty/missing inputs and rejected unknown presets fail-closed; validated nonpositive/nonfinite component properties fail-closed; aggregated full $3\times 3$ parallel-axis inertia tensors with provenance tracking; rejected unknown mechanisms cleanly and flagged `prescribed_actuator` without fabricating power/efficiency; replaced unscaled `pinv + clip` with row-scaled `scipy.optimize.lsq_linear` + separate force/moment residuals and multi-axis `verdict_breakdown`.
   - Fixed `desktop_runner.py` modulo sample-index acceleration (`wx_gusts[step_idx % len(wx_gusts)]`) with time-interpolated `wx_dt_s` sampling, explicit `end_policy`, and continuous `WindField(x,y,z,t)` evaluation; added `compare_controlled_experiments` (zero-baseline safe relative delta + unrelated settings check) and immutable `append_experiment_history`.
   - Enforced `bounded_sweep` / `batch` validation of unrecognized axes/constraints, per-candidate invalid/missing-data isolation, and censored horizon endurance (`endurance_censored = True`, `endurance_to_warning_s = None`); wired `build_custom_invention_payload_json` + UI button and verified the 9-step create -> run -> modify -> compare -> DocumentV2 save/reopen workflow in `native_cad_tests`.
3. **Observed Local Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - `packages/engineering-core/build`: **`16/16 passed` (`323.30s`)**; `apps/native/build`: **`17/17 passed` (`404.99s`)**; `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**.
   - Host full `python -m pytest -v --tb=short`: **`1544 passed, 27 skipped` (`0 failures`, `1216.81s`, including `test_phase9_invention_experimentation.py`)**; `.local/cad-venv` CAD & project-assets: **`55 passed` (`103.82s`)**; worker lifecycle: **`33 passed` (`59.66s`)**.
- Physical custom-aircraft flight validation (`0/20` registry physical acceptance) and Phase 10+ remain open.

---

## 21. Original Phase 10: Scientific Evidence and Validation (`d195d1bd` -> HEAD)

Completed Original Phase 10 software evidence, provenance, UQ accounting, qualification predicate, upstream propagation, and independent MAVLink CRC verification in [`PHASE_10_SCIENTIFIC_EVIDENCE_VALIDATION_REPORT.md`](PHASE_10_SCIENTIFIC_EVIDENCE_VALIDATION_REPORT.md) and [`vv_phase10_scientific_evidence.json`](vv_phase10_scientific_evidence.json) while preserving Phases 1–9 baselines, `PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW`, frozen WP1–WP3 contracts, all historical `vv_*` JSONs, and Electrophysics Lab isolation unchanged:

1. **Governance Registry & Prospective Policy Preservation (`data/research/registry.json`, `data/registry.json`):**
   - Reconciled stale `Apache-2.0` and `god88844-hub` metadata to `Elastic-2.0; external works retain their own licenses` and `https://github.com/Teja-ManiKumar/aerodynamics-lab`; preserved 70 SHA-256 source records, external licenses, and `20/20` `DEVELOPMENT` campaigns (`0` physical acceptances).
2. **Native Invention Evidence Integrity & Multi-Axis UI Clarity (`worker_ipc.{hpp,cpp}`, `universal_inventor.py`, `engineering_suites_ui.{hpp,cpp}`, `menus_and_panels.cpp`):**
   - Separated `AuthoritativeProject` (0 rotors preserved, asymmetric `legacy_rotors`/`inserted_parts` positions and orientations preserved, payload-invariant catalog thrust limits, `MISSING_PROPULSION_OPERATING_DATA` fail-closed refusal, revision/SHA-256 traceability) from disclosed `SyntheticConceptScreening`; updated UI buttons and multi-axis evidence/decision labels (`Physical Evidence` / `Decision Status`).
3. **Monte Carlo UQ, Predicate Hardening, Multi-Axis Propagation & Independent MAVLink CRC (`uq.py`, `report.py`, `verification_vv.{hpp,cpp}`, `credibility.py`, `desktop_runner.py`, `controls_and_systems.cpp`, `hil_serial.py`):**
   - Fixed `uq.py` outcome accounting (`n_requested`, `n_evaluated`, `n_feasible`, `n_infeasible`, `n_unsupported`, `n_numerical_failure`, `n_censored`, `n_missing`, `p_feasible_model`, conditional `None` stats & edge failures without `0.0` masking).
   - Hardened `evaluate_production_qualification` (`6/6` negative threshold/imbalance/GCI/provisional/unavailable/NaN gates), added `propagate_upstream_qualification` preventing downstream promotion of unqualified upstream evidence, and fixed C++ `encode_mavlink_v2_frame` / `verify_mavlink_v2_crc` per-message `CRC_EXTRA` validated against independent ITU-T `0x8408` golden vectors (`HB0` `0x0B 0xFA`, `ATT30` `0xCC 0xFE`).
4. **Observed Local Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - `packages/engineering-core/build`: **`16/16 passed` (`577.98s`)**; `apps/native/build`: **`17/17 passed` (`622.92s`)**; `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**.
   - Host full `python -m pytest -v --tb=short`: **`1551 passed, 27 skipped` (`0 failures`, `1321.98s`, including `7/7` in `test_phase10_scientific_evidence.py`)**; `.local/cad-venv` CAD & project-assets: **`55 passed` (`110.49s`)**; worker lifecycle: **`33 passed` (`61.34s`)**; `5/5` governance `--check` scripts exited `0`.
   - Independent physical validation (`0/20` registry physical acceptance, custodian/reviewer/owner external gates) and Phases 11–12 remain open.








---

## 22. Original Phase 11: Industrial-Grade Desktop Product and Performance (`d73565b3` -> HEAD)

Completed Original Phase 11 desktop robustness, path separation, worker lifecycle isolation, OS resource telemetry, rendering/selection performance optimization, and standalone Windows distribution verification in [`PHASE_11_DESKTOP_PRODUCT_PERFORMANCE_REPORT.md`](PHASE_11_DESKTOP_PRODUCT_PERFORMANCE_REPORT.md) and [`vv_phase11_desktop_performance.json`](vv_phase11_desktop_performance.json) while preserving Phases 1–10 baselines, frozen WP1–WP3 contracts, `tasks.json`, and Electrophysics Lab isolation untouched:

1. **Narrow Phase 10 Status-Consistency Fixes (`credibility.py`, `desktop_runner.py`, `universal_inventor.py`, `worker_ipc.cpp`, `PHASE_10_SCIENTIFIC_EVIDENCE_VALIDATION_REPORT.md`):**
   - Prevented `promoted_to_validated=True` when `unsupported_reason` or `outside_domain` is set, separated `model_validated` from `adverse_outcome_predicted` on `limit_exceeded=True`, replaced hardcoded `iterative_converged=True` in `desktop_runner.py` with `ITERATIVE_NOT_APPLICABLE` + temporal Richardson local proxy, surfaced `placement_provenance`/`yaw_torque_provenance`/`assumption_disclosures`, and clarified pre-Phase-5 (`4.075%`) vs latest Phase 5 (`1.762%`) Lift GCI.
2. **Installed Path Separation, Worker Lifecycle & Shutdown (`engineering_document.{hpp,cpp}`, `worker_ipc.{hpp,cpp}`, `app_workbench.{hpp,cpp}`, UI panels, `main.cpp`):**
   - Stopped packaged/installed launches from writing `.local/` inside install directories (`resolve_writable_state_dir`), eliminated CWD-relative `.local/` and `"data/"` UI paths, converted Win32 CLI arguments to UTF-8, isolated per-session `WorkerIPC` temp workspaces, enforced Win32 `CreateJobObjectW` / POSIX `setpgid` cleanup on timeout/cancel/shutdown, guarded project switches (`ResultSuperseded`), and replaced `std::exit(0)` with `AppWorkbench::shutdown()`.
3. **OS Resource Telemetry & Rendering Performance (`resources.py`, `metrics.py`, `cad_mesh_builder.cpp`, `viewport_gl.{hpp,cpp}`, `gl_core_33.hpp`, `menus_and_panels.cpp`):**
   - Added macOS `sysctl`/`vm_stat`/`ps` telemetry paths (honest `None` for unavailable OS peaks and `NotImplementedError` on unsupported OSs); separated `update_selection_presentation()` (`0.0006 ms`, `0` geometry rebuilds during loop) from full `rebuild_geometry()`, added `ViewportGL::upload_scene()` version/proto caching + `BufferSubData`, and corrected `Benchmark2000` reporting to `2,160` unique + `58,240` instanced = `60,400` triangles (`cpu_render_mean_ms = 1.30153 ms`, `60.0062 FPS`).
4. **Standalone Windows Packaging & Observed Receipts (`windows_packaging.py`, `build_windows_launcher.py`, `build_windows_installer.py`):**
   - Removed legacy Godot launcher invocation, bundled required MinGW runtime DLLs (`libgomp-1.dll`, `libwinpthread-1.dll`, `libgcc_s_seh-1.dll`, `libdl.dll`), lazy-imported `project_workflow`, and verified a read-only standalone install outside the workspace with spaces/Unicode paths, `C:\Windows\System32` working directory, and scrubbed `PATH` (`531/531` hashes verified, `cfd/fea/bench` exit `0`, zero `.local/` created in install dir).
   - `packages/engineering-core/build`: **`16/16 passed` (`652.78s`)**; `apps/native/build`: **`17/17 passed` (`424.57s`)** (MSVC `cl.exe` `native_cad_tests.exe` exited `0` after `/STACK:4194304` + heap `AppWorkbench` + out-of-line `run_phase11_native_tests()` fix); `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**.
   - Host full `python -m pytest -v --tb=short`: **`1556 passed, 27 skipped` (`0 failures`, `1326.51s`, including `5/5` in `test_phase11_desktop_product.py`)**; `.local/cad-venv`: **`55 passed` (`106.13s`)** + **`33 passed` (`63.18s`)**; `5/5` governance `--check` scripts exited `0`.
   - Remaining external/deferred items (`P0D-022/027/031` multi-PC tiers, live macOS hardware run, Phase 12 signing/external review) remain open.


---

## 23. Original Phase 12: Release Qualification and Independent Review (`562e666b` -> HEAD)

Completed Original Phase 12 software release qualification, standalone Python + OCCT packaging/verification, fail-closed worker runtime hardening, and clean-environment Windows Release Candidate testing in [`PHASE_12_RELEASE_QUALIFICATION_INDEPENDENT_REVIEW_REPORT.md`](PHASE_12_RELEASE_QUALIFICATION_INDEPENDENT_REVIEW_REPORT.md) and [`vv_phase12_release_qualification.json`](vv_phase12_release_qualification.json) while preserving Phases 1–11 baselines, frozen `vv_*` JSONs, `tasks.json` (`150` tasks: `81` done / `69` pending), `data/registry.json` (`70` sources, `20` `DEVELOPMENT` campaigns, `0` physical acceptances), `PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW`, and Electrophysics Lab isolation unchanged:

1. **Narrow Phase 11 Scientific-Status Corrections (`credibility.py`, `desktop_runner.py`):**
   - Separated `cancelled`, `numerical_failure`, and `invalid_input` upstream status paths from `limit_exceeded` and `budget_exceeded`; classified explicit RK4 as non-iterative (`iterative_applicable=False`), keeping single-step Richardson local checks at `TEMPORAL_INCOMPLETE` (`temporal_verification_basis="single_step_rk4_richardson_local_proxy"`) unless `verify_temporal_refinement=True` completes whole-trajectory dt-halving (`ITERATIVE_NOT_APPLICABLE`).
2. **Complete Standalone Runtime Bundler, 14-Case Integrity & Rollback (`windows_packaging.py`, `package_windows_app.py`, `build_windows_installer.py`, `package_unix_app.py`, `export_sbom.py`, `verify_release_ci.py`, `.github/workflows/release-desktop.yml`):**
   - Implemented `stage_portable_python_runtime()` + `verify_bundled_runtime_capabilities()` executing `python_runtime\python.exe -s` + `lab_project.py build-custom-part` exact OCCT B-Rep + `ISO-10303-21` STEP export (`step_probe_bytes=20342`), distinguishing `runtime_absent`, `runtime_incompatible`, `dependency_unavailable`, and `capability_verified`.
   - Hardened `verify_staged_package_integrity()` across all 14 negative/positive failure cases, upgraded `safe_stage_update_or_rollback()` with lock/disk/corrupt-candidate/backup-swap rollback, synchronized `build_release_bundle()` manifest/checksums, reconciled `export_sbom.py` against `72` bundled Python distributions (preserving `"UNKNOWN"` licenses), updated `package_unix_app.py` with binary arch checks & honest `"unsigned"` labels, expanded `verify_release_ci.py` to 6 CI + 3 release jobs, and aligned `release-desktop.yml` + `README.md` + `docs/USER_MANUAL.md`.
3. **Worker Containment, Unicode Exports & Supervisor TOCTOU Repairs (`worker_ipc.{hpp,cpp}`, `app_workbench.cpp`, `cad_mesh_builder.cpp`, `lab_project.py`, `supervision.py`):**
   - Refuses silent system-Python fallback when bundled `python_runtime/` is declared/broken or inside unbundled installs; enforces fail-closed Win32 Job Object containment and race-free POSIX process-group reaping; guards conformal FEA cancellation in `app_workbench.cpp`; fixed UTF-8/Unicode PNG & SVG paths in `cad_mesh_builder.cpp`; guarded stripped `HOME`/`USERPROFILE` envs in `lab_project.py`; fixed the concurrent `active.json` `FileNotFoundError` TOCTOU race in `supervision.py`.
4. **Windows RC & Final Sequential Observed Receipts (`win32`, Release C++20, Python `3.11.9`):**
   - `dist/AerodynamicsLab-RC-win64.zip`: `1,214,659,092` bytes, `12,788` staged files (`0` mismatches), `capability_verified=true`; external read-only scrubbed-`PATH` / `System32` CWD / Unicode user test passed (`cfd`, `fea`, `bench200 mean_fps=60.0231`, offline `build-custom-part` STEP, `import-legacy -> validate-v2 -> simulate`, zero `.local/` in install dir).
   - `packages/engineering-core/build`: **`16/16 passed` (`368.51s`)**; `apps/native/build`: **`17/17 passed` (`466.52s`)**; `AerodynamicsLab.exe --smoke-test --no-python`: **`4/4` exited `0`**; `.local/cad-venv`: **`55 passed` (`111.69s`)** + **`33 passed` (`62.37s`)**; host pytest: **`1562 passed, 27 skipped` (`0 failures`, `1529.53s`)**; `5/5` governance checks passed.
   - 5-axis status: Software `PASSED`; Distribution `WINDOWS_RC_VERIFIED / UNIX_STAGED / UNSIGNED`; Platform `PRIMARY_WIN32_INTEL_16GB_MEASURED`; Scientific `DEVELOPMENT / UNVALIDATED_CUSTOM (0/20 physical)`; Independent Acceptance `OPEN`.


---

## 24. Final Phase 12 Release Closeout (`9379c1a4` -> `ceec0e34` -> HEAD)

Completed narrow Final Phase 12 Release Closeout in [`PHASE_12_RELEASE_QUALIFICATION_INDEPENDENT_REVIEW_REPORT.md`](PHASE_12_RELEASE_QUALIFICATION_INDEPENDENT_REVIEW_REPORT.md) (§5) and [`vv_phase12_final_closeout.json`](vv_phase12_final_closeout.json), preserving Phases 1–12 baselines, historical `vv_*` JSONs, `tasks.json` (`150` tasks: `81` done, `69` pending), `data/registry.json` (`70` sources, `20` `DEVELOPMENT` campaigns, `0` physical acceptances), `PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW`, and Electrophysics Lab isolation untouched:

1. **Temporal Qualification & Refinement Honesty (`desktop_runner.py`):**
   - Removed the user-supplied `params.get("whole_trajectory_temporal_verified", False)` qualification bypass and stopped promoting `verify_temporal_refinement=True` endpoint checks to complete trajectory verification (`discretization_verified=False`, `whole_trajectory_temporal_verified=False`, `temporal_verification_basis="endpoint_position_and_quantity_refinement_diagnostic"`), while preserving separate uncombined quantity-specific telemetry diffs under `refinement_diagnostics`.
2. **Packaging Parity, 5-Stage Runtime Semantics & Safe Update Restriction (`windows_packaging.py`, `package_windows_app.py`, `package_unix_app.py`):**
   - Enforced complete filesystem-vs-manifest payload parity (`OUTER_METADATA_FILES = {"SHA256SUMS.txt", "package_manifest.json"}`), `os.walk(..., followlinks=False)` + symlink/reparse-point refusal, `Path.is_relative_to()` containment, platform binary-format checks (`PE`/`ELF`/`Mach-O`), and explicit separation of `runtime_files_present` (`staged_unverified_files_only`) from `capability_probe_successful` + `production_workflow_demonstrated` prior to sealing checksums.
   - Restricted `safe_stage_update_or_rollback()` (`production_in_place_updater_enabled=False`, `manual_versioned_standalone_zip_extraction` recommended in production), added `os.O_CREAT | os.O_EXCL` atomic locking, and enforced `rejected_capability_downgrade` guards.
   - Annotated Linux AppDir and macOS `.app` packagers explicitly as `STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN`.
3. **Final Windows RC Extraction Parity, Workflows & Release Dispatch (`ceec0e34245b709c4cb5fd7d98413334630baf47`):**
   - Built `dist/AerodynamicsLab-RC-win64.zip` (`1,214,678,076` B, `12,790` ZIP entries, `sha256: 1ab644016277feb99f2e0628095092a85a4f44ed0870b480c6d6d961d1ee4d46`, `sbom_sha256: 764fd6c3394e95c9fc10eda1be9de0fd009f1435d23ad668a4dabb2edc7342c4`), extracted to a clean external directory with spaces/Unicode (`User State αβγ`), verified `12,788/12,788` extracted files (`mismatches=[]`), `428/428` commit-blob parity (`0` mismatches), native CFD/FEA/benchmark/`--freeform-demo` OCCT worker execution, and bundled `build-custom-part` + V2 `import-legacy -> validate-v2 -> save-version-v2 -> simulate` with zero `.local/` in install dir.
   - Dispatched `.github/workflows/release-desktop.yml` (`49336816950`): `build-windows-app` succeeded (`12,799/12,799` files, `WIN_INTEGRITY_OK`, `AerodynamicsLab-Windows-x64.zip` `1,208,128,925` B `sha256: 423840203d83ecd23566debc62db001e3669fbd5d70af92d3729b14489af3baa`, uploaded artifact `374,056,001` B), `build-linux-app` succeeded (`AerodynamicsLab-Linux-x64.tar.gz` `5,378,609` B), while `build-macos-app` and `macos-native` (`CI_RUN` `49336814216` `5/6` green) hit GitHub `macos-latest` 15-min queue timeouts before runner assignment.
   - Final local sequential regressions: `29/29` closeout pytest (`544.86 s`), `16/16` EC CTest (`633.45 s`), `17/17` Native CTest (`542.04 s`), `4/4` smoke PNG (`9,044,733` B), `55/55` + `33/33` `.local/cad-venv` (`188.65 s` / `98.01 s`), `1562 passed, 27 skipped` host pytest (`1669.19 s`), `5/5` governance checks.
   - Documented the 18-step Owner Interactive Acceptance Checklist (not yet executed by owner), keeping signing, multi-tier hardware, and physical acceptance (`0/20`) honestly open.
