# Aerodynamics Lab — Independent Technical Review Dossier (GPT-6.2 Handoff)

**Project owner:** Teja-ManiKumar  
**Repository:** <https://github.com/Teja-ManiKumar/aerodynamics-lab>  
**License:** Elastic License 2.0 (ELv2) (`LICENSE`, `NOTICE`)  
**Primary platform:** Standalone offline native desktop (`apps/native/build/AerodynamicsLab.exe`, C++20 + OpenGL 3.3 Core + Dear ImGui + `lab_core`, `--no-python`-capable)  
**Baseline commit:** `504b25b443fae4c6ffe4fad68b1d80339a9ddb2a`  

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
