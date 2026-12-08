# Aerodynamics Lab — Original Phase 4: Mathematics and Numerical Computing

**Starting commit:** `2db60d79b041f1665d1e19e5d75d5d5cb068271c`  
**Previous CI:** `https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/48008360626`  
**Scope:** Original Phase 4 only — strengthening shared mathematical foundations, SI dimensional safety, floating-point hygiene, CSR sparse/dense solvers, symmetric eigenvalue verification, production caller error propagation, and numerical-methods test coverage. Frozen WP1–WP3 `1.0` contracts, historical `vv_after_phase*.json` files, Phases 1–3 implementations, existing CFD/FEA discretizations, and Electrophysics Lab isolation are preserved unchanged.

---

## 1. Capability Inventory & Classification

| Capability & Module(s) | Pre-Edit Assessment | Classification | Phase 4 Action Executed |
|---|---|---|---|
| **SI Units & Dimensionless Groups** (`packages/engineering-core/include/lab/units_and_sparse.hpp`, `src/units_and_sparse.cpp`) | Strongly typed `Mass`, `Length`, `Time`, `Force`, `Pressure`, `Density`, `Velocity`, `DynamicViscosity`, `ReynoldsNumber`; however `reynolds_number` silently clamped `mu` with `std::max(1e-18, mu.si())`, fabricating `1.225e19` for `mu = 0`, `mu = -1`, and `mu = 1e-20`. Lacked `KinematicViscosity` and `Energy` types. | **REPAIR + EXTEND** | Removed silent viscosity clamp; added finite/sign validation (`rho > 0`, `v >= 0`, `l_ref > 0`, `mu > 0`) throwing `std::invalid_argument` on invalid inputs and preserving exact `v = 0 -> Re = 0`. Added `KinematicViscosity`, `Energy`, `joules`, `m2_per_s`, `kinematic_viscosity`, and non-throwing `try_*` overloads. |
| **Vector/Matrix Norms, Dot Products & Residual Checks** (`units_and_sparse.{hpp,cpp}`) | `vec_norm2` computed naive $\sum x_i^2$ (overflow at $10^{160}$, underflow at $10^{-160}$) and `vec_norm2` loop masked `NaN` via `std::max(0.0, NaN) == 0.0`. `vec_dot` overflowed/underflowed on extreme exponents. | **REPAIR + ADD** | Implemented two-pass LAPACK `DLASSQ`-style `vector_norm2` propagating `NaN`/`Inf` cleanly; added `vector_norm_inf`, `matrix_norm_inf`, `compute_linear_residual` ($b - Ax$), `normwise_backward_error_inf` (Rigal–Gaches / Higham), and `frexp`/`ldexp` exponent-separated `ScaledDot`, `scaled_ratio`, and `scaled_cosine_magnitude`. |
| **CSR Matrix Assembly & SpMV Safety** (`units_and_sparse.{hpp,cpp}`) | `build_from_triplets` silently truncated mismatched index vectors and dropped out-of-range coordinates; `matvec` allowed aliasing `&x == &y`, empty/wrong `x.size()`, and nonfinite values; `omp_threads_used` reported `omp_get_max_threads()` unconditionally even when `n < 8192`. | **REPAIR + EXTEND** | Added `CsrMatrix::valid_assembly`, `assembly_error`, `build_from_triplets_checked`, `validate`, `matvec_checked` (`&x != &y`, finiteness, bounds), throwing `matvec`, and accurate `omp_threads_used = (n >= 8192) ? omp_get_max_threads() : 1`. |
| **AMG-Preconditioned Conjugate Gradient (`solve_cg_amg`)** (`units_and_sparse.cpp`) | Inner coarse CG made the preconditioner nonlinear/nonsymmetric (breaking CG A-orthogonality); no operator symmetry check; initial `b_norm = std::max(1e-18, ...)` bypassed tiny-RHS solves (`x = 2e-30`); only tracked recursive residual; accepted positive-diagonal indefinite operators on positive eigenvector RHS. | **REPAIR** | Replaced inner-CG coarse solve with a provably linear SPD recursive pair-aggregation Galerkin V-cycle (`apply_cg_amg_preconditioner`) using Gershgorin-safe damped Jacobi smoothing ($\omega \le \min(0.67, 1.85 / \rho_{\text{G}})$) and exact coarsest $LDL^T$ with per-row congruence diagonal pivot check ($d_i > 10^{-14} A_{ii}$); added global $LDL^T$ SPD certification for `n <= 16`; added symmetry check, mixed `(abs_tol, rel_tol)` and zero-RHS handling, independent final `b - Ax` residual verification, and `backward_error_machine_limit` reporting when $\eta \le 10^{-14}$. |
| **BiCGSTAB (`solve_bicgstab`)** (`units_and_sparse.cpp`) | Hardcoded `1e-18` / `1e-24` / `1e-28` breakdown thresholds aborted valid `1e-20`-scaled systems at `iters=0`; masked `NaN` initial guesses; lacked scale-invariant cosine breakdown checks and independent final true-residual check. | **REPAIR** | Added full validation, scale-invariant `scaled_cosine_magnitude` breakdown checks (`<= 1e-30`), early-exit `s` true-residual verification, and independent `b - Ax` final residual & $\eta$ computation. |
| **Dense Linear & Symmetric Eigen Solvers** (`units_and_sparse.{hpp,cpp}`, `solver_upgrades_g04_g30.cpp`, `fea_enterprise_pro.cpp`) | Dense eliminations lacked row equilibration (`row_scale`), pivot failure checks, and residual validation; Jacobi eigensolver used unscaled `1e-12` off-diagonal cutoff. | **EXTEND + REPAIR** | Added `solve_dense_linear_checked` (scaled partial pivoting + true residual), `solve_dense_sym_jacobi_checked` (`SymEigenReport` verifying `||A v - lambda v||_2` and orthogonality), scaled `jacobi_off_tol` in `solve_dense_gen_eig_hz`, and scaled pivoting in `solver_upgrades_g04_g30.cpp::solve_dense`. |
| **Production Solver Callers** (`hpc_compute_backend.cpp`, `conformal_volume_mesher.cpp`, `fea_enterprise_pro.cpp`, `advanced_fea_adjoint.cpp`, `industrial_extensions.cpp`, `multiphysics_domain_pro.cpp`, `verification_vv.cpp`, `live_aero_vlm_cad.cpp`) | Several callers ignored `!rep.converged`, floored norms at `1e-30`/`1e-18`, or left pivots unchecked; `solve_mitc4_cantilever` applied a `1e16` penalty creating a `9.3e-8` float64 forward-residual floor while demanding `rel_tol = 1e-12`; `solve_craig_bampton_cms_3d` requested `1e-11` on stiff `K_free_csr` (`eta = 4.8e-16`). | **REPAIR** | Propagated `!converged || nonfinite_detected` across all listed callers; hardened OpenCL/Schwarz CG with `vector_norm2`; replaced `1e16` penalty in `solve_mitc4_cantilever` with symmetric Dirichlet BC zeroing + `rel_tol = 1e-8`; aligned `solve_craig_bampton_cms_3d` with `rel_tol = 1e-9` and increased budgets cleanly. |
| **RK4, `scipy.integrate`, B-splines & Differentiation** (`flight_rk4.{hpp,cpp}`, `rk4.py`, `scipy_solver.py`) | Explicit RK4 convergence, `solve_ivp`, `PlaneKnots` interpolation + extrapolation refusal, and quadrature rules needed direct numerical-order & accuracy regression tests. | **RETAIN + ADD** | Preserved tested implementations; added `tests/unit/test_phase4_numerical_computing.py` verifying $O(\Delta t^4)$ RK4 order, `solve_ivp` parity, B-spline interpolation/refusal, central-difference $O(h^2)$ vs `h=1e-15` cancellation, and Gauss–Legendre exactness. |
| **GPU/MPI Hardware Parity & Non-Phase-4 Solvers** | Phases 5+ CFD/FEA/thermal/flight-dynamics/hardware GPU benchmarks outside Phase 4 scope. | **DEFER / RETAIN** | Left CFD/FEA discretizations, WP1–WP3 contracts, and Electrophysics Lab completely untouched. |

---

## 2. Authoritative Mathematical References Checked

- **SI Dimensions & Constants:** BIPM *International System of Units (SI)* (9th ed., 2019) and NIST SP 811 — exact base/derived coherent SI conversions ($Re = \rho v L / \mu$, $\nu = \mu / \rho$, $q = \frac{1}{2}\rho v^2$), rejecting non-positive viscosity/density/length rather than clamping.
- **Overflow/Underflow-Safe Norms:** LAPACK `DLASSQ` (Anderson, 2017) two-pass max-magnitude scaling $\max_i |x_i| \sqrt{\sum_i (x_i / \max_i |x_i|)^2}$ preserving IEEE-754 `NaN`/`Inf` propagation.
- **Krylov Stopping Criteria & Backward Stability:** PETSc `KSPDefaultConverged` (`max(atol, rtol * ||b||_2)`) and Rigal–Gaches / Higham (*Accuracy and Stability of Numerical Algorithms*, Ch. 7 & Ch. 16) normwise backward error:
  $$\eta(x) = \frac{\|b - Ax\|_\infty}{\|A\|_\infty \|x\|_\infty + \|b\|_\infty}$$
  plus independent post-solve true residual recomputation `r_true = b - A*x`.
- **Linear SPD Multigrid Preconditioner:** Saad (*Iterative Methods for Sparse Linear Systems*) & Trottenberg et al. (*Multigrid*): Galerkin coarse operators $A_c = P^T A P$ are SPD whenever $A$ is SPD and $P$ has full column rank; identical fixed weighted Jacobi pre- and post-smoothing steps ($0 < \omega < 2/\rho(D^{-1}A)$ via Gershgorin's circle theorem: $\omega = \min(0.67, 1.85 / \max_i (\sum_j |A_{ij}| / A_{ii}))$) combined with an exact coarsest $LDL^T$ direct solve yield a linear, symmetric, positive-definite V-cycle operator $B = B^T \succ 0$ free of inner Krylov nonlinearity.

---

## 3. Baseline Defects Reproduced & Verified Fixed

All defects reproduced before editing against `2db60d79b041f1665d1e19e5d75d5d5cb068271c`:

| ID | Pre-Edit Failure (Reproduced) | Post-Edit Verification (`ctest_amr_sparse` / `units_and_sparse.cpp`) |
|---|---|---|
| **4.2 Triplet Validation** | `build_from_triplets(3, {0,1,5}, {0,1,2}, {2,2})` silently truncated inputs and dropped row `5` -> `n=3, nnz=2`. | `build_from_triplets_checked` sets `valid_assembly = false`, returns `false`, records descriptive `assembly_error` (`mismatched_triplet_lengths`, `out_of_range_triplet`, `nonfinite_triplet`). |
| **4.3 `NaN` Initial Guess** | `solve_cg_amg` with `x0 = {0, NaN}` exited `conv=1, nonfinite=0, rel=0, reason=converged` (`std::max(0, NaN) == 0`). | Immediately returns `converged=false, nonfinite_detected=true, termination_reason="nonfinite_initial_guess"`; same for `solve_bicgstab` and `NaN` vectors in `vector_norm2`. |
| **4.4 Tiny RHS Floor (`2x = 2e-30`)** | `solve_cg_amg` exited at `iters=0, x=0, reason=converged` due to `b_norm = max(1e-18, ||b||_2)`. | Converges accurately to `x = 1e-30` (`true_rel <= 1e-12`). |
| **4.5 Uniform Scale ($10^{-20} A x = 10^{-20} b$)** | Both `solve_cg_amg` and `solve_bicgstab` aborted at `iters=0, reason=stagnated_breakdown` due to `1e-24`/`1e-28` thresholds. | Both converge in full accuracy on $10^{-20}$, $1$, and $10^{20}$ scaled systems via exponent-separated `ScaledDot` / `DLASSQ` norms. |
| **4.6 Positive-Diag Indefinite** | `[[2,5],[5,2]]` with RHS `{1,1}` stayed in $\lambda=+7$ mode (`p^T A p > 0`) and converged falsely. | Rejected upfront via congruence-invariant $LDL^T$ SPD check (`termination_reason="indefinite_operator_abort"`). |
| **4.8 `reynolds_number` Clamp** | `reynolds_number(..., mu=0 / -1 / 1e-20)` returned `1.225e19` for all three (`max(1e-18, mu)`). | Throws `std::invalid_argument` on `mu <= 0`, returns `1.225e21` for `mu = 1e-20`, returns `0.0` for `v = 0`. |
| **Thread Count Reporting** | `rep.omp_threads_used` returned `14` on `12x12x12` (`n=1728`) even though SpMV OpenMP pragma requires `n >= 8192`. | Accurately reports `threads=1` for `n < 8192` and `omp_get_max_threads()` for `n >= 8192`. |

---

## 4. `12x12x12` 3D Laplacian Benchmark (Before vs. After)

| Metric (`n = 1728, nnz = 11232`, `solve_cg_amg`, `rel_tol = 1e-10`) | Pre-Edit Baseline | Post-Edit Phase 4 (`ctest_amr_sparse`) |
|---|---|---|
| Converged | `true` (`1`) | `true` (`1`) |
| Iterations | `10` | `13` |
| Relative Residual `||b - Ax||_2 / ||b||_2` | `6.107e-11` | `3.552e-11` |
| Normwise Backward Error $\eta(x)$ | *(not computed)* | `1.060e-12` |
| Wall Time (ms) | `6.462 ms` | `5.883 ms` |
| Reported `omp_threads_used` | `14` (inaccurate for `n < 8192`) | `1` (accurate) |

*Note on Fixture G (`n = 16, 64, 256` 1D Poisson with $b=1$):* Because $\max |x_i| = n^2/8$ gives $\|A\|_\infty \|x\|_\infty / \|b\|_2 \approx 2048$ at $n = 256$, the irreducible IEEE-754 double forward-residual floor is $\sim 2 \times 10^{-12}$ ($\eta \approx 4 \times 10^{-16}$). Verified at achievable `rel_tol = 1e-11`: `n=256` converges in `33` iterations with `true_rel = 4.36e-12`, `eta = 4.13e-16`, `max_x_rel = 3.53e-15`. Similarly, during full-suite testing, `solve_mitc4_cantilever` (`1e16` root penalty giving `9.30e-8` forward floor vs `eta = 9.50e-22`) was upgraded to symmetric Dirichlet BC zeroing with `rel_tol = 1e-8`, and `solve_craig_bampton_cms_3d` (`n=240`, `eta = 4.81e-16`) was aligned to `rel_tol = 1e-9` while keeping full failure propagation.

---

## 5. Observed Verification Results (Post-Final Code Edit)

- **Native Release CTest (`ctest --test-dir apps/native/build -C Release --output-on-failure -j 4`):** **`17/17 passed` (`383.61 sec`)**, including `engineering_amr_sparse` (`0.33 sec`), `engineering_advanced_fea_adjoint` (`0.07 sec`), `engineering_enterprise_nx_pro` (`5.53 sec`), `engineering_arbitrary_3d_solvers` (`9.19 sec`), `engineering_mms_vv` (`383.60 sec`), `native_cad_tests` (`170.45 sec`), and `engineering_release_assert_guard` (`0.14 sec`).
- **Standalone Engineering Core Release CTest (`ctest --test-dir packages/engineering-core/build -C Release --output-on-failure -j 4`):** **`16/16 passed` (`304.87 sec`)** (`engineering_amr_sparse` `0.64 sec`, `engineering_mms_vv` `304.84 sec`).
- **Phase 4 Python Numerical Unit Suite (`python -m pytest tests/unit/test_phase4_numerical_computing.py -ra`):** **`4 passed in 0.63s`**.
- **Full Host Python Suite (`python -m pytest -q --tb=short`):** exited **`0`** (zero failures across all executed host unit and integration tests; optional `cadquery` tests run in `.local/cad-venv`).
- **OCCT / CadQuery CAD & Asset Suite (`.local\cad-venv\Scripts\python.exe`):**
  - Core CAD geometry & project assets (`--ignore=tests/cad/test_reusable_worker.py --ignore=tests/cad/test_worker_resources.py`): **`41 passed in 56.05s`** (`0 skipped, 0 failed`).
  - When all `55` tests under `tests/cad` and `tests/integration/test_project_assets.py` ran unfiltered on this 16 GB Windows host while free physical RAM was **`2042 MiB`**, `42 passed` and the `13` worker-admission tests (`test_reusable_worker.py`, `test_worker_resources.py`) failed admission as designed with `RuntimeError: CAD worker failed to start: resource_admission_refused: insufficient_memory_headroom`.
- **Native Desktop Smoke Modes (`AerodynamicsLab.exe --smoke-test --no-python` with `--4view`, `--library-demo`, `--mates-demo`, `--freeform-demo`):** **all 4 exited `0`**.
- **Governance & Contract Checks (`export_contracts`, `reconcile_registry`, `check_master_plan`, `build_scientific_dossier`, `generate_capability_matrix`):** all verified green after final documentation updates.
- **Open Limitations Retained Honestly:** Dedicated GPU/workstation scaling benchmarks (`P0D-022`, `P0D-027`), Phase 5+ CFD/FEA spatial/physical limitations, and all external physical lab validation gates (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`) remain explicitly open.
