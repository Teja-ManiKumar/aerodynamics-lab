# Aerodynamics Lab — Original Phase 9: Universal Invention and Experimentation Report

**Starting Commit:** `3478de7655fa17655328dd5356d2d9fb968fb120`  
**Previous Green CI:** `https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/49162463736` (`6/6` jobs green)  
**Qualification Boundary:** Software verification, reduced-order custom concept exploration, and continuous electrothermal-mechanical safeguard verification complete; **independent physical validation remains OPEN** (`0/20` benchmark campaigns physically accepted in [`data/registry.json`](../../data/registry.json)).  
**Machine-Readable Evidence:** [`docs/review/vv_phase9_invention_experimentation.json`](vv_phase9_invention_experimentation.json) (preserving [`vv_phase8_multiphysics_env.json`](vv_phase8_multiphysics_env.json) and all earlier `vv_*` JSONs completely unmodified).

---

## 1. Incremental Classification (`RETAIN / EXTEND / REPAIR / ADD / DEFER`)

| Subsystem / File | Classification | Summary of Disposition |
|---|---|---|
| [`flight_rk4.hpp`](../../packages/engineering-core/include/lab/flight_rk4.hpp), [`flight_rk4.cpp`](../../packages/engineering-core/src/flight_rk4.cpp), [`multiphysics_coupled.{hpp,cpp}`](../../packages/engineering-core/src/multiphysics_coupled.cpp) | **REPAIR** | Enforced narrow Phase 8 entry safeguards: added resumable `initial_time_s`, `initial_soc_fraction`, `initial_pack_temp_c`, and `initial_energy_consumed_j` in `CoupledMultirotorConfig`; propagated `aborted`/`ok=false`/voltage cutoff/charge exhaustion/thermal exceedance across segments in `run_coupled_aircraft_environment_case`; computed continuous RK4-step trapezoidal $e_{\text{RMS}}$ and $e_{\max}$ across all `sample_count = 161` step samples (`measurement_interval_s = 0.8 s`); clarified `\|f^T u - u^T K u\|` structural equilibrium work note and kept reduced-order flutter unqualified. |
| [`universal_inventor.py`](../../packages/physics/dynamics/universal_inventor.py) | **REPAIR & EXTEND** | Removed silent substitution of `STARTER_INVENTIONS["hybrid_quad_afc_vtol"]` on empty/missing inputs; rejected unknown presets fail-closed; preserved empty component lists cleanly; rejected invalid nonpositive/nonfinite component masses/dimensions; supported full $3\times 3$ parallel-axis inertia tensor aggregation (`R_i I_i R_i^T + m_i((d_i \cdot d_i)I_3 - d_i d_i^T)`) with provenance distinguishing `EXPLICIT_TENSOR` vs `ESTIMATED_SPHERICAL_APPROX`; blocked unknown mechanisms (`UNSUPPORTED_MECHANISM_MODEL`) and labeled `prescribed_actuator` mathematical-only (`efficiency_or_power_inferred = False`); replaced `pinv + np.clip` and unscaled wrench norm with row-scaled `scipy.optimize.lsq_linear` bounded least squares + separate force (`N`) / moment (`N*m`) residuals; replaced single-boolean `invention_flyable` overclaim with explicit multi-axis `verdict_breakdown` (retaining `invention_flyable` strictly as deprecated compatibility alias). |
| [`desktop_runner.py`](../../packages/physics/scenarios/desktop_runner.py) | **REPAIR** | Replaced modulo `wx_gusts[step_idx % len(wx_gusts)]` indexing mismatch (`62.5x` accelerated loop) with physical time-indexed linear interpolation over `wx_dt_s` + explicit `end_policy` (`"hold_last"` / `"error"` / `"zero"`) and optional continuous position-time `WindField.velocity_at(x, y, z, t)` evaluation. |
| [`learning_experiments.py`](../../packages/desktop_worker/learning_experiments.py) | **EXTEND** | Added `compare_controlled_experiments` computing exact $\Delta y$ and relative change (`None` when $|y_0| \le 10^{-12}$) while auditing unrelated changes (`environment_conditions`, `numerical_solver_settings`, `random_seed`, `model_versions`, `qualification_status`), plus immutable `append_experiment_history` refusing overwrites. |
| [`bounded_sweep.py`](../../packages/optimization/bounded_sweep.py) & [`batch.py`](../../packages/optimization/batch.py) | **REPAIR** | Rejected unrecognized grid axes and constraint keys fail-closed; isolated invalid (`nonpositive`/`nonfinite`) and missing-data candidates (`INVALID_CANDIDATE`, `UNSUPPORTED_OR_MISSING_DATA`) without aborting remaining grid candidates; distinguished censored simulation horizon hits (`endurance_censored = True`, `endurance_to_warning_s = None`, `candidate_status = "CENSORED_AT_HORIZON"`) from measured depletion; marked reduced-order exploration caveats explicitly. |
| [`worker_ipc.{hpp,cpp}`](../../apps/native/src/worker_ipc.cpp), [`engineering_suites_ui.cpp`](../../apps/native/src/engineering_suites_ui.cpp), [`native_cad_tests.cpp`](../../apps/native/tests/native_cad_tests.cpp) | **EXTEND** | Added `WorkerIPC::build_custom_invention_payload_json` + `last_output_path()`, added `Run Current Project Assembly in Invention Sim` button in the `Invention & X-65 AFC` tab alongside presets, and verified the end-to-end 9-step custom-project invention -> modify -> compare -> DocumentV2 save/reopen workflow in `native_cad_tests`. |
| Phases 1–8 baselines, frozen WP1–WP3 contracts, `vv_after_phase_*` / `vv_phase5..8` JSONs, Electrophysics Lab | **RETAIN / DEFER** | Preserved intact; physical validation (`P0D-*` physical exit gates) and Phase 10+ work remain outside Phase 9. |

---

## 2. Baseline Defects Reproduced Prior to Edits (`3478de76`)

1. **Phase 8 State Discontinuity (`multiphysics_coupled.cpp`):**
   On a constant-wind `0.8 s` trajectory (`dt = 0.005 s`), 4-segment `run_coupled_aircraft_environment_case` reset `soc = 1.0`, `temp_c = ambient_temp_c`, and `t = 0.0` per `0.2 s` segment (`seg_soc = 99.98474521%`, `seg_temp = 15.007536 C`, `seg_E = 538.476461 J`, only `4` endpoint altitude checks) vs a continuous `0.8 s` RK4 solve (`cont_soc = 99.93898084%`, `cont_temp = 15.030099 C`, `cont_E = 538.446302 J`, `diff_E = -0.030159 J`).
2. **Silent Preset Substitution & Overclaiming Verdict (`universal_inventor.py`):**
   Passing explicitly empty lists (`"surfaces": [], "effectors": []`) or an unknown preset (`"preset": "nonexistent_alien_disc"`) silently injected `STARTER_INVENTIONS["hybrid_quad_afc_vtol"]` (`surface_count = 2`, `effector_count = 6`, `invention_flyable = True`), while linear trim mixed `N` and `N*m` in an unscaled Euclidean norm over clipped pseudoinverses.
3. **Environmental Timing Mismatch (`desktop_runner.py`):**
   Sampled 64 turbulence steps generated at `0.25 s` spacing via `wx_gusts[step_idx % len(wx_gusts)]` inside a `0.004 s` RK4 loop, compressing `16 s` of weather into `0.256 s` and wrapping periodically.
4. **Sweep Silent Ignore & Horizon Censorship (`bounded_sweep.py`, `batch.py`):**
   Unrecognized grid axis `"bogus_axis"` and constraint `"bogus_constraint"` were ignored silently (`total_candidates = 1`), and tight horizons (`max_endurance_s = 60.0`) returned `endurance_to_warning_s = None` with empty `flags = []`.

---

## 3. Verified Safeguards & Mandatory Phase 9 Fixture Results

### 3.1 Narrow Phase 8 Safeguards ([`vv_phase9_invention_experimentation.json`](vv_phase9_invention_experimentation.json))

- **`cont_vs_segmented_parity_ok = true`**: Continuous `1 x 0.8 s` vs `4 x 0.2 s` constant-wind runs agree to exact precision (`cont_energy_j = 538.446`, `seg_energy_j = 538.446`, `diff_E < 1e-9`; `cont_soc_pct = 99.939`, `seg_soc_pct = 99.939`, `diff_soc < 1e-12`; `161` RK4 samples each).
- **`early_voltage_cutoff_aborts_ok = true`**, **`early_charge_exhaustion_aborts_ok = true`**, **`early_thermal_limit_aborts_ok = true`**: All three modeled limit events terminate immediately inside the failing segment (`ok = false`, `aborted = true`, `terminated_early = true`, `completed_segments < 4`), without resetting battery state to continue.
- **`continuous_rk4_trajectory_metrics_ok = true`**: Corrected 4-case suite uses `RK4_STEP_CONTINUOUS_INTEGRATION` over `161` RK4 steps (`measurement_interval_s = 0.8 s`), yielding `Severe_1MinusCos_Gust` `rms_altitude_error_m = 0.0668342 m`, `max_altitude_excursion_m = 0.138668 m` and `Combined_Adverse_Icing_Gust` `rms_altitude_error_m = 0.0459057 m`, `max_altitude_excursion_m = 0.0950859 m`.

### 3.2 Mandatory Fixtures A–L

- **Python Fixtures A–K** ([`test_phase9_invention_experimentation.py`](../../tests/unit/test_phase9_invention_experimentation.py), `7/7 passed`): Preset integrity & unknown preset rejection; explicitly empty & missing component checks; unsupported `"anti_gravity_drive"` refusal vs intentional `"prescribed_actuator"`; explicit $3\times 3$ parallel-axis tensor inertia & fail-closed negative mass rejection; exact saved snapshot reproduction, controlled `+0.6 kg` comparison & unrelated-seed warning flag, immutable append-only experiment ledger; `desktop_runner` short-sequence error & `WindField` coupling + overload abort propagation; sweep axis/constraint validation, invalid/missing candidate retention, and censored `60.0 s` horizon classification.
- **Native Custom-Project Workflow Fixture L** ([`native_cad_tests.cpp`](../../apps/native/tests/native_cad_tests.cpp) Section 9): Built `Custom_Civilian_Survey_VTOL` assembly via `WorkerIPC::build_custom_invention_payload_json`, executed `invent-vehicle-sim` (`input_valid = true`, `physical_model_available = true`, `mathematical_feasibility = true`, `scientific_qualification = "REDUCED_ORDER_UNQUALIFIED"`, `independent_physical_validation = "UNVALIDATED"`), bumped payload mass `+1.5 kg` and revision `rev2`, verified `mass_v2 - mass_v1 ≈ 1.5 kg`, attached evidence `DocumentEvidenceRecord`, and verified full DocumentV2 save/reopen persistence.

### 3.3 Final Local Verification Receipts (After Final Code Edits)

- `packages/engineering-core/build` Release CTest: **`16/16 passed`** (`323.30s` real time, including `ctest_mms_vv` `--phase8-fast` & `--phase9-fast` `passed=1`).
- `apps/native/build` Release CTest: **`17/17 passed`** (`404.99s` real time, including `native_cad_tests` Section 9 in `81.78s`).
- `AerodynamicsLab.exe --smoke-test --no-python` (default, `--4view`, `--cp`, `--stress`): **`4/4` exited `0`**.
- `.local\cad-venv` CAD & project-assets (`tests/cad`, `tests/integration/test_project_assets.py`): **`55 passed`** (`103.82s`).
- `.local\cad-venv` worker lifecycle (`reusable_worker`, `worker_resources`, `worker_admission`, `record_locking`, `retirement`): **`33 passed`** (`59.66s`).
- Full host `python -m pytest -v --tb=short`: **`1544 passed, 27 skipped`** (`0 failures`, `1216.81s`, including `7/7` in `test_phase9_invention_experimentation.py`).

---

## 4. Remaining Limitations & Open Physical Gates

- All `20` benchmark campaigns remain `DEVELOPMENT` (`0/20` physically accepted). Physical prototyping and flight-test validation of custom user-invented vehicles are Phase 10+ / physical gates.
- `universal_inventor` remains a reduced-order 6-DoF rigid-body + thin-wing linear-lift exploration tool (`REDUCED_ORDER_UNQUALIFIED`), not a high-fidelity CFD/FEA multibody solver or airworthiness certification tool.
- Prescribing kinematics (`prescribed_actuator` / `prescribed_kinematic_motion`) intentionally leaves actuator efficiency and electrical/shaft power uninferred (`efficiency_or_power_inferred = False`).
