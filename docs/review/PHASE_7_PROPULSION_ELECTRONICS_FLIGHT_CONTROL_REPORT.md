# Aerodynamics Lab — Original Phase 7: Propulsion, Electronics, Flight Dynamics and Control

**Starting commit:** `63528f64229de71654313ff20c19726332d004a5`  
**Previous green CI:** [`48252897790`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/48252897790) (`6/6` jobs)  
**Scope:** Original Phase 7 only — targeted repairs, extensions, and independent verification across aircraft propulsion, lumped motor/ESC & resistive Kirchhoff distribution networks, 2-RC battery electro-thermal energy balance, 6-DoF rigid-body & coupled multirotor flight dynamics, fixed-wing aerodynamic flow applicability, linear/LQR/Bode control stability, 15-state ES-EKF estimator updates, MAVLink v2 wire interoperability, and truthful HIL classification. Preserves Phases 1–6 baselines, frozen WP1–WP3 `1.0` contracts, frozen historical `vv_*` evidence JSONs, and Electrophysics Lab isolation unchanged.

---

## 1. Preserved Credited Work & Historical Evidence

Preserved bit-identical under `docs/review/`:
- All `vv_after_phase_*.json`, [`vv_phase5_force_balance.json`](vv_phase5_force_balance.json), [`vv_phase6_structural_thermal.json`](vv_phase6_structural_thermal.json)

Phase 6 report clarification applied (without modifying historical JSON data):
- Updated [`PHASE_6_STRUCTURAL_MATERIALS_THERMAL_REPORT.md`](PHASE_6_STRUCTURAL_MATERIALS_THERMAL_REPORT.md) §5.1 Fixture B2 line to record the actual Poisson ratio `nu = 0.33` and small-strain analytical reference `-3K*alpha*dT ~= -236.765 MPa` separately from the computed Total Lagrangian `-236.901 MPa`.

Separate Phase 7 machine-readable numerical evidence added:
- [`vv_phase7_propulsion_flight_control.json`](vv_phase7_propulsion_flight_control.json)

Credited prior Phase 7 foundations preserved intact:
- Measured static powertrain interpolation (`dataset.py`), quadratic battery power-collapse envelope & bisection crossing (`battery.py`), ESC checks (`esc.py`), static powertrain solver (`powertrain.py`), branch limits (`branches.py`)
- M24 canonical signed axial propeller model (`axial_prop.py`: $J=V/(nD)$, $T=C_T\rho n^2 D^4$, $P=C_P\rho n^3 D^5$, windmilling preservation, zero extrapolation)
- 6-DoF rigid body + Hamilton `wxyz` quaternion kinematics (`rigid_body.py`, `quaternion.py`), control mixer (`mixer.py`), anti-windup PID (`pid.py`), deterministic RK4 simulation (`simulation.py`, `quadrotor.py`), EWIS 3D cable harness (`ewis_harness.py`), MISRA-C:2012 control compiler (`control_compiler_pro.cpp`), flight validation pipelines (`propulsion.py`, `hil_evidence.py`, M21–M25 campaigns)

---

## 2. Capability Classification (`RETAIN / EXTEND / REPAIR / ADD / DEFER`)

| Subsystem / File | Classification | Summary of Decision |
|---|---|---|
| Measured propulsion tables, quadratic battery collapse, axial M24 regime, rigid body, quaternion math, PID, mixer | **RETAIN / EXTEND** | Preserved M24/P0A-006/P0A-009 contracts intact; extended `axial_prop.py` with explicit $\eta_{\text{prop}}=J C_T/C_P$ (0 at static $V=0$, distinct from hover FOM, `None` in windmilling) |
| 2-RC electro-thermal battery (`packages/physics/propulsion/thevenin_battery.py`) | **REPAIR** | Replaced endpoint steady heating $I^2(R_0+R_1+R_2)$ with exact interval-integrated RC dissipation $\int v_j^2/R_j\,dt$ and exact ZOH affine thermal balance; enforced SOC depletion cutoff and positive finite parameter validation |
| Motor/ESC power conservation & DC electrical network (`packages/physics/propulsion/electrical_network.py`) | **ADD** | Added lumped SI DC motor/ESC model ($V = IR + L\,dI/dt + K_e\omega$, $P_{\text{in}} = P_{\text{out}} + P_{\text{loss}} + \dot{E}_{\text{stored}}$, fail-closed convention & torque/current/voltage checks) and nodal KCL/KVL resistivity solver ($R = \rho_e L/A$, open-circuit/disconnected-source rejection) |
| Native 6-DoF flight RK4 & coupled multirotor (`flight_rk4.{hpp,cpp}`, `sixdof_fixed_wing.py`) | **REPAIR / EXTEND** | Replaced silent zero/NaN quaternion identity fallback with `normalize_quat_checked`; removed `max(0.5, u)` / `max(1e-6, u)` clamping to fail closed on reversed ($u \le 0$) and near-zero ($V < 2\text{ m/s}$) flow; removed `max(0.1, current_per_n_a)` clamp; added full $3\times 3$ SPD inertia & component-rotor coupled electro-thermal `run_coupled_multirotor_rk4` |
| Linear flight control stability, LQR & Bode (`controls_and_systems.{hpp,cpp}`, `eigen_lqr_bode.py`, `control_compiler_pro.cpp`) | **REPAIR** | Removed `-max(0.05, ...)` on `cm_alpha` and positive damping/eigenvalue floors; added exact 2x2 eigenpair & residual checks; replaced 200-step Euler CARE with exact residual-verified closed-form CARE; replaced fabricated `24 dB / 75 deg` Bode defaults & `max(0, pm)` clamping with fine crossover interpolation; removed hardcoded `ekf15_pos_std_m=0.24` and `hil_mavlink_ready=true` |
| Estimators & GNC loop (`ekf_estimator.py`, `gnc_autopilot_hil.py`, `engineering_suites_ui.cpp`) | **REPAIR** | Added missing attitude error `dx[6:9]` quaternion update + symmetric covariance projection in `EsEkf15.update_gps_baro`; routed autopilot angular rate to delayed bias-corrected IMU (`delayed_gyro - ekf.bg`) instead of `om_true`; updated UI display for nonfinite Bode/open-loop EKF fields |
| MAVLink v2 codec & HIL probe (`hil_serial.py`) | **REPAIR** | Fixed `#93 HIL_ACTUATOR_CONTROLS` wire struct from `<Q16fBQ` to official `<QQ16fB`; returned all 16 float channels; rejected nonzero `incompat_flags` (e.g., `0x01` signed) and frame length mismatches; separated `synthetic_packet_injection` vs live OS serial transport; replaced `decoded_motor_pwm` with explicit normalized labels |
| Physical FC hardware bench (`P0D-018`), battery dyno (`P0A-027..030`), environmental/icing multiphysics (Phase 8) | **DEFER** | Preserved open hardware/experimental gates and deferred environmental coupling to Original Phase 8 |

---

## 3. Baseline Defects Reproduced (Before Edits at `63528f6`)

| Defect | Baseline Observation (`63528f6`) | Cause & Impact |
|---|---|---|
| `thevenin_battery.py` transient heating | At $t=0^+$ (`40 A`, unpolarized), `implied_p_heat = 60.8000 W` vs true `28.8000 W` ($I^2 R_0$) | Used $I^2(R_0+R_1+R_2)$, overestimating initial resistor dissipation by `+32.0 W` (+111%) and ignoring RC capacitive energy storage |
| `hil_serial.py` MAVLink `#93` wire order & truncation | Packed `<Q16fBQ` (`plen=73`); `<QQ16fB` decoder read `flags=4453159313431383245` & `ch0=0.15` (expected `0.05`); returned only 8 channels | Misplaced `flags` (`uint64`) after `mode` and sliced `[1:9]` instead of official `#93` 16-channel order |
| `controls_and_systems.cpp` & `eigen_lqr_bode.py` negative static margin | `SM = -0.15` returned `sp_wn=9.407, sp_zeta=0.955, modes_stable=1, gm=8.58 dB, pm=58.06 deg` | Clamped `cm_alpha = -max(0.05, ...)` and positive damping floors concealed divergent pitch instability |
| `controls_and_systems.cpp` low-gain Bode & hardcoded EKF/HIL | `pid_kp=0.05, ki=kd=0` returned `gm=24.00 dB, pm=75.00 deg, margins_ok=1`; `ekf15_std=0.24`, `hil=1` | Initialized fixed fallback margins and hardcoded uncomputed EKF/HIL flags |
| `flight_rk4.cpp` & `sixdof_fixed_wing.py` reversed flow & current floor | `vel_body=(-10, 0, 0)` returned `alpha_deg=0, cl=0.28`; `current_per_n_a=-5.0` ran with `min_v=25.1205 V` | Clamped `u` via `max(0.5, u)` / `max(1e-6, u)` and current factor via `max(0.1, ...)` |
| `ekf_estimator.py` `EsEkf15` & `gnc_autopilot_hil.py` | `dx[6:9]` attitude correction dropped in `EsEkf15.update_gps_baro`; autopilot read `om_true[0..1]` | Missing quaternion injection & oracle rate leak into controller |

---

## 4. Analytical & Negative Verification Results

### 4.1 2-RC Battery Electro-Thermal Energy Accounting (`thevenin_battery.py`)
- **$t=0^+$ unpolarized (`40 A, dt=1e-4 s`):** `p_loss_w[0] = 28.800000 W` (`== I^2 R_0 = 28.800000 W`, RC dissipation = 0), `electrical_energy_balance_err_j = 0.000e+00 J`, `thermal_energy_balance_err_j = 1.268e-13 J`.
- **Steady polarization limit (`30 A x 100 s`):** `final_p_loss_w = 34.199999 W` (`-> I^2(R_0+R_1+R_2) = 34.200000 W`), `electrical_energy_balance_err_j = 0.000e+00 J`, `thermal_energy_balance_err_j = 6.321e-11 J`.
- **Pulse load + zero-current relaxation (`35 A` then `0 A`):** `R_loss = 127.474 J`, `E_rc = 1.4167 J`, `electrical_energy_balance_err_j = 0.000e+00 J`, `thermal_energy_balance_err_j = 2.416e-12 J`.
- **Timestep refinement (`dt = 1.0, 0.1, 0.01 s`):** all `< 1e-8 J` energy-balance residual; SOC exhaustion & negative/invalid RC parameters fail closed.

### 4.2 Propulsion, Motor/ESC & Kirchhoff Network (`axial_prop.py`, `electrical_network.py`)
- **Axial prop:** Cruise $\eta_{\text{prop}} = J C_T / C_P$ matches shaft power ratio within `1e-12`; windmilling ($C_T < 0$) returns negative thrust and `eta_prop = None`; `rpm = 0`, `V_a < 0`, out-of-envelope $J/\text{RPM}$ fail with `AxialEnvelopeError`.
- **Motor/ESC (`22.2 V`, `duty=0.80`, dynamic `di/dt=50`, `domega/dt=120`):** `Pin = 285.4188 W`, `Pout = 233.6030 W`, `Ploss = 44.2151 W`, `Pstor = 7.6007 W`, exact balance error `0.000e+00 W`, `eta = 0.8185` (unclamped); excessive torque or incompatible `BLDC_PHASE_RMS` convention fail closed.
- **Electrical DC Network:** Copper bus + ESC branch gives `V_PDB = 23.94924 V`, `V_ESC1 = 23.88463 V`, `Ploss = 2.3074 W`, `max_kcl_residual_a = 3.245e-12 A`, `power_balance_err_w = 4.093e-12 W`; empty sources (`disconnected_power_source`), floating load (`open_circuit`), and contradictory sources fail closed.

### 4.3 Flight Dynamics, Control Stability, MAVLink & Coupled Aircraft (`vv_phase7_propulsion_flight_control.json`)
- **Hover (`m=2 kg`, 4 symmetric rotors `T_each = 4.903325 N`):** `hover_force_err_n = 0`, `hover_torque_err_nm = 0`.
- **Asymmetric Rotor Mapping:** `asym_torque_err_nm = 0`.
- **Torque-Free Asymmetric Rigid Body ($I = \operatorname{diag}(0.04, 0.07, 0.11)$):** `torque_free_angmom_rel_err = 9.13283e-13`, `torque_free_ke_rel_err = 9.87257e-14`.
- **Constant Vertical Acceleration & Partial Final Timestep (`dt=0.01`, `duration=0.403`):** `const_accel_pos_err_m = 2.22045e-16 m`; nonfinite & zero-norm quaternions rejected (`nonfinite_quat_rejected_ok = true`).
- **Fixed-Wing Applicability:** Reversed axial flow (`u = -10 m/s`) and near-zero flow (`< 2 m/s`) rejected in both C++ (`fixed_wing_reversed_rejected_ok = true`) and Python (`sixdof_fixed_wing.py`).
- **Control Fixtures (`controls_and_systems.cpp` & `eigen_lqr_bode.py`):**
  - `A = diag(-1, -2)` stable vs `A = diag(-1, +0.2)` unstable (`diag_stable_vs_unstable_ok = true`).
  - `SM = -0.15` gives `cm_alpha = +0.735`, `max_eig_real = +1.96724`, `modes_stable = false` (`neg_static_margin_unmasked_ok = true`).
  - Low-gain `pid_kp=0.05` returns nonfinite `bode_phase_margin_finite = false`, `NaN`/`None` (`no_crossover_honest_ok = true`).
  - Nominal CARE (`13.268 rad/s`, `zeta = 0.677`, `gm = 8.95 dB`, `pm = 70.49 deg`): C++ closed-form CARE residual `1.77636e-15`, Python SciPy ARE residual `4.619e-14`, `ekf15_pos_std_available = false`, `hil_mavlink_ready = false`.
- **MAVLink v2 Independent Golden Fixture (`#93`, `CRC_EXTRA = 47`, `<QQ16fB`):** Byte-exact match with independently serialized frame across all 16 control channels, `flags`, `time_usec`, and `mode`; `incompat_flags = 0x01` rejected; `run_hil_bridge_probe` classifies static `serial_rx_bytes` honestly as `"synthetic_packet_injection"` with `physical_board_connected = false`.
- **Integrated Coupled Aircraft System:** Both C++ (`nominal_min_bus_v = 24.3735 V`, `degraded_r0_min_bus_v = 19.9106 V`, `nominal_pack_temp_c = 25.0416 C`, `degraded_r0_pack_temp_c = 25.2664 C`, actuator saturation flagged) and Python coupled closed-loop rotor + PID + `SensorModel` + bus wiring + 2-RC battery experiments propagate battery/wiring parameter shifts causally.

---

## 5. Changed Files

- Added: `packages/physics/propulsion/electrical_network.py`, `docs/review/vv_phase7_propulsion_flight_control.json`, `docs/review/PHASE_7_PROPULSION_ELECTRONICS_FLIGHT_CONTROL_REPORT.md`, `tests/unit/test_phase7_propulsion_flight_control.py`
- Modified C++/UI/Tests: `packages/engineering-core/include/lab/{flight_rk4,controls_and_systems,verification_vv}.hpp`, `packages/engineering-core/src/{flight_rk4,controls_and_systems,control_compiler_pro,verification_vv}.cpp`, `packages/engineering-core/tests/{mass_properties_test,test_mms_vv}.cpp`, `apps/native/src/engineering_suites_ui.cpp`
- Modified Python/Tests/Docs: `packages/physics/propulsion/thevenin_battery.py`, `packages/physics/aerodynamics/{axial_prop,sixdof_fixed_wing}.py`, `packages/physics/controller/eigen_lqr_bode.py`, `packages/physics/autonomy/{hil_serial,ekf_estimator,gnc_autopilot_hil}.py`, `tests/integration/test_hil_and_installer.py`, `docs/review/{PHASE_6_STRUCTURAL_MATERIALS_THERMAL_REPORT,PHASE_1_BASELINE_CLOSEOUT,GPT_6_2_INDEPENDENT_REVIEW_DOSSIER}.md`

---

## 6. Verification Ledger (Observed Results on Local `win32`)

1. **`packages/engineering-core/build` Release CTest:** **`16/16 passed` (`100%`, `347.77 sec`)** including `engineering_mms_vv` (`333.27 sec`, `--phase7-fast`), `engineering_mass_properties`, `ctest_cpp_core_pro`, `ctest_coupled_ekf_swarm`, `ctest_cad_hil_uq`, `engineering_release_assert_guard`.
2. **`apps/native/build` Release CTest:** **`17/17 passed` (`100%`, `438.69 sec`)** including `native_cad_tests` (`98.68 sec`) and `engineering_mms_vv` (`326.03 sec`).
3. **Native Desktop GUI Smoke Modes (`AerodynamicsLab.exe --smoke-test --no-python`):** **`4/4` exited `0`** (`default`, `--viscous-cfd`, `--nonlinear-fea`, `--cfd-fea-demo`).
4. **Full Host Python Test Suite (`python -m pytest -v --tb=short`):** **`1529 passed, 27 skipped` (`0 failures`, `exit 0`, `1247.04s`)** including `tests/unit/test_phase7_propulsion_flight_control.py` (`5/5 passed`), `tests/acceptance/test_phase0_production_engines.py`, `tests/acceptance/test_comprehensive_engineering_suites.py`, `tests/integration/test_hil_and_installer.py`, `tests/autonomy/test_gnc_autopilot_hil.py`, `tests/physics/test_propulsion.py`, `tests/physics/test_controller.py`.
5. **Locked `.local/cad-venv` CAD & Worker Suites (Host RAM `6860.5 / 15865.6 MiB` free):**
   - `tests/cad tests/integration/test_project_assets.py`: **`55 passed` (`exit 0`, `110.51s`)** including all `9` `test_reusable_worker.py` and `5` `test_worker_resources.py` tests.
   - Worker admission/locking/retirement suite: **`33 passed` (`exit 0`, `60.83s`)** (`CAD_CANCEL_RECEIPT`: `100.0%` owned resident reclaimed).
6. **Governance & Contract Checks (`5/5` exited `0`):** `export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`.

---

## 7. Remaining Scientific & Hardware Blockers

- **Software Acceptance Status:** Original Phase 7 is **`SOFTWARE_VERIFIED`** within its declared propulsion, lumped electrical/electro-thermal, rigid-body, fixed-wing linearized/non-stall, LQR/Bode, EKF, and MAVLink software scope.
- **Honest Blockers Remaining Open:**
  - Live physical Pixhawk/ArduPilot/PX4 closed-loop HIL execution (`P0D-018`) and dyno/battery discharge campaigns (`P0A-027..030`) remain unvalidated physically (`0/20` registry campaigns).
  - Propeller windmilling/reverse-flow/vortex-ring and deep post-stall / reversed fixed-wing regimes ($V < 2\text{ m/s}$ or $u \le 0$) remain explicitly unmodeled and refused.
  - Component catalog entries (`data/components/**`) and lumped motor parameters remain `"UNVERIFIED_ESTIMATE"` until matched to bench dyne/impedance measurements; environmental icing/adversarial weather multiphysics belong to Phase 8.
