# DO-330 / DO-178C Tool Qualification & Traceability Kit

> **Status:** `USER_ENVIRONMENT_QUALIFICATION_TEMPLATE` — NOT FAA/EASA pre-certified. Provides PSAC/TQP/TOR structure and bidirectional requirement traceability for user-environment qualification.

## Core Documents

- **PSAC**: Plan for Software Aspects of Certification (Template) (`DAL-C / DAL-B Template Mapping`)
- **TQP**: Tool Qualification Plan (DO-330 TQL-5 Verification / Template) (`verify_sil_compiled_equivalence (< 1e-11 Nm SIL parity)`)
- **TOR**: Tool Operational Requirements (MISRA-C:2012 Attitude Controller)

## Bidirectional Requirement Traceability Matrix

| Requirement | Implementation | Verification | TQL Target |
|---|---|---|---|
| `REQ-FC-001`: Use deterministic fixed-step dt_s > 0 with finite state/reference checks (fail-closed zero torque on non-finite input). | `packages/physics/autonomy/misra_codegen.py :: aero_fc_step` | `tests/unit/test_misra_codegen_and_do330.py :: test_sil_compiled_equivalence_and_nan_fail_closed` | `TQL-5 (Verification) / Template TQL-1` |
| `REQ-FC-002`: Compute pitch tracking error e_theta = ref_theta_rad - theta_rad and rate error e_q = ref_q_rad_s - q_rad_s in radians. | `packages/physics/autonomy/misra_codegen.py :: aero_fc_step` | `tests/unit/test_misra_codegen_and_do330.py :: test_sil_compiled_equivalence_and_nan_fail_closed` | `TQL-5` |
| `REQ-FC-003`: Accumulate bounded anti-windup integral state within [-max_integral_rad_s, +max_integral_rad_s]. | `packages/physics/autonomy/misra_codegen.py :: aero_fc_clamp` | `tests/unit/test_misra_codegen_and_do330.py :: test_anti_windup_and_torque_saturation` | `TQL-5` |
| `REQ-FC-004`: Evaluate PID/PD-like control law u = kp_theta * e_theta + kd_q * e_q + ki_theta * integral_err. | `packages/physics/autonomy/misra_codegen.py :: aero_fc_step` | `tests/unit/test_misra_codegen_and_do330.py :: test_sil_compiled_equivalence_and_nan_fail_closed` | `TQL-5` |
| `REQ-FC-005`: Saturate delivered pitch torque command strictly within [-max_torque_nm, +max_torque_nm]. | `packages/physics/autonomy/misra_codegen.py :: aero_fc_clamp` | `tests/unit/test_misra_codegen_and_do330.py :: test_anti_windup_and_torque_saturation` | `TQL-5` |
| `REQ-FC-006`: Avoid dynamic memory allocation, recursion, goto, and unbounded loops. | `packages/physics/autonomy/misra_codegen.py :: audit_misra_c2012_rules` | `tests/unit/test_misra_codegen_and_do330.py :: test_misra_static_rules_and_traceability` | `TQL-5` |
| `REQ-SOLVER-001`: FVM RANS PDE, HLLC compressible shock, Mortar load transfer, and CZM/CMS solvers satisfy conservation checks. | `packages/physics/aerodynamics/rans_and_area_rule.py + packages/engineering-core/src/solver_upgrades_g04_g30.cpp + packages/engineering-core/src/fea_enterprise_pro.cpp` | `ctest: engineering_g04_g30_solvers, engineering_enterprise_nx_pro + pytest: test_comprehensive_engineering_suites.py` | `TQL-5` |
