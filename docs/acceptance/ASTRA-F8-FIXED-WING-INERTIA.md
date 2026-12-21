# Full body-frame inertia in fixed-wing screening

The native workbench estimates the assembly inertia tensor from component bounding-box extents and locations. The baseline native fixed-wing RK4 path extracted its three diagonal moments, and the desktop Python mission request omitted all products of inertia. The Python worker also ignored an explicitly supplied full tensor. A worker regression on the preceding source failed at the missing effective tensor. A native regression failed at the missing request tensor.

The repaired worker receives and echoes the full symmetric 3 × 3 SI tensor about the CoG in the engineering body frame. The native fixed-wing integrator uses the same geometric tensor and binds all its entries into the flight configuration digest. Both solvers integrate the rigid-body equation **I · dω/dt = τ − ω × (I · ω)**. The fixed-wing paths refuse an explicitly inconsistent mass/inertia configuration. The older diagonal-only inputs remain supported. Nonsymmetric, non-positive-definite and physically impossible full tensors are refused.

## Controlled assembly replays

The Fixed-Wing Trainer was tested with its stock assembly and with a local synthetic offset motor fixture (declared mass 0.103 kg, position (0.15, −0.35, 0.08) m). The custom fixture is a software perturbation and has no independent measured qualification. The stock mass was 2.203 kg. The modified mass was 2.306 kg. The modified assembly generated nonzero XY, XZ and YZ inertia entries. Each full-tensor result was compared with a solve using the same geometry, mass and diagonal entries and zero products of inertia.

| Modified assembly first-step angular velocity (rad/s) | Roll | Pitch | Yaw |
| --- | ---: | ---: | ---: |
| Native, full tensor | 0.198103 | −3.234657 | 0.274534 |
| Native, diagonal | 0 | −3.215525 | 0 |
| Python worker, full tensor | 0.013891 | −0.285764 | 0.023770 |
| Python worker, diagonal | 0 | −0.285766 | 0 |

The native configuration and trajectory digests differ across the paired native runs. The Python worker's effective inertia equals the full request element by element, and its result retains 121 time samples. The native and Python screening paths use their existing different controls and mission clocks. Each also passes a short analytic initial angular-momentum balance regression. The explicit mass-inertia mismatch was refused by both native dispatch and worker-request construction.

## Windows verification

The rebuilt native CAD and engineering mass CTest targets passed together in 149.70 seconds. A broader CTest run encountered a recovery autosave assertion before completing the native CAD target. All other 17 targets passed and a subsequent execution of the same full native CAD executable passed with short isolated state and temporary paths. The failed attempt is retained in the archive. The 27 focused Python tests and the broader 1,061-test physics and fixed-wing acceptance suite passed. The latter emitted one overflow warning in its pre-existing invalid relative-airflow rejection case. Desktop smoke and all five repository consistency checks passed.

Computer Use selected the Fixed-Wing Trainer and started the Python mission. The rebuilt application reported assembly inertia tensor screening and the worker completed with the replay timeline active. The native RK4 menu action reported 320 steps, 5.61 m maximum Z and 56.33 m X range. The trainer project saved in the isolated audit workspace. Both results are screening predictions. Assembly inertia remains a bounding-box approximation, and the worker's thrust and starting altitude remain estimated defaults.

## A22 remaining environmental input reproduction

The actual stock request was replayed for 0.025 seconds with dt = 0.006 seconds. Changing only the requested lateral wind to 4 m/s, or only the site altitude to 1,800 m, produced identical decoded effective configuration and telemetry to the calm case. These project inputs are presently ignored by the Python fixed-wing mission. This direct reproduction remains open under A22, together with wider flight-control and propulsion qualification.

The source is `89c1588582d97bb8a5c18b6f3a938e11b49d02ab` and the baseline is `9db6c6d28ef2427cd6d88c44c048da20dda12e50`. The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_89c1588_FIXED_WING_INERTIA.zip` contains 40 entries. SHA-256 `1a6eef9cbeb3827a7269d1d5abac6ba2760aa7ed7368fe67e0575c30843d3531`. ZIP integrity and all entry hashes passed. Exact-source remote CI, packaged candidate verification, additional host testing and independent physical acceptance remain open.
