# Fixed-wing environmental input transport and air-relative initialization

A22 previously documented an ignored worker airspeed, integration step and control request, and a separate native mass estimate. Earlier repairs verified those inputs and the full assembly inertia tensor. The latest controlled reproduction showed that the stock trainer worker also ignored wind and site altitude. A second native regression established that the native RK4 solver initialized ground velocity directly from a configured airspeed, thereby changing the actual initial airspeed in wind.

The repaired solvers initialize ground velocity from the requested air-relative velocity plus the effective world-frame wind. Aerodynamic calculations use air-relative velocity. The Python worker receives project wind, site altitude and temperature, and records its effective configuration. It uses the existing native steady turbulence scaling (1 + 0.5 × min(turbulence fraction, 0.6)). Site altitude establishes the local Z-up datum for the worker's geopotential MSL ISA atmosphere, and initial altitude remains a local height. The legacy OAT input is treated as the native tropospheric sea-level temperature offset from ISA's 15 °C; the ISA pressure profile and offset temperature are used for density and viscosity. For explicitly configured site altitude or OAT the worker also evaluates the initial Reynolds-dependent polar at the corresponding atmosphere. The native solver retains its existing constant-density screening model. These are calculated screening outputs, with no stochastic gust time history or measured environmental qualification.

## Matched stock-trainer requests

The three previously archived inputs were replayed byte for byte, with a fourth case changing the OAT from 25 to 35 °C. They share the same 0.025 s duration and 0.006 s maximum step. Archived baseline telemetry was identical across the calm, crosswind and high-site inputs. The corrected worker reports the following outcomes.

| Case | Initial density (kg/m³) | Effective lateral wind (m/s) | Final Y (m) | Final vertical velocity (m/s) |
| --- | ---: | ---: | ---: | ---: |
| Calm | 1.179338 | 0 | 0 | −0.0341703 |
| Requested 4 m/s crosswind | 1.179338 | 4.2 | 0.105 | −0.0341703 |
| Site altitude 1,800 m | 0.987043 | 0 | 0 | −0.0671440 |
| OAT 35 °C | 1.141034 | 0 | 0 | −0.0406807 |

The native workbench independently reproduced a 13.44 m lateral displacement over its 3.2-second screening run with 4.2 m/s effective crosswind. It preserved the calm native configuration and result digests from the preceding inertia replay. At a 1,800 m site and OAT 35 °C, combined with the same crosswind, native screening reported 0.957589 kg/m³ density, initial world velocity (18, 4.2, 0) m/s, and final X/Y/Z (57.8376, 13.44, 5.13604) m. The analytic uniform horizontal wind tests verify the full velocity/position offsets and unchanged angular rates and quaternion trajectory. Invalid wind, temperature, altitude and turbulence inputs are refused in the worker.

## Actual desktop request

The rebuilt app opened an isolated trainer project with wind Y = 4 m/s, site altitude 1,800 m, OAT 35 °C and 10% turbulence screening. The Python flight menu completed with a live replay timeline. The actual IPC input and output were preserved while the application was running. They record the assembly mass and tensor, effective 4.2 m/s wind, 1,800 m site, 20 K ISA temperature offset, 121 time samples and 5.04 m final Y. Re-executing that exact GUI worker request produced identical effective configuration and every telemetry value. Estimated thrust and starting altitude remain explicit defaults. The native flight menu reported 320 steps, 5.13 m maximum Z and 57.83 m X range, consistent with the native probe. The isolated project closed normally.

## Verification and disposition

The focused Python suite passed 36 tests and the broader physics/fixed-wing acceptance suite passed 1,070 tests, with its existing overflow warning in an invalid relative-airflow test. Windows native CAD and engineering mass CTest passed together in 139.93 seconds. The rebuilt independent 16-target CTest run passed in 20.53 seconds. This covers 17 distinct native tests on the repaired source. The long MMS suite passed on the immediately preceding production source and was rebuilt but not rerun here. The MMS fixed-wing check evaluates the unchanged reversed/near-zero flow admission function. Desktop smoke, the actual two-entrypoint UI replay and five repository consistency checks passed.

A22's named software input-transport and assembly-dispatch findings are fixed and regression-verified. Existing model limitations remain recorded. Propulsion and inertia sources remain estimates, the Python worker uses supplied constant controls, the native solver uses its screening controller, and independent flight/controller qualification remains open under N02, N09 and other scientific gates. The environment results establish correct supported input transport, frame handling and numerical response within these models.

Production source `72cc0ec109f4a5817b682306ca6eb1dcad5ed0e6`, preceding audit source `c9bbb6ae81d9d3ac7427e98edc60cbc850dacbb3`. Local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_72cc0ec_FIXED_WING_ENVIRONMENT.zip` has 44 entries. SHA-256 `3704a80e55adec945460c791e939b87aff6847fca0b4b08e5423d11da53e59aa`. ZIP integrity and all entry hashes passed. Exact-source remote CI and a new packaged candidate remain open.
