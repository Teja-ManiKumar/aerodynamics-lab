# EWIS route clearance and STEP preview

The local EWIS worker on `1c421c1` reported `COMPLIANT` for a 1 m wire passing through an axis-aligned keep-out centered 50 mm from the first connector. It also reported `COMPLIANT` with the connector inside the keep-out. Both STEP previews reopened as solid geometry with effectively zero clearance. The previous router sampled five fixed fractions of each chord. Its first sample fell beyond the narrow obstacle.

At `1448c8693cde3df3bdf5af8bc3e7cd73d1cc3954`, the worker checks the intersection interval of each complete line segment against each keep-out expanded by a cable radius and 6 mm clearance. A bounded search tries six offset directions when a direct segment is blocked. It checks every proposed segment against every keep-out and records the box IDs when clearance remains unresolved. The assembled STEP envelope uses the same routed segment coordinates and gauge radius. Cylinders and round joints bound the polyline without the overshoot observed with the earlier interpolating spline. A separate OCCT distance check refuses a conflicting solid. STEP replacement is atomic and a refused reevaluation preserves the prior file without returning it as the new result.

| Independent fixture | Baseline | Repaired result |
| --- | --- | --- |
| Straight run outside the keep-out | 115.8 mm solid-to-box clearance | 115.6 mm using the 16 AWG table radius. STEP readback volume is 6,157.5216010359945 mm³, matching a 1,000 mm × 1.4 mm radius cylinder. |
| Narrow keep-out near the first connector | Through the keep-out. Zero detours. | One detour and 18.0 mm solid-to-box clearance. |
| Keep-out centered at midspan | One detour and 10.8003 mm clearance. | One detour and 18.0 mm clearance with the solid bound to the routed envelope. |
| Tangency at the clearance threshold | Zero detours. | One detour and 18.0 mm clearance. |
| Connector inside the keep-out | `COMPLIANT` with STEP export. | `NON_COMPLIANT` with the conflicting box identified and STEP refused. |

For the straight run, a 3 A current through 1.05 m of 16 AWG cable at 25 °C gives 0.04400299575 V using the model's tabulated resistance and copper temperature coefficient. The worker displayed 0.044 V. The draft SVG passed XML readback for a connector name containing an ampersand. Both drawing formats carry the unvalidated engineering warning. The post-repair CAD suite passed eight tests including blocked-output preservation. Windows and WSL paired worker replays agreed on the five geometric and electrical outcomes. The WSL replay preceded the final atomic file-write change. An earlier broader run reported 19 passes and one staging error after the working branch changed during packaging. The clean checkout at `1448c86` passed all 20 CAD, acceptance and end-to-end tests, including the package tamper checks.

The bound applies to the tested axis-aligned keep-outs. The reported bend value is a preliminary waypoint screen. The native shortcut still supplies a fixed connector layout and live current estimates. Harness routing from actual imported assemblies, qualified wire ratings, manufactured bend verification, conducted and radiated EMI measurements, and standards acceptance remain open.

Evidence is under `.local/results/astra-f8-remaining/rc47-current/`. The baseline, paired WSL and final Windows receipts are `harness-before/receipt.json`, `harness-final-wsl/receipt.json` and `harness-atomic/receipt.json`. The normal functional suite is in `harness-atomic.xml`. The detached test receipts are under `rc48-current/harness-verification/`.
