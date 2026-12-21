# Conformal participant convergence and saved history

The original F8-04 finding requires convergence from every active participant, restoration of recorded solver and mesh identities and convergence on reopen, and a trajectory result digest derived from actual RK4 data.

Baseline `462dc94` correctly gated live coupled convergence, but reopening a deliberately conflicting record with a recorded structural refusal and aggregate `COMPLETED / CONVERGED` displayed the aggregate as authoritative. This was reproduced after the ordinary conformal workbench solve and normal project save/reopen.

## Paired replay

The 420 × 240 × 120 mm rounded-plate fixture used both a valid default cantilever support and an unmatched fixed-face ID, at 0 and 18 m/s. Source `1c15dad0458d3c71eb4dbf9d821b2c4d52456aa2` records independent fluid and structural statuses and restores them in Results and HTML.

| Case | CFD | Structure | Overall |
| --- | --- | --- | --- |
| Still air, supported | CONVERGED | CONVERGED | COMPLETED / CONVERGED |
| Still air, unmatched support | CONVERGED | UNAVAILABLE | PARTIAL / NOT_CONVERGED |
| Moving air, supported | NOT_CONVERGED | CONVERGED | PARTIAL / NOT_CONVERGED |
| Moving air, unmatched support | NOT_CONVERGED | UNAVAILABLE | PARTIAL / NOT_CONVERGED |

Windows and WSL preserved the solver label, mesh and result hashes, occurrence ID and participant statuses after reopen. Both rejected the conflicting aggregate interpretation in current and older project records, retaining the original raw evidence. The Windows Results panel showed the structural termination `UNMATCHED_OR_UNDERCONSTRAINED_BC_FACE_IDS`; both Windows and WSL HTML rendered the recorded failure. The Windows Fine still-air stock-quad control also preserved a converged fluid-only study with structural participation marked `NOT_APPLICABLE`. This still-air equilibrium is a numerical control, and the nonzero-speed stock quad remains unconverged.

Fresh Windows and WSL multirotor and fixed-wing RK4 runs each returned 321 samples. Both reproduced their own v5 trajectory digests and detected a 10⁻⁹ m perturbation. Windows and WSL fixed-wing digests matched. The multirotor digests differed across platforms. Historical RC1, RC14, RC18 and RC20 project files retained 13 records and their previously checked statuses, with stale mesh cases still explicit.

Three Windows native CTests passed in 216.16 seconds. Thirty Python report and document tests, Windows render smoke, the focused WSL workflow and repository consistency checks passed. This verifies F8-04's named software criteria. Converged flow on arbitrary geometries, broader N06 lineage and physical qualification remain open.

The local 67-entry evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_1c15dad_PARTICIPANT_CONVERGENCE.zip` passed ZIP integrity and every entry digest. SHA-256 `6a809c602a7f9b7d61f60eb212132ac027187a7d3dc7cb6cb31076beed9cfee2`.
