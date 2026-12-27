# Covariance admission and RC41 analytical recheck

## A139 covariance and comparison distance

At `68cb173`, covariance admission used a shared absolute tolerance with a floor of one. For marginal variances of `1e-18` and cross-covariance `2e-18`, the implied correlation is 2. The input passed admission. Propagating `X−Z` then reported covariance `−2e-18` and standard deviation zero. A one-dimensional negative variance produced a squared Mahalanobis distance near `−1e18`. Conditioning the raw dimensional matrix also refused a valid two-channel comparison after independent unit conversion.

Commit `ff3802a464a77e3bbf70afe34747b31e9ff354e9` validates dimensionless correlation, rejects negative variance and requires zero cross-covariance for deterministic axes. The global positive semidefinite check also catches matrices whose correlations are individually admissible but jointly impossible. The comparison function solves in standardized coordinates and requires a positive definite correlation matrix for the distance.

Windows and WSL replay refused all six invalid fixtures. Scaling the coordinates independently preserved the squared distance, with `1.3333333333333335` observed in both cases against `4/3`. The mixed-scale linear combination with a deterministic third input returned variance 3 against the analytic reference of 3. The final Windows regression ran 33 acceptance and credibility tests, all passing. The original failing tests, corrected outputs and source digests are in `uq-covariance/` in the local audit workspace. These tests establish the named software checks with synthetic inputs.

## RC41 analytical fixtures and governance

The independent section 117 fixture driver was linked separately against the Windows and WSL native-core libraries from `68cb173`. Both native executions agreed on every reported numeric output. The Windows locked Python environment checked the linear covariance cases. Eleven cases met the predeclared bounds, covering mass and centre of mass, the axial solid, generalized eigenpairs, free thermal expansion, conduction, DC, RC, depletion, electrical-to-thermal transfer with rollback, linear correlated uncertainty and the synthetic GCI. The nonlinear Gaussian-square fixture demonstrated the first-order limitation. The nominal point and zero derivative gave computed mean and variance of zero, while the exact moments are 1 and 2.

The source-matched certificates, historical protocol, driver sources, raw outputs and comparison script are in `current-release/analytical-reference/`. All five mandated governance commands passed at the same source using Python 3.11.9. Their outputs and exit codes are in `current-release/governance/`. The RC40 Windows workbench CTest also completed all 18 tests in 1,900.37 seconds at its own source, `ae2de38b9f2c98515ab831834fcabed727ce68b4`. These receipts are scoped to their identified builds and fixtures.

## A140 independent variance sensitivities

For independent standard normals X and Z, the variance of X + √3 Z is 4. The exact first-order indices are 0.25 and 0.75. At seed 1729 and 16,384 samples the original estimate was 0.255655 and 0.740517. Adding a constant of one million returned two zeroes. Multiplying by 1e-12 instead returned two unavailable values. A separate test produced a nonfinite hybrid response that passed through the index clamp. All three regression cases failed before the correction.

Commit `b4aa48d24da79c7f9380547e8500aa83c2884776` centers the second response vector before forming the covariance estimate. It removes the fixed dimensional cutoff for positive variances and rejects nonfinite model outputs. Windows and WSL replayed indices of 0.255562 and 0.740249. Both transformations preserved the indices within 1e-8, and both indices fell within 0.04 of their analytic values. The same run verified outcome accounting. Among 70 successes, 10 failures and 20 unresolved cases, the conditional success fraction was 0.875. The possible overall fraction ranged from 0.70 to 0.90. The all-unresolved case had no conditional rate.

The original 33 tests and three added regression cases passed from the clean source checkout. The five governance checks returned zero. Both environments repeated the six covariance refusals, squared comparison distance of 4/3 and linear variance of 3. The WSL replay used the prior portable runtime with the corrected source module. Both platforms loaded the identical module by SHA-256. These tests use synthetic inputs and supply no independent physical acceptance.

## RC41 extracted Windows replay

The unsigned Windows archive from `68cb173d294d6c091ff6578aef0cb86489c55a4a` contains 12,707 entries and 12,705 manifest payloads. The ZIP passed CRC checking and payload verification. The independent comparison matched all 354 production files. The extracted desktop passed the offline smoke test. An exact CAD plate returned 1.1560278772782064 kg, matching its reference. STEP and DXF export, reopening six studies with four stale and two current, and a Development report succeeded. The complete Windows native suite passed 18 of 18 tests in 2,164.76 seconds.

In a fresh unsaved stock quad, direct workbench input exercised Top, Front, Side, Back, Bot, Iso, Persp, Fit, Meas and 4V. Switching to four views showed four labeled panes. A second click restored one orthographic view. Measurement enabled the two-point prompt and disabling it restored selection. The Fit action enlarged the zoomed-out model and posted a scene-bounds message. The displayed mass stayed at 3.512 kg and revision stayed at 1. The 16 application captures in `current-release/view-cube-replay` establish partial control evidence on RC41. The native viewport implementation matches the corrected source file byte for byte.

| RC41 Windows artifact | SHA-256 |
| --- | --- |
| AerodynamicsLab-F8-Astra-RC41-68cb173d-win64.zip | `17b3a42a4b79f0908dca3d6cb31266f91e2f95dccad7132339a005ec657fb9c2` |
| AerodynamicsLab.exe | `c29a0fa381d654184cd730036a5ccccb142570cc49c388c4fbe5a3fcc9392cdd` |
| package_manifest.json | `96e508ba4e07e51128036433764093353ae651707dc00f5586af6a1c230619c4` |
| SBOM_CycloneDX.json | `aeddd6f922eab9b261d1eea67009dcc0fc206ea31e0ae70e509eea6ae5654947` |


## Independent numerical replay at the repaired source

The Windows analytical runner relinked the same reference driver with RC43 and imported its exact uncertainty implementation. Eleven cases met their original tolerances. The quadratic case again reported the first-order limitation. The principal comparisons are in `rc43-current/analytical-reference/windows.json`. The original RC41 native suite and ZIP replay retain their earlier revision.

## Historical archive discrepancy

The prior register recorded a 61-character hash for the UI01, UI04, UI05, UI07 and A108 version-conflict evidence. The available archive has SHA-256 `fda9b208af860b11f89e67f018e9b39efa1cb8b98f29fea671cfbc1d05418dc7`. The [preserved historical report](ASTRA-F8-VERSION-CONFLICT.md) records a different digest. All 28 current payloads matched their internal manifest and original local files byte for byte. The CRC checks passed. Historical container identity remains unresolved. The corrected register points to the locally measured archive. Its earlier identifiers are preserved in `reconciled/version-conflict-hash.json`. The 41 distinct direct and follow-up archive references in this recheck passed their current file-hash and CRC checks.
