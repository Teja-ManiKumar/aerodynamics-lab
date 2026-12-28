# Standard-atmosphere replay

Section 53 identified two software defects. Production source `2cdbdc583e7b9344fc663e779133285bef5fb132` repairs both. The native comparison used production objects built at `810dda00cd4b0a9d4ee67be035f641c41aa108aa` as the baseline. It then rebuilt the changed native object and linked it with the same archive. The replay exercised `run_coupled_aircraft_environment_case` and `solve_coupled_4way_multiphysics`.

## Native layer transitions

The old implementation held the 47 km geopotential state throughout the remaining accepted altitude range. Density stayed at `0.0014275266667897412 kg/m³` at geometric heights of 50, 60, 80 and 84.852 km. The repair integrates through the 47–51 km isothermal layer and the two layers above it. From 80 km geometric, it interpolates the standard molar-mass ratios before converting molecular-scale temperature to kinetic temperature and evaluates viscosity at that kinetic temperature. Both callers retain the supported input range of −500 to 84,852 geometric meters MSL. A temperature offset or override leaves the standard pressure profile fixed. [U.S. Standard Atmosphere, 1976, defining layers](https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf#page=19) · [Molecular-weight correction](https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf#page=25)

| Geometric altitude (m) | Repaired temperature (K) | Repaired density (kg/m³) | Repaired viscosity (Pa·s) |
| ---: | ---: | ---: | ---: |
| 50,000 | 270.650000 | 1.02687359 × 10⁻³ | 1.70367835 × 10⁻⁵ |
| 60,000 | 247.020885 | 3.09676187 × 10⁻⁴ | 1.58371893 × 10⁻⁵ |
| 80,000 | 198.638576 | 1.84578959 × 10⁻⁵ | 1.32080961 × 10⁻⁵ |
| 84,500 | 189.817858 | 8.92805856 × 10⁻⁶ | 1.27006692 × 10⁻⁵ |

The 32 native cases passed independent numerical hydrostatic integration, checks around all six internal boundaries, viscosity, fixed-pressure temperature overrides and input refusal. The comparison reconstructed pressure from the returned density, kinetic temperature and molar mass. The phase 8 native regression passed. These tests verify the atmospheric values supplied to the coupled cases. Flight, icing, structural and continuum-flow accuracy at these altitudes require separate evidence.

## Python atmosphere boundary and dry-air assumptions

The geometric height `32161.903222980898 m` maps to the allowed 32,000 geopotential meters. The old conversion returned `32000.000000000004 m` and refused it. Geometric inputs are now checked against their own equivalent bounds before conversion. The test exercises both supported endpoints and the adjacent out-of-range floating-point inputs. The directly supplied geopotential range remains −500 to 32,000 m.

The 23 Python cases cover pressure, temperature, density, both viscosities, speed of sound, geometric/geopotential agreement, moist density, support refusals and continuity. Moist density uses a vapor partial-pressure model over liquid water. Dynamic viscosity and speed of sound keep their dry-air approximations, and kinematic viscosity uses the calculated mixture density. The replay verifies the stated humidity equations and refusals. The guarded temperature interval is an implementation input limit. The replay does not establish empirical model accuracy throughout that interval. Seven focused locked Python tests passed.

## Evidence and qualification

The replay harness, independent numerical verifier, before and after CSVs, native phase 8 output and parsed results are in `.local/results/astra-f8-remaining/rc55-current/`. `atmosphere-reference-results.json` has SHA-256 `d3eb7329a26ff68e18c4c62629d668ffb6a1525e3551a360f77d2f60c194e6e8`. The repair has source-level regression evidence. Exact installed-release verification and remaining atmosphere-consuming workflow coverage are open.

## RC57 standard-atmosphere verification

The same independent verifier passed all 32 native and 23 Python cases on the clean RC57 build and checkout at `12ae2844cfb0687d11e6574c6db4f90f8010b2ac`. The bundled Windows Python replay verified the geometric endpoint `32161.903222980898 m`, returned `868.015776620215 Pa` and refused the next value above the supported range. This verifies the standard-atmosphere implementations and their declared assumptions for Section 53. Wider atmosphere-consuming workflows and physical acceptance keep their own requirements. [RC57 packaged endpoint](ASTRA-F8-RC57-WINDOWS-RECHECK.md)

The eight-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_12ae2844_CURRENT_STANDARD_ATMOSPHERE.zip` contains the source-bound numerical results, native CSV, replay programs and endpoint receipt. Its verified SHA-256 is `6d500fa1c8865c6b4a92d554abb455a25fcf782573ec1056b3734e273da2ad4d`.
