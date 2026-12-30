# RC57 thermal reference checks

The clean RC57 Windows engineering core at `12ae2844cfb0687d11e6574c6db4f90f8010b2ac` passed 32 independently computed measurements and refusal controls for Section 60. The replay uses the linked production steady, transient and coupled thermal solvers on analytic fixtures.

| Fixture | Independent result | Observed result |
| --- | ---: | ---: |
| Single homogeneous slab | 400 W hot and cold reactions | 399.999999999998 W in, 400.000000000003 W out |
| Two slabs, conductivities 50 and 200 W/(m·K) | 380 K interface and 320 W across both slabs | 380.0000000000001 K and 320.000000000002 W at the cold end |
| Prescribed heat flux | 100 W into a 0.04 m² face, 325 K at that face | 100.00000000000001 W and 325.0000000000003 K |
| Radiation at equal temperature | Uniform 330 K and zero heat transfer | 330 K and zero flux at both boundaries |
| Insulated heating | A 1 K increase and 12,150 J/m² stored | 0.99999999999909 K and 12,149.99999998895 J/m² |
| Two bodies exchanging heat | 324.816364414 K and 302.591817793 K | 324.816364970 K and 302.591817515 K |

The slab reactions use Fourier's law and the series resistance of the two slabs. The insulated check integrates prescribed volumetric generation over thickness and time and separately computes stored energy from the measured mean temperature. The contact check uses the two-body exponential solution, with decay rate equal to conductance times the sum of the inverse heat capacities. It independently calculates the combined energy change from the two measured temperatures. The combined change was −3.98 × 10⁻¹¹ J.

For transient cooling, the independent reference is the insulated-face and convective-face heat-equation solution. Its first eigenvalue satisfies `μ tan(μ) = Bi`. At the measured time, the higher modes are negligible. Against the resulting 361.032392303 K volume mean at 400 s, temperature error decreased from 0.024526 K to 0.006128 K to 0.001534 K as the timestep halved twice. The corresponding convective energy error decreased from 297.99 to 74.45 to 18.64 J/m². These are comparisons against the independent cooling solution and the independently integrated energy storage.

The three-dimensional solver refused a nonfinite material conductivity. A separate extreme-conductivity transient at 20,000 W/(m·K) and an 80-second step reached `TRANSIENT_NEWTON_LIMIT`. The refinement used 200 W/(m·K). Wider physical applicability, material uncertainty, and the complete thermal workflow inventory remain open.

The eight-entry archive `ASTRA_EVIDENCE_12ae2844_THERMAL_REFERENCE_FIXTURES.zip` under `.local/results/astra-f8-remaining/` contains the replay source, raw measurements and Windows qualification receipt. Its verified SHA-256 is `e131822202affd8c710d5ecf7b5cd9d80907830a3e6d8429cd2c67679d65f2d3`.
