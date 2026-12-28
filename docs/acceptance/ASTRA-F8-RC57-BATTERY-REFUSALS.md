# RC57 battery event timing and energy

The clean RC57 native plant was tested with a synthetic 1 A load, 0.01 Ah capacity, 60% initial charge, linear 10–12 V open-circuit voltage and 0.2 Ω internal resistance. The nominal step is 3.3 s, so each event falls inside a step. The independent reference uses constant-current charge accounting, the integral of loaded bus voltage and Joule heat. The thermal fixture has zero cooling and a 25 J/K heat capacity.

| First event | Expected time (s) | Observed time (s) | Bus work at stop (J) | Stored heat at stop (J) |
| --- | ---: | ---: | ---: | ---: |
| 10.5 V cutoff | 9.0 | 9.000000000000023 | 96.75000000000023 | 1.79999999999998 |
| Charge exhaustion | 21.6 | 21.599999999999998 | 224.64 | 4.31999999999979 |
| Thermal limit before voltage cutoff | 5.0 | 5.000000000000035 | 54.30555555555593 | 0.99999999999998 |

All 27 numerical checks passed. The last emitted sample is at the reported event, and its energy agrees with the integrated accepted interval. In each fixture the difference between integrated open-circuit work and measured bus work agrees with the independent heat calculation. Nine focused Python tests passed on the same source, covering the OCV-support boundary, constant-power quadratic, cutoff timing, conservation and timestep convergence. The native fixture uses a single resistance and a lumped thermal capacity. The Python replay and two-RC branch have their own model parameters and physical evidence requirements. [Python cutoff and forecast model](P0A-006.md) · [Measured-current and prospective replay](P0A-007.md)

The six receipts and replay sources are in `ASTRA_EVIDENCE_12ae2844_BATTERY_CUTOFF_FIXTURES.zip` under `.local/results/astra-f8-remaining/`. Its verified SHA-256 is `2ee8e625f16f4bfea8bef4c6b48dfa5e872ecb5ca264ff9d3b3283730bd9850f`.
