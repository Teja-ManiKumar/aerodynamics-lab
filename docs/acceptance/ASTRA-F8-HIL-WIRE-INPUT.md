# MAVLink IMU input and refused co-simulation steps

Production repair `818c71587ff1d509881953d2dfd3f631d0ceae01`. Baseline `c1d89f0`. This is scoped software verification for the control and estimation, accepted-step timing and coupling checks in assignment sections 65, 70 and 72.

A valid substituted IMU packet reached the baseline decoder but did not affect the estimator. The baseline estimator received the original pre-encoding vectors. A corrupted sensor CRC escaped as an exception. Other malformed or stale inputs, including valid CRC packets with the wrong timestamp or sequence, could advance the simulation and report completion.

The software fixture now serializes the plant's forward-left-up body samples into MAVLink forward-right-down vectors and converts accepted decoded samples back at the estimator boundary. It checks the expected message, sequence, sample time, updated IMU axes and finite values. The estimator consumes those decoded samples through the bounded delay buffer. Heartbeat identity and actuator identity and range are checked before a plant update. On an invalid frame the run reports `INCONCLUSIVE_INVALID_FRAME` and identifies the frame stage. Frame counts, timing and estimator summaries reflect only completed plant ticks. The IMU delay report identifies the maximum sample age applied in those ticks alongside the configured delay. GPS and barometer observations are separate synthetic inputs.

| Measured case | Result |
| --- | --- |
| Changed IMU payload, two-tick delay | At 20 ms per tick, the estimator saw injected sample indices zero, zero, zero, one and two after conversion into its body frame. The oldest available sample held during startup, and the maximum applied delay reached 40 ms. |
| Invalid frames at 60 ms | The seven cases exercised sensor CRC, stale time, missing axes, nonfinite data, wrong heartbeat message, stale actuator sequence and invalid actuator throttle. Each stopped after three accepted ticks with nine accepted frames. Retained plant and estimator summaries matched the link-loss control at that boundary. |
| Nominal three-second simulation | All 150 ticks completed with 450 accepted frames. Mean internal estimator position error was 0.2276 m in this seeded fixture. The applied IMU delay reached 20 ms. |
| Disconnect during startup | A configured 80 ms delay reached 20 ms before the first disallowed tick at 40 ms. At launch disconnect there was no applied-delay measurement. |

The fixture uses the [MAVLink common message schema](https://mavlink.io/en/messages/common.html#HIL_SENSOR) and the [project body-frame convention](../fundamentals/coordinates_and_units.md). Its time and error outputs are synthetic. No controller firmware executed. Physical timing, saturation, disconnect behavior and acceptance remain open under P0D-018.

## Regression receipts

The final eight tests failed on the historical implementation. A separate baseline capture records the actual substituted IMU values being ignored. The selected 44 tests passed on Windows in 70.83 s and on Ubuntu WSL in 179.10 s. The clean Ubuntu retest used `e029570048f9417afde70cddbc74ba7f9a5bc5c8`, whose production files and tests are identical to the repair commit. During the preceding WSL attempt, the installer test refused source staging because the documentation commit landed mid-run. The clean rerun passed with a fixed checkout. All five governance checks passed.

The verified archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_818c715_HIL_WIRE_INPUT.zip` contains 21 entries, including the source patch, failing and passing JUnit records, and a per-file checksum manifest. ZIP integrity and every entry digest passed. SHA-256 `3f58b7cacafa0a0bfa19136e5b2365adcbf3a6642bd8bad5fe1233d713d8bbb1`.
