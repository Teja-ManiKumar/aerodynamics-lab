# Software HIL transport and link-loss evidence

Repaired source `8485152abe9c31910e9bfe15f51f5fb0d3ef4afa`. Reproduced against `0d6bf05591394bf76cb526055397689f6a3332d4`. The reported round trip on the baseline was 0.2601 ms and contained only the outbound sensor message.

The baseline owned two independent loopback sockets but sent a single MAVLink `HIL_SENSOR` frame and labeled the receive delay a round trip. A socket trace observed only message 107. The native desktop fixture reported packet-drop survival and motor reallocation after 40 steps, before its scheduled packet-drop and motor events. The internal fixed-wing fixture also synthesized return-to-launch commands after the scheduled link loss. In a two-second run with link loss at launch it reported 300 CRC-verified frames, 100 failsafe steps and `cosim_stable=true`, even though it recorded no external firmware execution.

| Boundary | Measured software behavior |
| --- | --- |
| Local UDP peer | MAVLink sensor request 107 travels from plant to peer. Actuator response 93 returns to the plant over the opposite socket direction with matching sequence and the fixture's response timestamp. A Windows check received 74 request bytes and 93 reply bytes. The elapsed host time was 0.3502 ms for that run. |
| Absent or wrong response | The disconnect fixture received the sensor request and suppressed the actuator response. It reported `REPLY_TIMEOUT`, with no round-trip measurement. A response with the wrong sequence reported `ACTUATOR_REPLY_MISMATCH`. |
| Native link-fault fixture | The complete 200-step case verified 50 biased sensor samples, six held commands, and 40 cutout steps with unchanged healthy commands. The synthetic watchdog acted after its 45 ms silence threshold. The 158- and 159-step controls verified that it did not act early. The short 40- and 120-step cases reported incomplete results. |
| Internal flight simulation | Injected link loss stops the run before the first affected plant update, with `INCONCLUSIVE_LINK_LOSS`. At the launch boundary, zero steps and zero frames executed. At 1.2 s, exactly 60 steps and 180 frame checks completed. A separate 1.02 s control also matched the state of a run stopped at the first tick after a 1.001 s injection. |

The rebuilt native UI control was exercised on Windows in the V&V pane. It presented the observed fixture counts and host compute time and identified hardware acceptance as unverified. The local worker command `hil-probe` with `mode=udp_loopback` exposes the paired transport evidence, and the default probe retains its prior local codec behavior. The hardware probe enumerated zero serial ports on the test host. A separate controller, its configured firmware, synchronization, device latency, saturation and disconnect receipts remain required for P0D-018. The existing 20 measured campaigns retain DEVELOPMENT status.

## Regression receipts

- The selected Python autonomy, HIL and installer, and engineering tests passed on Windows (36 in 58.34 s) and Ubuntu WSL (36 in 135.52 s).
- The Windows `native_cad_tests` and `engineering_cad_hil_uq` CTests passed during the first build of the repair. After the final button layout adjustment, `engineering_cad_hil_uq` passed on Windows and WSL. The rebuilt Windows UI was exercised after the layout change.
- The exported contracts, data registry and generated master plan checks passed. RC33 remains the latest separately verified installer and predates this repair.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_8485152_HIL_SOFTWARE_EVIDENCE.zip` contains 29 entries, including the source patch, baseline and repaired receipts, and a per-file digest manifest. ZIP integrity and every manifest digest passed. Archive SHA-256 `c0584f6c994d9d0cccf71f9e74e7d17b89ed68f9ee65fee742c8f296aef02caf`.
