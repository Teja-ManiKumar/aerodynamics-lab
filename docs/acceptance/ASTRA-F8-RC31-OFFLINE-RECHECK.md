# RC31 offline Windows evaluation package

The RC31 Windows x64 candidate was built from clean source `9e5fac19e4448cca9119d8b96f27c0b7bfc025d1`, including the verified assembly mesh and RANS checkpoint identity repairs.

| Artifact | SHA-256 |
| --- | --- |
| `dist/AerodynamicsLab-F8-Astra-RC31-9e5fac19-win64.zip` | `b485d9200fcf0c60a5ea794128bcb85dde6b5f420f7bd3d2f686654cdc409c50` |
| Packaged `AerodynamicsLab.exe` | `5b500db7bed34b9c5ebf0973896bd2814263e57e6e6556621db6b97290e94ae7` |

The 346,923,979-byte ZIP passed complete CRC verification, independent extraction and digest checks on 12,705 payload files and comparison of 354 source files. The bundled runtime passed capability verification.

With a fresh profile, system-only PATH and home variables unset, the extracted executable passed render smoke and the bundled worker produced rounded-plate STEP and DXF at the analytic mass of 1.1560278772782064 kg. The six-study recovery and HTML replay preserved four STALE and two CURRENT records. The bundled worker also preserved the potential field identity, infeasible 10 N trim and thrust ceiling, and the new stock-quad study's CURRENT status and exact recorded mesh and result identities during document validation. The source-linked Windows and Ubuntu WSL solver tests provide the separate checkpoint and mesh recheck evidence.

RC31 is unsigned and restricted to engineering evaluation. Exact-source remote CI and independent physical acceptance remain open. The local 24-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_9e5fac1_RC31_OFFLINE.zip` passed ZIP integrity and per-entry digest checks. SHA-256 `77053a37098b0b1131e94b42f283f7b0114ec5045d8fbaef01464e0c641eedb4`.
