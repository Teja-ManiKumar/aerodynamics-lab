# RC25 standalone package and Windows recovery replacement

## RC25 local evaluation package

The Windows candidate `dist/AerodynamicsLab-F8-Astra-RC25-e9c05757-win64.zip` was assembled from clean source `e9c05757d3c6e14c4cf5ac8426f4f2354b30d2e1`. Its executable matches the verified desktop from the portable exact-mesh replay. Independent extraction checked 12,705 payload digests, all 12,707 ZIP entries and 354 packaged source files against Git. The executable is unsigned.

| Artifact | SHA-256 |
| --- | --- |
| RC25 archive, 346,889,867 bytes | `f148572d5369caffc6fde62ca50aea80f29391d9dfb7c4fcecd2e6e8238d938e` |
| Packaged executable | `a57ef95222244f7d15f5bbf6216961129d91371760d569cbf2740e194117218e` |

The bundled runtime passed the exact B-Rep and STEP capability probes. The independently extracted application rendered a part frame with a system-only PATH, unset HOME and USERPROFILE, and a disposable profile. Its worker built the synthetic rounded plate at the analytic mass of 1.1560278772782064 kg and exported STEP and DXF. The packaged worker validated, versioned and recovered the six-study rounded-plate document from the [portable exact mesh replay](ASTRA-F8-PORTABLE-EXACT-MESH.md). Project and revision identifiers, six study identifiers, engineering-input, result and analysis-mesh digests, and four STALE and two CURRENT statuses survived the workflow. The report included the current study and its mesh and result identities and retained DEVELOPMENT qualification.

All 96 selected Python audit, CAD and project-asset tests passed. The initial full Windows CTest run passed 17 of 18 tests in 828.93 seconds, with the native CAD suite failing at a project save assertion. The identical native CAD executable passed on a separate short-path replay. The failure was subsequently reproduced and diagnosed below.

## A114 recovery replacement failure

The targeted prefix of the existing native regression reproduced a failed recovery snapshot on its third execution, while the primary document advanced cleanly. The workbench reported `Atomic replace failed (Win32 error 1175)`. The preserved primary and committed recovery pointer document the partial save. Windows reports error 1175 as `ERROR_UNABLE_TO_REMOVE_REPLACED`. The documented replacement operation retains both original names under this error, allowing the already flushed replacement to be retried safely. [Microsoft ReplaceFileW documentation](https://learn.microsoft.com/en-us/windows/win32/api/winbase/nf-winbase-replacefilew)

The native atomic file writer now applies the same existing 1.5-second retry deadline to error 1175. A separate Windows import-table interception probe injects the exact error at the real `ReplaceFileW` call. The probe links to the production engineering library and verifies the destination bytes and replacement-call counts.

| Case | Baseline `e9c0575` | Repaired `136933e` |
| --- | --- | --- |
| Three transient 1175 errors | Failed on first call, original bytes retained | Fourth call succeeded, newly written bytes retained |
| Persistent 1175 error | Failed after one call | Failed after 91 calls and 1,510 ms, previous bytes retained |
| Different replacement error, 1177 | Failed once | Failed once, previous bytes retained in the injected case |

The repaired probe also verified that its temporary files were removed. All 12 repetitions of the targeted native regression prefix passed with isolated temporary and state directories, including the recovery and historical version workflow. The rebuilt native CAD and engineering document CTests passed in 175.74 and 0.41 seconds, respectively. The repaired native desktop render smoke and all five repository consistency checks passed.

The verified production repair is `136933e721713df665a3f846a9390785791efcbb`. The RC25 ZIP is a verified earlier candidate. The recovery repair's final source has targeted native verification and awaits new packaged and exact-head remote CI evidence. Permanent file obstructions still produce a bounded, explicit failure. Physical and independent review qualifications remain open.

Evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_136933e_WINDOWS_ATOMIC_REPLACE.zip` contains 56 entries. ZIP integrity and every recorded entry digest passed. SHA-256 `90e6e78e84d9af3065c9ded8caa46456e4eea5c415e0d09950fe7c7b6fcc7536`.
