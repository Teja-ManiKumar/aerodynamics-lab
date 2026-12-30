# Bundled runtime origins and Linux launcher

The Windows RC49 ZIP at `3c72e49` and Linux RC48 AppDir at `1448c86` ran the same isolated worker probe. It recorded the interpreter prefix, versions and file locations for NumPy, SciPy, Pydantic, YAML, ezdxf, OCP and CadQuery. The probe also recorded their loaded native extensions, project worker modules and bundled design and component inputs. The Windows evidence matched 569 file digests to the ZIP manifest. The Linux RC48 evidence matched 548 file digests to the AppDir inventory and recorded the native executable’s resolved dependencies. Each worker loaded 47 OCCT libraries from its bundled runtime.

Both runtimes created a rounded plate using the packaged `build-custom-part` entry point. The analytic mass and both worker results were 1.1560278772782064 kg. The STEP files each reopened as one valid solid, and the DXF files parsed with five entities. The reimported STEP volumes were within 10⁻¹² m³ of the analytic volume.

The packaged `import-legacy`, `author-mission` and `simulate` entry points ran the same multirotor fixture for 200 RK4 steps at 0.004 s. The nominal maximum altitude was 0.595537893511519 m. Raising both authored phase targets from 2 m to 5 m increased the maximum simulated altitude to 1.4879201776377018 m. All 11 recorded numeric telemetry channels matched exactly between the Windows and Linux runs, and repeat runs within each platform matched exactly. The software fixture retains its unvalidated physical status.

The first Windows probe used an absolute Unicode executable path with MinGW objdump. The tool accepted the executable’s relative filename from the same folder. The probe then initially imported ezdxf before the packaged worker could set its profile fallbacks. The successful run used the normal worker bootstrap with a scrubbed `PATH` and no inherited `HOME` or `USERPROFILE`. The first Linux test wrapper returned 127 after its checks completed because it had a trailing carriage return. Its test output, worker receipt and numerical outputs are preserved.

## Linux AppDir launcher

The exact RC48 `AppRun` added an empty directory entry to `LD_LIBRARY_PATH` when the inherited value was unset or empty. Linux interprets that entry as the current working directory. Commit `6187c78352d635f1016c75b8253bdf73e39cf031` appends the separator only when there is an inherited value. [Linux dynamic linker manual](https://man7.org/linux/man-pages/man8/ld.so.8.html)

The paired test ran the archived and corrected launchers from a separate working directory using an application fixture that prints the inherited path. All six cases recorded the expected values. The fixed launcher used the AppDir’s library directory when no setting was supplied and retained the supplied directory when the setting was nonempty. The focused Linux pytest run passed all four cases, including the existing Unix packaging recipe.

## RC50 archive recheck

The unsigned RC50 Linux x86-64 AppDir archive at `6187c78` verified 13,852 files under Ubuntu WSLg. The archive contains the corrected launcher. Its SHA-256 is `7e6d1e7c43dc4fa7f2f911805a7b694efd2cadcd226d4ed72450d178831a563c`. The extracted launcher started the native smoke workflow from a separate Unicode working directory and produced a screenshot. The native executable came from `1c421c1`, with byte identity and the unchanged native build inputs independently checked.

Running the archived worker again on RC50 matched 545 payload digests to the archive inventory. The STEP reimport, DXF parse, worker calls and numerical comparisons passed. The 200-step nominal telemetry had SHA-256 `17ec1feca3fbbf873d987403feb739d4d8ec978018d453fb76d2b80f1ffb5693` across all three packages. The raised-target check compared peak altitude. Only the nominal trajectory was repeated and compared sample by sample.

An independent metadata pass exposed a distribution inventory defect in this archive. The included SBOM reported zero installed Python distributions and listed no native binary digest. The archive contained 86 installed Python distributions, 906 compiled runtime entries and the native executable. The separate file-hash inventory and module-origin receipts retain their measured scope. RC50 remains a historical restricted evaluation bundle.

The module paths, archive hashes, command results and independent CAD and trajectory outputs are under `runtime-origin/` in the audit evidence workspace.
