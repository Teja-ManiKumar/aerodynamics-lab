# Final RC20 scope

Source `384b05a1778551fd11263c27c4d9d1fc42e143e5`. The final source census is in `rc20/index`. Relative to RC18, one Python resource measurement routine, a corresponding test module and its generated validator digest changed. The dependency architecture is unchanged. See `rc20/native-equivalence.json`, `rc20/worker-timing/observed.json`, `rc20/audit-api.log`, `rc20/audit-cad.log`, `web-rc20/audit.log`, and `rc20/linux/configuration.txt`.

## Prior architecture review

# Language, dependency and architecture audit

The native workbench owns interactive state. It links the numerical library directly and starts local Python workers for additional commands. Package manifest fields, entry-site discovery and runtime probes provide separate evidence. The independently tested ZIP is the release unit in this audit. No publisher signature, third-party SBOM certification or approval of real aircraft use is implied.

## RC18 source and dependency checks

The final census covers 1,776 tracked files. The [file inventory](rc18/index/sources.csv) distinguishes tests, generated evidence, packaging, reference material and shipped code. The [host record](rc18/host.json) binds this clean Windows build to the compiler and hardware. See [the configured Linux build](rc18/linux/configuration.txt) for WSL. The desktop remains independent of the frozen HTTP stack. Docker is used only in isolated verification and legacy tests.

The Windows audit receipts for [backend](rc18/audit-api.log), [CAD](rc18/audit-cad.log) and [web including development dependencies](web-rc18/audit.log) are bounded to the dependency lists and time tested. The Python audits use the pinned lists without automatic dependency resolution. The separate environment reconciliation covers installed versions. The new workbench header contains constexpr placement arithmetic and adds no runtime or build dependency.

The [software HIL action](rc18/codec-assertions.json) returned its actual worker output. The [synthetic port cases](rc18/hil-native-proof.json) include caller assertions that would previously have overstated the physical connection. Neither enumeration nor a valid checksum establishes hardware provenance. The [screening script checks](rc18/macro-local/assertions.json) identify the actual Python API calls, with separate limits on model equivalence and default arguments.

## Source and ownership

The tracked-file census is in `rc18/index/sources.csv` and `rc18/index/extensions.json`. Counts below are a snapshot at `2da345d309e9f0b2f3ebed866eaac847f5cd31ed`. The inventories include tests and generated records, so file counts cannot measure delivered functionality.

| Surface | Implementation and role | Runtime boundary |
| --- | --- | --- |
| Windows desktop | C++20, Win32 resources and embedded OpenGL shader sources. `apps/native/src/main.cpp`, `app_workbench.cpp` and `menus_and_panels.cpp` manage application, state and controls. GLFW 3.4 and Dear ImGui source revision `144727fad6ded3055d388dadc4072c9c25ee1891` are supplied to CMake from local dependencies. | Native graphics context, OpenGL driver and platform runtime. Window activation, event modifiers, workspace state and imported project effects need real desktop checks. |
| Engineering library | `packages/engineering-core` holds C++ models, algebra, geometry, integration, evidence identifiers, controller and export paths. There are 73 .cpp and 59 .hpp files across the repository. | Direct in-process calls. The C++20 build uses OpenMP where available. The observed local Windows packaging includes libgomp, libdl, libwinpthread and libgcc_s_seh. |
| Worker | `scripts/lab_project.py` dispatches 82 named commands. The tree contains 599 Python files. Models and schema services live under packages and local app modules. | `worker_ipc.cpp` supplies separate JSON paths and launches a process. `freeform_sketch_cad.cpp` exchanges engineering and mesh data. Review the actual return, completion hash, current project and revision, geometry validity and evidence status before consuming output. |
| Geometry | Python with CadQuery 2.8.0 and cadquery-ocp 7.9.3.1.1. CAD environment also has NumPy 2.4.6, SciPy 1.17.1, Pydantic 2.14.3, ezdxf 1.4.5 and VTK 9.6.2. | Exact B-rep shape, tessellation, a computational mesh and a drawn preview answer different questions. The reference rounded plate, distorted element, frame and mass tests demonstrate why those boundaries matter. |
| Controls | Python and C++ generators emit C for bounded control-graph examples. | Generated code was compared with numerical samples for the notch case. This does not certify embedded deployment, real-time scheduling or coding-standard compliance. |
| Legacy surfaces | Eight GDScript files and Godot scene/import metadata. React and TypeScript, 27 .ts and 48 .tsx files plus CSS and HTML. Python HTTP service with FastAPI and storage dependencies. | The retained shell, web build and HTTP service are outside the standalone startup chain. Reuse of Python model and project services does not require a server. API decorator candidates include helper calls and need handler-level review before claiming endpoint coverage. |
| Distribution and automation | PowerShell, POSIX shell, CMake, Ninja, Windows resources, Dockerfiles, YAML CI, TOML, JSON/JSONL, lockfiles and configuration. Generated export formats include STEP, drawing, mesh and controller artifacts. | Distinguish development tools from bundled components. Docker connection tests failed at the local endpoint. No dependent web end-to-end or clean VM result is inferred. |

## Local toolchain and dependency evidence

`working/tools.txt` records CMake 4.4.4, Ninja 1.13.2, MinGW-w64 UCRT GCC and G++ 16.2.0, Git 2.56.1.windows.2, system and backend Python 3.11.9, CAD Python 3.11.15, Node 25.9.0 and npm 11.19.1. Exact executable arguments, build paths and source state are recorded with each run. The bundled interpreter and source virtual environments are distinct. See the package manifest and each bundled replay's `modules.json` for the actual loaded locations.

- Backend reconciliation found 37 active lock entries, with pip and setuptools as the two additional environment tools. The CAD comparison found 72 active entries with zero version deltas or extras. See `deps/backend-reconcile.json`, `deps/cad-reconcile.json` and both version logs.
- The CAD environment lacks the pip module. The initial local pip check failed. The target-interpreter check subsequently found no broken requirements. Both receipts remain under `deps`.
- The recorded backend and CAD dependency audits found no known vulnerabilities. The audit tools emitted lock hashing guidance. npm's audit found zero vulnerabilities. These are point-in-time checks. Re-run before release and review native dependencies separately. No binary supply-chain assurance follows from these results.
- The legacy web build and 148 tests passed. See `web-rc18` and `rc18/docker-state.log`. The app does not obtain desktop functionality from this test suite.
- `SBOM_CycloneDX.json` identifies its format as a custom CycloneDX-style subset. Treat the file as a package inventory. SHA-256 verification can detect divergence from a trusted manifest. A self-contained unsigned manifest alone cannot authenticate the publisher.

## Findings and boundaries

The engineering core, Python modules and user-facing workbench sometimes expose similar names through different implementations. Separate DC and RC probes use typed Python conductors on one path and C++ network branches on the other. Neither verifies desktop assembly wiring by itself. A command declaration, an unused helper or a passing parser query is insufficient evidence of end-user reachability. `working/grouped.csv` records excluded syntax and grouped symbols. The product matrix includes unresolved declaration sites so readers can inspect them rather than infer that all helpers are supported models.

Repairs include the source/release label check, missing-home runtime initialization, session isolation, stale result and project invalidation, stronger scientific content identity, geometry failure propagation, invalid material and load restrictions, and guarded CAM publication. See the consolidated register for individual commits and retests. Unverified inputs, synthetic development cases and caller-provided approval flags cannot supply independent measurements. No physical HIL device, outside hardware tier, notarization or other operating system is qualified here. Local Python execution remains a trusted-code boundary. No permission to execute unreviewed project code or to transfer private files is implied.


## Where the command paths diverge

The legacy `scripts/import_geometry.py` command returns 2 and prints a milestone placeholder. Treat this entry as unsupported. Native import, the OCCT worker and assembly tests have independent entry points. The separate installer CLI now takes `--native-executable`. It uses staged bytes for its shortcut and records the executable hash. Build-directory discovery in the compatibility API carries an explicit unverified classification. See A76 and `rc10/cli-platform/stale-proof.json`.

The C++ executable, worker interpreter and native extensions form separate dependency boundaries. The C++ tests use development toolchains. The isolated archive checks use payload files and a restricted search path. Integrity checksums do not establish trust in the executable that produced them. The legacy Docker endpoint refused the connection, so service-stack browser testing has no green receipt. The embedded language and extension census also covers build templates, Windows resources, JSON lines, TOML, YAML workflows and Godot scenes. No agent changed the frozen HTTP service or added a dependency on it.
