# Aerodynamics Lab — Original Phase 2 Engineering Report
## Universal Engineering Document Architecture (`document_version = "2.0"`) & Final Acceptance Correction

**Initial Phase 2 baseline commit:** `06498698aed181bd755a24c296f6ba53bc60d703` ([CI `47814352482`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47814352482))  
**Reviewed Phase 2 baseline commit:** `7e5f5b1ee7d07f8614725b0db2654dc1d1a0736c` ([CI `47855092461`](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47855092461))  
**Execution scope:** Original Phase 2 ONLY — Final Acceptance Correction for lossless document roundtrip, legacy export/migration contract, crash-safe recovery, version snapshot safety, and cross-language strict validation parity (Phase 3 not started; CFD/FEA numerical solvers and Electrophysics Lab untouched; WP1–WP3 `1.0` contract lock preserved intact).

---

## 1. Executive Summary of Original Phase 2 Architecture & Corrections

Phase 2 replaces ad-hoc substring parsing, shared global recovery paths, `uuid5` name hashing, unsafe non-atomic copy fallbacks, and partial flat JSON snapshots with a single authoritative, versioned, cross-language (`Python 3.11` + `C++20`) engineering document architecture (`document_version = "2.0"`, `schema_id = "aeroforge.engineering_document.v2"`):

1. **Frozen `1.0` Contract Coexistence:** `docs/contracts/wp1-wp3-1/` (`foundation.py`, `project.py`, `cad.py`, `lock.json`) remains 100% unchanged and locked (`scripts/export_contracts.py --check` green). Phase 2 provides `aeroforge_schemas.document_v2` (`packages/shared-schemas/aeroforge_schemas/document_v2.py`), exported JSON Schema (`docs/contracts/phase2-doc-v2/document_v2.schema.json`), and pure C++20 `lab::engineering_document` (`packages/engineering-core/include/lab/engineering_document.hpp`, `src/engineering_document.cpp`).
2. **Authoritative RFC 8259 Parser & RFC 8785 JCS Fingerprints:** Replaced brittle `find_val` substring scanning in `apps/native/src/worker_ipc.cpp` (`WorkerIPC::load_project_payload_json` -> `WorkerIPC::load_document_v2_json`) with a zero-dependency C++20 RFC 8259 strict parser that rejects duplicate object keys, truncated inputs, trailing tokens, `NaN`/`Infinity`, malformed numbers (`01`, `.5`, `1.`), unpaired UTF-16 surrogates, invalid UTF-8, depth `> 128`, and numeric overflow. Both C++20 and Python implement RFC 8785 JCS (UTF-16 code-unit sorting + ES6 shortest IEEE-754 number formatting) verified bit-for-bit against frozen golden SHA-256 vectors (`tests/fixtures/phase2_documents/jcs_golden_vectors.json`).
3. **Lossless Runtime Ownership & Differential Preservation Model:** `DocumentIdentityMeta` retains the full validated V2 document (`has_authoritative_doc`, `authoritative_doc`) plus the baseline snapshot captured at load/save (`baseline_owned_state`). On save, `WorkerIPC::build_document_v2_json` merges only keys/sections actually modified in C++ UI state onto `authoritative_doc`, preserving untouched optional sections, double-precision scalars, exact `q` vs `-q` quaternion signs, unreferenced `part_definitions`, `geometry_asset_id`, `parent_instance_id`, `bodies[].parent_body_id`, `electrical_connections`, `experiment.parameters`, `evidence_records[].metrics/artifacts`, and persistent `environment`/`presentation_preferences` subfields without float quantization or silent drops.
4. **Independent UUIDv4 Project Identity & Fork Lineage:** Replaced `uuid5` hash-from-name/family in `packages/desktop_worker/project_workflow.py` and added independent RFC 9562 UUIDv4 generation (`BCryptGenRandom` on Windows, `/dev/urandom` on POSIX, `uuid.uuid4()` in Python). Copying preserves `project_id` and stages all external assets cleanly; forking creates a fresh UUIDv4 `project_id` + `revision_id` with explicit `forked_from_project_id` and `forked_from_revision_id` lineage while preserving engineering parameters, asset references, and evidence context.
5. **Generation-Staged Crash Recovery, Fail-Closed Manifests & Immutable Version History:**
   - Recovery snapshots write into generation directories (`recovery/<project_id>/gen_00000N/` in C++, `.aerolab-recovery/<project_id>/gen_00000N/` in Python) staging external assets inside the generation directory first, then `snapshot.v2.json`, then `manifest.v2.json`, and atomically flipping `committed.v2.json`. Interrupted writes at any stage preserve the previous valid generation intact, and concurrent writers fail closed on generation/session conflict checks.
   - Missing, corrupt, or digest/project-mismatched recovery manifests or missing recovery assets fail closed (no silent fallback to unverified recovery files). Partial recovery failures propagate via `SaveStatus::PartialRecoveryFailed` instead of silent `bool` masking.
   - Saving a project or restoring a historical snapshot refuses overwriting files inside `versions/<project_id>/`, and restoring a version keeps `active_file_path` pointing to the editable working document rather than the immutable snapshot file.

---

## 2. Reproduced Source Defects (`7e5f5b1`) & Resolutions

| Finding | Reviewed Defect (`7e5f5b1`) | Implemented Resolution | Verification |
|---|---|---|---|
| **1.1 Native Geometry Serialization** | `apps/native/src/worker_ipc.cpp` wrote `"assets": []` and dropped `legacy_parts`, `legacy_rotors`, and `part_definitions[].geometry_asset_id`; native save/copy/fork/version did not stage external asset files across directory boundaries. | Preserved `geometry.assets`, `legacy_parts`, `legacy_rotors`, and `geometry_asset_id` in `DocumentIdentityMeta` & surgical V2 merge; added `lab::stage_document_assets_cpp` across `save_project_file_detailed`, `save_project_copy_preserving_id`, `fork_project_to_file`, and `save_version_snapshot`. | `native_cad_tests` Test A (`Benchmark200` 21 assets) & Test B/I/J/K |
| **1.2 Native Hierarchy, Mates & Electrical Graph** | `worker_ipc.cpp` hardcoded `"parent_instance_id": null` and `"electrical_connections": []`; `cad_mesh_builder.cpp` ignored `parent_instance_id`; body parent links lacked persistence. | Added `parent_instance_id`, `part_def_id`, exact `orientation_wxyz` storage on `InsertedLibraryPart`, `parent_body_id` on `RigidBodyNode`, C++ SE(3) helpers (`compose_transform_wxyz`, `compute_assembly_world_transforms`), hierarchical scene placement in `cad_mesh_builder.cpp`, and preserved `electrical_connections`. | `ctest_engineering_document` Test E + `native_cad_tests` Test B/C/E |
| **1.3 Experiment & Evidence Payloads** | `worker_ipc.cpp` emitted `"parameters": {}` for `experiment` and `DocumentEvidenceRecord` / `evidence_record_to_json` dropped `metrics` and `artifacts`; native async solves omitted parameter/metric/artifact capture. | Added `experiment_parameters` to `DocumentIdentityMeta`, `metrics` and `artifacts` to `DocumentEvidenceRecord`, preserved them verbatim across open/save/edit/version/fork, and populated live async solve records with SHA-256 + metrics. | `native_cad_tests` Test B/C/D/I/J & Python recovery tests |
| **1.4 Legacy V1 Export Silently Mutated State** | `export_v2_to_v1()` silently mapped `"helicopter"` and unsupported families to `"multirotor"`, silently stripped unsupported `experiment.backend_id`, `electrical_connections`, non-default layups/graphs, etc. | Kept `"helicopter"` in `V1_SUPPORTED_FAMILIES`, fixed `geometry_asset_id` preservation on `V1` nodes, added `check_v1_export_compatibility()`, `LegacyExportIncompatibilityError`, and `export_v2_to_v1_with_report(doc, allow_lossy=False)` so lossy exports fail closed by default and never mutate `doc`. | `test_supported_and_unsupported_v1_export_contract_all_families` (Tests F & G) |
| **1.5 Weak Recovery Manifest & Overwrite Races** | `recover_project_snapshot_cpp()` could fall back if manifest was missing/corrupt; Python/C++ recovery overwrote two live files non-atomically without generation isolation or session conflict checks. | Implemented generation-staged `gen_00000N/` atomic commit in Python & C++, deterministic fault-injection hooks (`RecoveryFaultHook`), session/expected-generation conflict detection, asset staging per generation, and strict fail-closed manifest/digest/asset verification. | `ctest_engineering_document`, `native_cad_tests` Test H, Python Test H/I/K |
| **1.6 Unpropagated Save Failure & Mutable History Risk** | `AppWorkbench::save_project_file()` collapsed partial recovery errors to `true`; `restore_version_snapshot()` reassigned `active_file_path` to the historical file under `versions/`. | Added `SaveStatus` / `SaveOperationResult` (`CompleteSuccess`, `PartialRecoveryFailed`, `Failed`) and `save_project_file_detailed`; blocked saves into `versions/<pid>/` (`is_inside_immutable_versions_dir` in C++ & Python) and preserved `active_file_path` on restore. | `native_cad_tests` Test H/K + Python Test K |
| **1.7 Pydantic `extra="forbid"` Gaps & `blades >= 0` Parity** | Python `DocV2Model` missed `allow_inf_nan=False`, `WorkplaneV2.picked_face_id` / `face_topo_id`, `FreeformFeatureV2.target_indices`, and `PresentationPreferencesV2.section_cut`, while `PartDefinitionV2.blades` had `ge=1` rejecting valid non-bladed library parts (`blades = 0`, e.g., bearings/motors). | Updated `document_v2.py` + `docs/contracts/phase2-doc-v2/document_v2.schema.json` with `allow_inf_nan=False`, `picked_face_id`/`face_topo_id`, `target_indices`, `SectionCutV2`, and `blades: ge=0`, matching C++ standard library and `validate_v2_document_strict`. | `test_document_v2_architecture.py` (`12/12`) + `native_cad_tests` (`load_project_payload_json`) |
| **Section 10 Strict V2 Validation Parity** | `normalize_to_v2_document()` in C++ returned `ok = true` on `"document_version": "2.0"` without verifying `schema_id`, conventions, allowed keys (`extra="forbid"`), types, physical bounds, or enums. | Implemented `validate_v2_document_strict()` covering `schema_id`, `conventions`, all 15 `vehicle_family` values, exact key sets, numeric/range constraints, geometry asset schemas, and evidence record constraints, called for every v2.0 input. | `ctest_engineering_document` + `test_python_v2_validation_rejects_invalid_variants` |

---

## 3. Complete Modified & Added Files (This Correction Cycle)

- **Python Schemas, Contracts & Workflow:**
  - `packages/shared-schemas/aeroforge_schemas/document_v2.py`
  - `docs/contracts/phase2-doc-v2/document_v2.schema.json`
  - `packages/desktop_worker/project_workflow.py`
  - `tests/integration/test_document_v2_architecture.py`
- **C++20 Core (`lab_core`):**
  - `packages/engineering-core/include/lab/engineering_document.hpp`
  - `packages/engineering-core/include/lab/mechanical_mates.hpp`
  - `packages/engineering-core/src/engineering_document.cpp`
  - `packages/engineering-core/tests/test_engineering_document.cpp`
- **Native Desktop Workbench (`apps/native/`):**
  - `apps/native/src/cad_types.hpp`
  - `apps/native/src/cad_mesh_builder.cpp`
  - `apps/native/src/worker_ipc.hpp`
  - `apps/native/src/worker_ipc.cpp`
  - `apps/native/src/app_workbench.hpp`
  - `apps/native/src/app_workbench.cpp`
  - `apps/native/tests/native_cad_tests.cpp`
- **Documentation & Review Evidence:**
  - `docs/review/PHASE_2_DOCUMENT_ARCHITECTURE_REPORT.md`
  - `docs/review/GPT_6_2_INDEPENDENT_REVIEW_DOSSIER.md`

---

## 4. Field Preservation Matrix (Before vs After)

| Document Section / Field | Pre-Fix Native / Python (`7e5f5b1`) | Corrected Behavior (Current HEAD) |
|---|---|---|
| `geometry.assets`, `legacy_parts`, `legacy_rotors` | Dropped (`assets = []`) on native save; files uncopied on cross-dir save/copy/fork | Preserved verbatim in `authoritative_doc`; assets SHA-256 verified and staged via `stage_document_assets_cpp` |
| `assembly.part_definitions` (incl. unused defs & `geometry_asset_id`) | Unreferenced definitions lost; `geometry_asset_id` overwritten with `null` | Unreferenced definitions & `geometry_asset_id` preserved intact; `blades >= 0` supported across non-bladed parts |
| `assembly.instances[].parent_instance_id` & `orientation_wxyz` | `parent_instance_id = null`; `q` forced via Euler `float32` roundtrip flipping `-q` sign | Hierarchy preserved & evaluated via SE(3); unedited `-q` sign preserved verbatim |
| `assembly.bodies[].parent_body_id` & `assembly.electrical_connections` | `parent_body_id` ignored; `electrical_connections` overwritten with `[]` | Both preserved losslessly across native open, save, partial edits, fork, and version restore |
| `experiment.parameters` & `evidence_records[].metrics/artifacts` | `parameters` cleared to `{}`; `metrics` & `artifacts` dropped on `DocumentEvidenceRecord` | Full structured objects & artifact paths preserved and populated on native solves |
| `part_studio.active_workplane.picked_face_id` & `freeform_features[].target_indices` | Rejected by Python `DocV2Model(extra="forbid")` when serialized from native | Modeled cleanly on `WorkplaneV2` & `FreeformFeatureV2`, exported to JSON Schema, validated in both languages |
| `presentation_preferences.section_cut` & unedited optional sections | `section_cut` missing in Python schema; unedited `composite_layup`/`control_graph` injected on native save | Modeled via `SectionCutV2`; `merge_section_diff` injects optional sections only when actually edited |

---

## 5. Legacy V1 Export Compatibility Contract

- **Clean Lossless V1 Families:** `"multirotor"`, `"fixed_wing"`, `"helicopter"`, `"vtol"` with `unassigned` backend, no custom `part_definitions` physical scalars, empty/default `electrical_connections`, `bodies`, `mechanical_mates`, `composite_layup`, `boundary_conditions`, `solver_config`, `control_graph`, `part_studio`, `evidence_records`, and matching `environment` units/defaults pass `check_v1_export_compatibility(doc) == []`, export with exact `aircraft_family`, `experiment.parameters`, `geometry_asset_id`, and `project_id`, and re-migrate cleanly to v2.0.
- **Refused Lossy Exports:** Unsupported `vehicle_family` (e.g., `seaplane`, `jet`, `cargo_uav`, `airliner`, `human_scale`, `component_part`), non-V1 `experiment.backend_id`, `electrical_connections`, `mechanical_mates`, `composite_layup`, `control_graph`, `boundary_conditions`, `evidence_records`, or non-default `part_studio`/`solver_config` raise `LegacyExportIncompatibilityError` by default unless `export_v2_to_v1_with_report(doc, allow_lossy=True)` is explicitly invoked (in which case the caller's `EngineeringDocumentV2` remains completely unmodified).

---

## 6. Observed Verification Receipts (Final Verified Build & Test Runs)

All checks below ran cleanly after the final source, schema, and test edits on Windows (`win32`, Python `3.11.9`, Release C++20):

- **Governance Checks (`scripts/* --check`):**
  - `python scripts/export_contracts.py --check` (`WP1–WP3 schemas, capabilities and prospective policy lock match`), `reconcile_registry.py --check` (`70 sources, 20 DEVELOPMENT campaigns; no physical acceptance`), `check_master_plan.py --check` (`150 numbered tasks`), `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`, `sync_issue_checklists.py --check`: **all 6 exited `0`**.
- **Standalone C++20 `packages/engineering-core/build` Release CTest (`ctest --test-dir packages/engineering-core/build -C Release --output-on-failure`):**
  - **`16/16` passed (`611.71 sec`)**, including `engineering_document` (`0.38 sec`), `engineering_mms_vv` (`559.15 sec`), and `engineering_release_assert_guard` (`0.10 sec`, `WILL_FAIL TRUE`).
- **Native Desktop `apps/native/build` Release CTest (`ctest --test-dir apps/native/build -C Release --output-on-failure`):**
  - **`17/17` passed (`724.85 sec`)**, including `native_cad_tests` (`92.15 sec`, Tests 1–15 covering Tests A–K, `Benchmark200` 21-asset preservation, SE(3) + `-q` hierarchy, partial edits, presentation-only stability, fault-injected recovery, concurrent session conflicts, immutable `versions/` protection), `engineering_mms_vv` (`588.04 sec`), `engineering_document` (`0.28 sec`), and `engineering_release_assert_guard` (`0.08 sec`).
- **Native GUI Smoke Runs:**
  - `./apps/native/build/AerodynamicsLab.exe --smoke-test --screenshot .local/tmp/smoke_1.png`
  - `./apps/native/build/AerodynamicsLab.exe --smoke-test --no-python --screenshot .local/tmp/smoke_2.png`
  - `./apps/native/build/AerodynamicsLab.exe --smoke-test --no-python --4view --screenshot .local/tmp/smoke_3.png`
  - `./apps/native/build/AerodynamicsLab.exe --smoke-test --benchmark-2000 --screenshot .local/tmp/smoke_4.png`
  - **All 4 exited `0`**.
- **Full Python Regression Suite (`python -m pytest -q`):**
  - **`1522 passed, 23 skipped`** (`0` failures; all `23` skips are optional `cadquery` skips when `cadquery` is absent in host Python).
- **Targeted CAD, Worker & Phase 2 Suites:**
  - `tests/integration/test_document_v2_architecture.py` (`12/12`), `tests/integration/test_engineering_projects.py` (`13/13`), `tests/acceptance/test_p0a_017.py` (`3/3`), `tests/acceptance/test_p0a_036.py` (`2/2`), `tests/acceptance/test_p0a_037.py` (`2/2`): **`32 passed in 97.58s`**.
  - Worker lifecycle suite (`tests/cad/test_reusable_worker.py`, `test_worker_resources.py`, `tests/integration/test_worker_admission.py`, `test_worker_record_locking.py`, `test_worker_retirement.py` with `-o addopts='' -ra`): **`19 passed, 2 skipped in 3.30s`** (optional `cadquery` skips only).

---

## 7. Open Phase 3+ & Physical Validation Boundaries (Acceptance Checklist)

- [x] **Native V2 Document Roundtrip & Asset Staging (`Tests A, B, C, D, E`):** Zero data loss across `geometry.assets`, `legacy_parts`/`legacy_rotors`, unreferenced `part_definitions`, `geometry_asset_id`, `parent_instance_id`, `q`/`-q` quaternions, `electrical_connections`, `experiment.parameters`, and `evidence_records[].metrics/artifacts`.
- [x] **Legacy V1 Compatibility & Refusal Contract (`Tests F, G`):** `helicopter` preserved; lossy exports fail closed unless explicitly allowed; caller document unmutated.
- [x] **Crash-Safe Recovery, Concurrency & Version Immutability (`Tests H, I, J, K`):** Generation-staged `gen_00000N/` atomic commit, strict fail-closed manifest/asset checks, explicit `SaveStatus` propagation, immutable `versions/<pid>/` history protection, and non-redirecting restore.
- [x] **Strict Cross-Language Schema Parity (`Section 10`):** C++ `validate_v2_document_strict` matches Python `EngineeringDocumentV2` / `document_v2.schema.json`.
- [ ] **Phase 3+ Topological Naming / Full B-Rep Assembly Authoring & Physical Gates (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`, `P0D-022`):** Cleanly deferred out of Phase 2 scope; all 20 benchmark datasets remain `DEVELOPMENT`.


