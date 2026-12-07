# Aerodynamics Lab — Original Phase 2 Engineering Report
## Universal Engineering Document Architecture (`document_version = "2.0"`)

**Starting baseline commit:** `06498698aed181bd755a24c296f6ba53bc60d703`  
**Previous CI:** <https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/47814352482>  
**Execution scope:** Original Phase 2 ONLY (Phase 3 not started; CFD/FEA numerical solvers and Electrophysics Lab untouched; WP1–WP3 `1.0` contract lock preserved intact).

---

## 1. Executive Summary of Architectural Repairs

Phase 2 replaces ad-hoc substring parsing, shared global recovery paths, `uuid5` name hashing, unsafe non-atomic copy fallbacks, and partial flat JSON snapshots with a single authoritative, versioned, cross-language (`Python 3.11` + `C++20`) engineering document architecture (`document_version = "2.0"`, `schema_id = "aeroforge.engineering_document.v2"`):

1. **Frozen `1.0` Contract Coexistence:** `docs/contracts/wp1-wp3-1/` (`foundation.py`, `project.py`, `cad.py`, `lock.json`) remains 100% unchanged and locked (`scripts/export_contracts.py --check` green). Phase 2 introduces `aeroforge_schemas.document_v2` (`packages/shared-schemas/aeroforge_schemas/document_v2.py`), exported JSON Schema (`docs/contracts/phase2-doc-v2/document_v2.schema.json`), and pure C++20 `lab::engineering_document` (`packages/engineering-core/include/lab/engineering_document.hpp`, `src/engineering_document.cpp`).
2. **Authoritative RFC 8259 Parser & RFC 8785 JCS Fingerprints:** Replaced brittle `find_val` substring scanning in `apps/native/src/worker_ipc.cpp` (`WorkerIPC::load_project_payload_json` -> `WorkerIPC::load_document_v2_json`) with a zero-dependency C++20 RFC 8259 strict parser that rejects duplicate object keys, truncated inputs, trailing tokens, `NaN`/`Infinity`, malformed numbers (`01`, `.5`, `1.`), unpaired UTF-16 surrogates, invalid UTF-8, depth `> 128`, and numeric overflow. Both C++20 and Python implement RFC 8785 JCS (UTF-16 code-unit sorting + ES6 shortest IEEE-754 number formatting) verified bit-for-bit against frozen golden SHA-256 vectors (`tests/fixtures/phase2_documents/jcs_golden_vectors.json`).
3. **Independent UUIDv4 Project Identity & Fork Lineage:** Replaced `uuid5` hash-from-name/family in `packages/desktop_worker/project_workflow.py` (`create_project_document`) and added independent RFC 9562 UUIDv4 generation (`BCryptGenRandom` on Windows, `/dev/urandom` on POSIX, `uuid.uuid4()` in Python). Saving a copy preserves `project_id`; forking creates a fresh UUIDv4 `project_id` + `revision_id` with explicit `forked_from_project_id` and `forked_from_revision_id` lineage while preserving engineering parameters and historical evidence context.
4. **Vehicle Category vs Template/Benchmark Separation:** Canonical 17 native `VehicleFamily` values map explicitly into separated `classification.vehicle_family`, `design_template` (e.g., `"custom_part"`), `benchmark_preset` (e.g., `"benchmark_200"`, `"benchmark_2000"`), and `native_family_enum` while remaining 100% round-trip lossless.
5. **Domain Separation & Explicit SI / Hamilton `wxyz` Contracts:**
   - **Reusable vs Placed:** `assembly.part_definitions` vs placed `assembly.instances` (`position_m`, active Hamilton `orientation_wxyz` unit quaternion validator `|‖q‖ - 1| <= 1e-5`).
   - **Cycle-Free vs Cyclic Graphs:** Containment hierarchies (`instances.parent_instance_id`, `bodies.parent_body_id`) fail closed on any cycle; mechanical mates and electrical connections permit valid cyclic mechanism graphs while rejecting self-mates and unknown body references; control DAG node IDs require uniqueness.
   - **Previously Omitted Fields Preserved Losslessly:** `fuselage_length_m`, `fuselage_radius_m`, `frame_width_m`, `hub_height_m`, `inserted_parts[].rot_deg`, `composite_layup.plies`, `control_graph.nodes`, `boundary_conditions` (`fea_fixed_face_ids`, `fea_loaded_face_ids`, `cfd_inlet_face_ids`, `cfd_outlet_face_ids`), `active_part` material/density/workplane/freeform sketch/features, and unknown historical `experiment.backend_id` strings.
   - **Presentation Segregated:** Camera orbit, section cut, shading mode, layout, navigation preset, display unit system (`MetricSI`/`AviationImperial`), and UI panel flags persist cleanly inside `presentation_preferences` and are excluded from `engineering_input_sha256`.
6. **Transactional Persistence, Symlink-Free Assets & Project-UUID-Isolated Recovery/Versioning:**
   - `lab::atomic_write_file` writes to a unique PID+sequence temp file in the target directory, flushes OS buffers (`FlushFileBuffers` on Win32, `fsync` on POSIX), and atomically replaces the destination (`ReplaceFileW` / `MoveFileExW` on Win32, `rename` + dir `fsync` on POSIX) with zero destructive `copy_file` fallbacks and deterministic fault-injection verification.
   - `apps/api/app/services/project_assets.py` and `lab::verify_safe_relative_asset_path` reject `..` traversal, drive/root escapes, symlinks, and Win32 reparse points/junctions before SHA-256 verification.
   - Recovery snapshots and version histories in both C++20 (`--no-python` compatible) and Python isolate per `project_id` UUID (`recovery/<project_id>/`, `versions/<project_id>/`) with writable OS state directory fallback (`resolve_writable_state_dir`) and fail-closed reporting on corrupted version indices.
7. **Dependency Tracking, Immutable Async Snapshots & Evidence Preservation:**
   - Editing physical/engineering inputs updates `document_revision`, links `parent_revision_id`, updates `engineering_input_sha256`, and transitions matching `CURRENT` records in `evidence_records` to `STALE` **without deleting historical evidence**. Editing `presentation_preferences` leaves `engineering_input_sha256` and `CURRENT` evidence untouched.
   - Native async CFD/FEA threads capture immutable `(project_id, engineering_input_sha256, design_rev_hash)` snapshots and discard completed jobs if the user edited, switched, or forked projects mid-solve.

---

## 2. Modified & Added Modules

- **Schemas & Python Workflow:**
  - `packages/shared-schemas/aeroforge_schemas/document_v2.py`
  - `docs/contracts/phase2-doc-v2/document_v2.schema.json`
  - `packages/desktop_worker/project_workflow.py`
  - `apps/api/app/services/project_assets.py`
  - `scripts/lab_project.py` (`validate-v2`, `migrate-v2`, `save-version-v2`, `list-versions-v2`, `recover-v2`, `fork-v2`)
- **C++20 Core (`lab_core`):**
  - `packages/engineering-core/include/lab/engineering_document.hpp`
  - `packages/engineering-core/src/engineering_document.cpp`
  - `packages/engineering-core/CMakeLists.txt` (`ctest_engineering_document` + `-UNDEBUG` enforcement)
  - `packages/engineering-core/tests/test_engineering_document.cpp`
- **Native Desktop Workbench (`apps/native/`):**
  - `apps/native/src/cad_types.hpp` (`DocumentIdentityMeta`)
  - `apps/native/src/cad_mesh_builder.cpp` (full `compute_design_revision_hash` physical coverage)
  - `apps/native/src/worker_ipc.hpp`, `apps/native/src/worker_ipc.cpp` (`build_document_v2_json`, `load_document_v2_json`, strict `load_project_payload_json`)
  - `apps/native/src/app_workbench.hpp`, `apps/native/src/app_workbench.cpp` (`new_project`, `open_project_file`, `save_project_file`, `save_project_copy_preserving_id`, `fork_project_to_file`, `save_version_snapshot`, `list_versions`, `restore_version_snapshot`, `autosave_session`, `restore_last_session`, cross-project/stale async rejection)
  - `apps/native/src/menus_and_panels.cpp` (File menu Save / Save Copy / Fork / Version / Recovery actions)
  - `apps/native/tests/native_cad_tests.cpp`
- **Documentation & Fixtures:**
  - `tests/fixtures/phase2_documents/*` (17 frozen fixtures + `MANIFEST.json`)
  - `docs/review/PHASE_2_FIELD_INVENTORY_AND_FIXTURES.md`
  - `docs/review/PHASE_1_BASELINE_CLOSEOUT.md` (Phase 1 crosswalk correction `P0A-036`/`P0A-037` + `P0D-018`/`P0D-022` verified `80/80` task IDs)
  - `docs/CAPABILITY_MATRIX.md`
  - `tests/integration/test_document_v2_architecture.py`

---

## 3. Observed Performance Benchmarks (Benchmark-200)

Measured via `Benchmark200` (`data/benchmarks/assembly-200/project.json`, 200 assembly instances, 21 external asset files totaling `1.74 MB`) in clean Python workflow run (`task-16410`):
- **RFC 8785 JCS canonicalization (`59,886 B`):** `13.37 ms`
- **Cold save (full 21-file SHA-256 verify + asset copy + recovery snapshot copy):** `5084.79 ms`
- **Warm save (re-verification + transactional overwrite):** `8604.87 ms`
- **Reopen & validate (`strict RFC 8259 + Pydantic v2 + 21-asset SHA-256 check`):** `1694.83 ms`

---

## 4. Open Phase 3+ & Physical Validation Boundaries

1. Phase 2 closes document identity, serialization, migration, persistence, asset integrity, and dependency tracking only. Phase 3 CAD/B-Rep topological naming and multi-body assembly authoring remain out of scope here.
2. Physical validation maturity of all simulation campaigns remains `DEVELOPMENT` / `UNVALIDATED_CUSTOM`; software document checks do not confer physical clearance (`P0A-027`–`P0A-033`, `P0A-040`, `P0D-018`, `P0D-022` remain open).

---

## 5. Observed Final Verification Receipts

All checks below ran after all source/fixture/schema edits:
- Governance checks (`export_contracts.py --check`, `reconcile_registry.py --check`, `check_master_plan.py --check`, `build_scientific_dossier.py --check`, `generate_capability_matrix.py --check`, `sync_issue_checklists.py --check`): **all 6 exited `0`**.
- `PHASE_1_BASELINE_CLOSEOUT.md` task-ID regex verification: **`all_refs: 80, missing_in_registry: []`**.
- Standalone `packages/engineering-core` Release CTest (`tests/integration/test_native_rk4_and_mobile_tiers.py` out-of-tree build & `ctest` + local `packages/engineering-core/build` `engineering_document`): **`16/16` passed**.
- Native Release desktop CTest (`apps/native/build`, Release): **`17/17` passed (`721.84 sec`; `native_cad_tests` `89.21 s`, `engineering_mms_vv` `577.43 s`, `engineering_document` `0.21 s`, `engineering_release_assert_guard` via `WILL_FAIL TRUE`)**.
- Native GUI smoke runs (`AerodynamicsLab.exe --smoke-test`, `--smoke-test --no-python`, `--smoke-test --no-python --4view`, `--smoke-test --benchmark-2000`): **all 4 exited `0`**.
- Phase 2 Python integration suite (`tests/integration/test_document_v2_architecture.py`): **`9 passed` (`100%`)**.
- Project workflow & asset regression suites (`tests/integration/test_project_assets.py`, `tests/integration/test_engineering_projects.py`, `tests/acceptance/test_p0a_017.py`, `test_p0a_036.py`, `test_p0a_037.py`): **`22 passed` (`100%`)**.
- Out-of-tree C++20 core build & full suite (`tests/integration/test_native_rk4_and_mobile_tiers.py`): **`2 passed` (`16/16` CTests green)**.

