#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace lab {

namespace json {

struct Value;
using Array = std::vector<Value>;
using Object = std::vector<std::pair<std::string, Value>>;

struct NumberVal {
    double as_double = 0.0;
    std::int64_t as_int = 0;
    bool is_int = false;
};

struct Value {
    using Variant = std::variant<std::nullptr_t, bool, NumberVal, std::string, Array, Object>;
    Variant data = nullptr;

    Value() = default;
    Value(std::nullptr_t) : data(nullptr) {}
    Value(bool b) : data(b) {}
    Value(int i) : data(NumberVal{static_cast<double>(i), static_cast<std::int64_t>(i), true}) {}
    Value(std::int64_t i) : data(NumberVal{static_cast<double>(i), i, true}) {}
    Value(double d) : data(NumberVal{d, 0, false}) {}
    Value(const char *s) : data(std::string(s ? s : "")) {}
    Value(std::string s) : data(std::move(s)) {}
    Value(Array a) : data(std::move(a)) {}
    Value(Object o) : data(std::move(o)) {}

    bool is_null() const { return std::holds_alternative<std::nullptr_t>(data); }
    bool is_bool() const { return std::holds_alternative<bool>(data); }
    bool is_number() const { return std::holds_alternative<NumberVal>(data); }
    bool is_string() const { return std::holds_alternative<std::string>(data); }
    bool is_array() const { return std::holds_alternative<Array>(data); }
    bool is_object() const { return std::holds_alternative<Object>(data); }

    const Value *find(const std::string &key) const;
    Value *find_mut(const std::string &key);
    void set(const std::string &key, Value val);

    bool get_bool(bool fallback = false) const;
    bool try_double(double &out) const;
    bool try_float(float &out) const;
    bool try_int(int &out) const;
    bool try_i64(std::int64_t &out) const;
    std::string get_string(const std::string &fallback = "") const;
    const Array *as_array() const { return std::get_if<Array>(&data); }
    const Object *as_object() const { return std::get_if<Object>(&data); }
};

// Strict RFC 8259 parser: rejects duplicate keys, trailing data, NaN/Inf,
// invalid escapes, unpaired UTF-16 surrogates, number overflow, and depth > 128.
std::optional<Value> parse(const std::string &input, std::string *error_out = nullptr);

// Lexicographic UTF-16 code-unit key comparison required by RFC 8785 Section 3.2.3.
bool utf16_key_less(const std::string &a, const std::string &b);

// RFC 8785 Section 3.2.2.3 ES6 shortest IEEE-754 double serialization.
std::string format_jcs_number(double v, std::int64_t int_val = 0, bool is_int = false);

// Canonical RFC 8785 JCS serializer (compact, UTF-16 sorted keys, minimal escapes).
std::string serialize_jcs(const Value &val);

// Pretty indented deterministic serializer (2-space indent, UTF-16 sorted keys).
std::string serialize_pretty(const Value &val, int indent = 0);

// Convenience SHA-256 over canonical RFC 8785 JCS UTF-8 bytes.
std::string jcs_sha256_hex(const Value &val);

} // namespace json

// Cryptographically random RFC 9562 UUIDv4 lowercase 8-4-4-4-12 string.
std::string generate_uuid_v4();
bool is_valid_uuid(const std::string &s);

// Active Hamilton wxyz quaternion & SE(3) utilities.
bool is_unit_quaternion_wxyz(const std::array<double, 4> &q, double tol = 1e-5);
std::array<double, 4> euler_deg_to_quat_wxyz(double roll_deg, double pitch_deg, double yaw_deg);
std::array<double, 3> quat_wxyz_to_euler_deg(const std::array<double, 4> &q);
std::array<double, 4> quat_multiply_wxyz(const std::array<double, 4> &a, const std::array<double, 4> &b);
std::array<double, 3> quat_rotate_wxyz(const std::array<double, 4> &q, const std::array<double, 3> &v);

struct RigidTransform3D {
    std::array<double, 3> position_m{0.0, 0.0, 0.0};
    std::array<double, 4> orientation_wxyz{1.0, 0.0, 0.0, 0.0};
};

RigidTransform3D compose_transform_wxyz(const RigidTransform3D &parent_world, const RigidTransform3D &child_local);
std::array<double, 3> transform_point_wxyz(const RigidTransform3D &t, const std::array<double, 3> &p_local);
bool same_physical_rotation_wxyz(const std::array<double, 4> &a, const std::array<double, 4> &b, double tol = 1e-6);
bool compute_assembly_world_transforms(
    const json::Value &doc_v2,
    std::map<std::string, RigidTransform3D> &out_world_poses,
    std::string *error_out = nullptr);

struct TransactionalFaultHook {
    enum class Stage { None, AfterTempWriteBeforeSync, BeforeAtomicReplace };
    Stage fail_at = Stage::None;
};

struct RecoveryFaultHook {
    enum class Stage {
        None,
        BeforeSnapshotWrite,
        AfterSnapshotBeforeManifest,
        AfterManifestBeforeCommitPointer,
        AtCommitPointerReplace
    };
    Stage fail_at = Stage::None;
};

enum class SaveStatus {
    CompleteSuccess,
    PartialRecoveryFailed,
    Failed
};

struct SaveOperationResult {
    SaveStatus status = SaveStatus::Failed;
    bool main_document_saved = false;
    bool recovery_snapshot_saved = false;
    bool conflict_detected = false;
    std::string detail;
};

// Cross-thread + OS-backed exclusive advisory file lock for project/recovery publication.
class ScopedProjectLock {
public:
    explicit ScopedProjectLock(const std::filesystem::path &lock_file_path, std::string *error_out = nullptr);
    ~ScopedProjectLock();
    ScopedProjectLock(const ScopedProjectLock &) = delete;
    ScopedProjectLock &operator=(const ScopedProjectLock &) = delete;
    bool locked() const { return locked_; }
    const std::string &error() const { return error_; }

private:
    struct Impl;
    Impl *impl_ = nullptr;
    bool locked_ = false;
    std::string error_;
};

// Checks for stale-session recovery generation or on-disk primary file divergence before saving.
bool check_project_write_conflict_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::string &session_id,
    std::uint64_t expected_base_generation,
    bool enforce_conflict_check,
    const std::filesystem::path &target_file_path,
    const std::string &expected_target_file_path,
    const std::string &expected_target_jcs_sha256,
    std::string *error_out = nullptr);

struct FileWriteResult {
    bool ok = false;
    std::string error_message;
};

// Writes content via unique temp file, OS buffer flush/sync, and atomic ReplaceFileW/MoveFileExW/rename.
// Existing destination bytes remain untouched on any failure or injected fault.
FileWriteResult atomic_write_file(
    const std::filesystem::path &destination,
    const std::string &content,
    const TransactionalFaultHook *fault_hook = nullptr);

// Validates relative path safely: blocks "..", drive/root escapes, symlinks, and Win32 reparse points.
bool verify_safe_relative_asset_path(
    const std::filesystem::path &root_dir,
    const std::string &rel_path,
    std::string *error_out = nullptr);

// Checks every declared asset entry under geometry.assets matches file presence, regular-file status,
// symlink-free containment, and expected lowercase 64-hex SHA-256.
bool verify_document_assets_safe(
    const json::Value &doc_v2,
    const std::filesystem::path &asset_root,
    std::string *error_category_out = nullptr,
    std::string *error_detail_out = nullptr);

// Verifies every declared geometry asset in source_root and atomically stages them into destination_root.
// Refuses symlinks, Win32 reparse points, path traversals, missing files, and SHA-256 mismatches.
FileWriteResult stage_document_assets_cpp(
    const json::Value &doc_v2,
    const std::filesystem::path &source_root,
    const std::filesystem::path &destination_root,
    bool verify_only = false);

// Converts to Win32 long-path form when needed while preserving Unicode characters.
std::filesystem::path to_fs_path(const std::filesystem::path &p);
bool create_directories_long_safe(const std::filesystem::path &dir, std::error_code &ec);

// Returns preferred_root/.local/<subdir> only for writable dev checkouts, otherwise OS writable app-state directory.
std::filesystem::path resolve_writable_state_dir(
    const std::filesystem::path &preferred_root,
    const std::string &subdir);

struct DocumentClassification {
    std::string vehicle_family = "multirotor";
    std::string design_template;
    std::string benchmark_preset;
    int native_family_enum = 0;
};

DocumentClassification classify_native_family_enum(int family_enum);
int native_family_enum_from_classification(
    const std::string &vehicle_family,
    const std::string &design_template,
    const std::string &benchmark_preset,
    int fallback_enum = 0);

struct GeometryAssetSpec {
    std::string id;
    std::string path;
    std::string sha256;
    std::string role = "exact_geometry";
};

struct DocumentEvidenceRecord {
    std::string evidence_id;
    std::string status = "CURRENT";               // CURRENT | STALE | FAILED | INCONCLUSIVE
    std::string qualification_state = "DEVELOPMENT"; // DEVELOPMENT | QUALIFIED | SYNTHETIC | UNVERIFIED
    std::string solver_id = "lab_core";
    int document_revision = 1;
    std::string revision_id;
    std::string engineering_input_sha256;
    std::string summary;
    json::Value metrics{json::Object{}};
    std::vector<std::string> artifacts;
};

struct DocumentVersionEntry {
    int version = 0;
    std::string id;
    std::string project_id;
    std::string revision_id;
    int document_revision = 1;
    std::string path;
    std::string document_sha256;
    std::string engineering_input_sha256;
    std::string saved_utc;
    std::string note;
};

struct DocumentValidationResult {
    bool ok = false;
    std::string error_category;
    std::string error_message;
    std::string migrated_from_version;
    bool legacy_uuid5_migrated = false;
};

// Reconciles evidence statuses in a v2 JSON Value against current engineering_input_sha256.
std::string compute_v2_engineering_input_sha256(const json::Value &doc_v2);
void reconcile_v2_evidence_staleness(json::Value &doc_v2);

// Validates containment tree cycles, body references, self-mates, unit quaternions, and control DAG uniqueness.
bool validate_v2_assembly_and_graphs(const json::Value &doc_v2, std::string *error_out = nullptr);

// Validates complete Version 2.0 contract (schema_id, conventions, classification, ranges, references, extra="forbid").
bool validate_v2_document_strict(
    const json::Value &doc_v2,
    std::string *error_category_out = nullptr,
    std::string *error_detail_out = nullptr);

// Migrates parsed JSON (v2.0, v1.0, v0.1, or legacy native-flat) into normalized v2.0 JSON Value.
DocumentValidationResult normalize_to_v2_document(const json::Value &parsed_root, json::Value &out_v2);

// Project-UUID-isolated generation-staged C++20 recovery & version history store (supports --no-python mode).
bool save_project_recovery_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::filesystem::path &target_file_hint,
    const std::string &v2_json_text,
    const std::string &doc_sha256,
    const std::string &eng_input_sha256,
    std::string *error_out = nullptr,
    const std::filesystem::path &asset_source_root = {},
    const std::string &session_id = "",
    std::uint64_t expected_base_generation = 0,
    bool enforce_conflict_check = false,
    std::uint64_t *out_committed_generation = nullptr,
    const RecoveryFaultHook *fault_hook = nullptr);

bool save_project_version_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::string &project_name,
    const std::string &revision_id,
    int document_revision,
    const std::string &v2_json_text,
    const std::string &doc_sha256,
    const std::string &eng_input_sha256,
    const std::string &note,
    DocumentVersionEntry *out_entry = nullptr,
    std::string *error_out = nullptr,
    const std::filesystem::path &asset_source_root = {});

std::vector<DocumentVersionEntry> list_project_versions_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    std::string *error_out = nullptr);

bool recover_project_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    std::string &out_v2_json_text,
    std::string *error_out = nullptr,
    const std::filesystem::path &restore_assets_to_root = {},
    std::uint64_t *out_generation = nullptr,
    std::string *out_error_category = nullptr,
    std::filesystem::path *out_verified_asset_root = nullptr);

bool remove_all_long_safe(const std::filesystem::path &target);

} // namespace lab
