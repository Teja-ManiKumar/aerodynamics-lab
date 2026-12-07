#include "lab/engineering_document.hpp"
#include "lab/peer_bundle.hpp"
#include "lab/test_assert.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace {

std::filesystem::path locate_repo_root() {
    auto walk_up = [](std::filesystem::path p) -> std::filesystem::path {
        for (int i = 0; i < 8; ++i) {
            if (!p.empty() && std::filesystem::exists(p / "tests" / "fixtures" / "phase2_documents" / "jcs_golden_vectors.json")) {
                return p;
            }
            if (!p.has_parent_path() || p == p.parent_path()) break;
            p = p.parent_path();
        }
        return {};
    };
    if (auto r = walk_up(std::filesystem::current_path()); !r.empty()) return r;
    if (auto r = walk_up(std::filesystem::path(__FILE__).parent_path()); !r.empty()) return r;
    return {};
}

std::string read_file_str(const std::filesystem::path &p) {
    std::ifstream ifs(p, std::ios::binary);
    LAB_CHECK(ifs.is_open());
    return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
}

} // namespace

int main() {
    const auto repo = locate_repo_root();
    LAB_CHECK(!repo.empty());

    // 1. Strict RFC 8259 JSON parser fault tests
    std::string err;
    LAB_CHECK(!lab::json::parse("{\"a\":1,\"a\":2}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"nested\":{\"x\":1,\"x\":2}}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"a\":1", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"a\":1} trailing", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"x\":NaN}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"x\":Infinity}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"x\":01}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"x\":.5}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"x\":1.}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"x\":1e999}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"s\":\"\\uD83D\"}", &err).has_value());
    LAB_CHECK(!lab::json::parse("{\"s\":\"\\uDE00\"}", &err).has_value());
    {
        std::string deep(140, '[');
        deep += "1";
        deep += std::string(140, ']');
        LAB_CHECK(!lab::json::parse(deep, &err).has_value());
    }
    {
        const auto over_flt = lab::json::parse("{\"x\":1e100}", &err);
        LAB_CHECK(over_flt.has_value());
        float f = 0.0f;
        LAB_CHECK(!over_flt->find("x")->try_float(f));
    }

    // 2. Cross-language RFC 8785 JCS + SHA-256 golden vector parity
    {
        const auto vecs_val = lab::json::parse(read_file_str(repo / "tests" / "fixtures" / "phase2_documents" / "jcs_golden_vectors.json"), &err);
        LAB_CHECK(vecs_val.has_value() && vecs_val->is_array());
        for (const auto &v : *vecs_val->as_array()) {
            const auto parsed_in = lab::json::parse(v.find("json_text")->get_string(), &err);
            LAB_CHECK(parsed_in.has_value());
            const std::string got_jcs = lab::json::serialize_jcs(*parsed_in);
            const std::string got_sha = lab::json::jcs_sha256_hex(*parsed_in);
            const std::string exp_jcs = v.find("expected_jcs")->get_string();
            const std::string exp_sha = v.find("expected_sha256")->get_string();
            if (got_jcs != exp_jcs || got_sha != exp_sha) {
                std::cerr << "JCS mismatch for vector " << v.find("id")->get_string()
                          << "\n  got: " << got_jcs << " (" << got_sha << ")"
                          << "\n  exp: " << exp_jcs << " (" << exp_sha << ")\n";
                return 1;
            }
        }
    }

    // 3. UUIDv4 independence & uniqueness
    const std::string u1 = lab::generate_uuid_v4();
    const std::string u2 = lab::generate_uuid_v4();
    LAB_CHECK(lab::is_valid_uuid(u1) && lab::is_valid_uuid(u2) && u1 != u2);
    LAB_CHECK(u1[14] == '4');

    // 4. Quaternion wxyz & assembly graph checks
    const auto q = lab::euler_deg_to_quat_wxyz(10.0, -5.0, 45.0);
    LAB_CHECK(lab::is_unit_quaternion_wxyz(q));
    const auto eul = lab::quat_wxyz_to_euler_deg(q);
    LAB_CHECK(std::abs(eul[0] - 10.0) < 1e-6 && std::abs(eul[1] + 5.0) < 1e-6 && std::abs(eul[2] - 45.0) < 1e-6);

    {
        auto cyclic = lab::json::parse(R"({
            "assembly": {
                "part_definitions": [{"part_def_id": "arm"}],
                "instances": [
                    {"instance_id": "a", "part_def_id": "arm", "parent_instance_id": "b", "orientation_wxyz": [1,0,0,0]},
                    {"instance_id": "b", "part_def_id": "arm", "parent_instance_id": "a", "orientation_wxyz": [1,0,0,0]}
                ],
                "bodies": [], "mechanical_mates": []
            }
        })");
        LAB_CHECK(cyclic.has_value());
        std::string gerr;
        LAB_CHECK(!lab::validate_v2_assembly_and_graphs(*cyclic, &gerr));

        auto self_mate = lab::json::parse(R"({
            "assembly": {
                "part_definitions": [], "instances": [],
                "bodies": [{"id": "chassis"}],
                "mechanical_mates": [{"id": "m1", "parent_body": "chassis", "child_body": "chassis"}]
            }
        })");
        LAB_CHECK(self_mate.has_value());
        LAB_CHECK(!lab::validate_v2_assembly_and_graphs(*self_mate, &gerr));
    }

    // 5. Transactional save + fault injection + isolated recovery/version store + traversal guard
    const auto tmp_dir = std::filesystem::temp_directory_path() / ("aerolab_phase2_cpp_test_" + u1.substr(0, 8));
    std::filesystem::remove_all(tmp_dir);
    std::filesystem::create_directories(tmp_dir);
    {
        const auto target = tmp_dir / "project.json";
        const std::string baseline = "{\"document_version\":\"2.0\",\"ok\":true}\n";
        LAB_CHECK(lab::atomic_write_file(target, baseline).ok);

        lab::TransactionalFaultHook hook1{lab::TransactionalFaultHook::Stage::AfterTempWriteBeforeSync};
        LAB_CHECK(!lab::atomic_write_file(target, "{\"corrupted\":true}", &hook1).ok);
        LAB_CHECK(read_file_str(target) == baseline);

        lab::TransactionalFaultHook hook2{lab::TransactionalFaultHook::Stage::BeforeAtomicReplace};
        LAB_CHECK(!lab::atomic_write_file(target, "{\"corrupted\":true}", &hook2).ok);
        LAB_CHECK(read_file_str(target) == baseline);

        // Two distinct project UUIDs sharing the same state directory remain strictly isolated
        const std::string doc_a = "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + lab::generate_uuid_v4() + "\",\"name\":\"ProjA\"}}";
        const std::string doc_b = "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u2 + "\",\"revision_id\":\"" + lab::generate_uuid_v4() + "\",\"name\":\"ProjB\"}}";
        const std::string jcs_sha_a = lab::json::jcs_sha256_hex(*lab::json::parse(doc_a));
        const std::string jcs_sha_b = lab::json::jcs_sha256_hex(*lab::json::parse(doc_b));
        LAB_CHECK(lab::save_project_recovery_snapshot_cpp(tmp_dir, u1, target, doc_a, jcs_sha_a, "abc"));
        LAB_CHECK(lab::save_project_recovery_snapshot_cpp(tmp_dir, u2, tmp_dir / "other.json", doc_b, jcs_sha_b, "def"));

        std::string rec_a, rec_b;
        LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, u1, rec_a));
        LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, u2, rec_b));
        LAB_CHECK(rec_a == doc_a && rec_b == doc_b);

        LAB_CHECK(lab::save_project_version_snapshot_cpp(tmp_dir, u1, "ProjA", lab::generate_uuid_v4(), 1, doc_a, jcs_sha_a, "abc", "v1"));
        LAB_CHECK(lab::save_project_version_snapshot_cpp(tmp_dir, u2, "ProjB", lab::generate_uuid_v4(), 1, doc_b, jcs_sha_b, "def", "v1"));
        LAB_CHECK(lab::list_project_versions_cpp(tmp_dir, u1).size() == 1);
        LAB_CHECK(lab::list_project_versions_cpp(tmp_dir, u2).size() == 1);

        // Asset traversal guard
        LAB_CHECK(!lab::verify_safe_relative_asset_path(tmp_dir, "../escape.step"));
        LAB_CHECK(!lab::verify_safe_relative_asset_path(tmp_dir, "/etc/passwd"));
        LAB_CHECK(!lab::verify_safe_relative_asset_path(tmp_dir, "C:\\Windows\\win.ini"));
    }
    std::filesystem::remove_all(tmp_dir);

    // 6. All frozen fixtures migrate cleanly & evidence transitions CURRENT -> STALE on physical edit
    {
        const auto fix_dir = repo / "tests" / "fixtures" / "phase2_documents";
        const char *fixtures[] = {
            "legacy_multirotor.json", "v1_engineering_project.json",
            "native_multirotor.json", "native_fixed_wing.json",
            "native_helicopter.json", "native_vtol.json",
            "native_custom_part.json", "native_advanced_jet.json",
            "with_library_parts.json", "with_composite_plies.json",
            "with_controller_dag.json", "with_cfd_fea_bcs.json",
        };
        for (const char *fn : fixtures) {
            const auto parsed = lab::json::parse(read_file_str(fix_dir / fn), &err);
            LAB_CHECK(parsed.has_value());
            lab::json::Value v2;
            const auto mig = lab::normalize_to_v2_document(*parsed, v2);
            LAB_CHECK(mig.ok);
        }

        // Evidence staleness test
        const auto base_parsed = lab::json::parse(read_file_str(fix_dir / "native_multirotor.json"), &err);
        LAB_CHECK(base_parsed.has_value());
        lab::json::Value v2;
        LAB_CHECK(lab::normalize_to_v2_document(*base_parsed, v2).ok);
        const std::string h0 = lab::compute_v2_engineering_input_sha256(v2);

        lab::json::Value ev{lab::json::Object{}};
        ev.set("evidence_id", lab::generate_uuid_v4());
        ev.set("status", "CURRENT");
        ev.set("qualification_state", "DEVELOPMENT");
        ev.set("solver_id", "lab_core");
        ev.set("engineering_input_sha256", h0);
        v2.set("evidence_records", lab::json::Array{ev});

        // Presentation edit keeps CURRENT & identical hash
        lab::json::Value prefs{lab::json::Object{}};
        prefs.set("camera_yaw_rad", 1.25);
        v2.set("presentation_preferences", prefs);
        lab::reconcile_v2_evidence_staleness(v2);
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(v2) == h0);
        LAB_CHECK((*v2.find("evidence_records")->as_array())[0].find("status")->get_string() == "CURRENT");

        // Physical input edit flips CURRENT -> STALE without deleting record
        v2.find_mut("vehicle_params")->set("arm_length_m", 0.45);
        lab::reconcile_v2_evidence_staleness(v2);
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(v2) != h0);
        LAB_CHECK(v2.find("evidence_records")->as_array()->size() == 1);
        LAB_CHECK((*v2.find("evidence_records")->as_array())[0].find("status")->get_string() == "STALE");
    }

    std::cout << "test_engineering_document: ALL PASSED\n";
    return 0;
}
