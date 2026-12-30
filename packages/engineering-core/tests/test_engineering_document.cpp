#include "lab/engineering_document.hpp"
#include "lab/peer_bundle.hpp"
#include "lab/test_assert.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <thread>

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
        const auto parsed_a = lab::json::parse(doc_a);
        const auto parsed_b = lab::json::parse(doc_b);
        const std::string jcs_sha_a = lab::json::jcs_sha256_hex(*parsed_a);
        const std::string jcs_sha_b = lab::json::jcs_sha256_hex(*parsed_b);
        const std::string eng_sha_a = lab::compute_v2_engineering_input_sha256(*parsed_a);
        const std::string eng_sha_b = lab::compute_v2_engineering_input_sha256(*parsed_b);
        std::uint64_t gen_a1 = 0, gen_b1 = 0;
        LAB_CHECK(lab::save_project_recovery_snapshot_cpp(
            tmp_dir, u1, target, doc_a, jcs_sha_a, eng_sha_a, &err, {}, "sess_a", 0, false, &gen_a1));
        LAB_CHECK(gen_a1 == 1);
        LAB_CHECK(lab::save_project_recovery_snapshot_cpp(
            tmp_dir, u2, tmp_dir / "other.json", doc_b, jcs_sha_b, eng_sha_b, &err, {}, "sess_b", 0, false, &gen_b1));
        LAB_CHECK(gen_b1 == 1);

        std::string rec_a, rec_b;
        std::uint64_t rgen_a = 0;
        std::filesystem::path asset_root_a;
        LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, u1, rec_a, &err, {}, &rgen_a, nullptr, &asset_root_a));
        LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, u2, rec_b, &err));
        LAB_CHECK(rec_a == doc_a && rec_b == doc_b && rgen_a == 1);
        LAB_CHECK(asset_root_a == tmp_dir / "recovery" / u1 / "gen_000001");

        const auto ptr_a = tmp_dir / "recovery" / u1 / "committed.v2.json";
        const auto original_ptr = read_file_str(ptr_a);
        auto bad_ptr = lab::json::parse(original_ptr);
        LAB_CHECK(bad_ptr.has_value());
        bad_ptr->set("generation", 2);
        LAB_CHECK(lab::atomic_write_file(ptr_a, lab::json::serialize_pretty(*bad_ptr)).ok);
        std::string unchanged = "previous document";
        std::uint64_t unchanged_generation = 99;
        std::string error_category;
        LAB_CHECK(!lab::recover_project_snapshot_cpp(tmp_dir, u1, unchanged, &err, {},
                                                     &unchanged_generation, &error_category));
        LAB_CHECK(error_category == "corrupt_recovery");
        LAB_CHECK(unchanged == "previous document" && unchanged_generation == 99);
        LAB_CHECK(lab::atomic_write_file(ptr_a, original_ptr).ok);

        // Interrupted generation 2 recovery updates preserve committed generation 1 (Test H)
        const std::string doc_a2 = "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + lab::generate_uuid_v4() + "\",\"document_revision\":2,\"name\":\"ProjA_v2\"}}";
        const auto parsed_a2 = lab::json::parse(doc_a2);
        const std::string jcs_a2 = lab::json::jcs_sha256_hex(*parsed_a2);
        const std::string eng_a2 = lab::compute_v2_engineering_input_sha256(*parsed_a2);
        for (auto st : {
                 lab::RecoveryFaultHook::Stage::BeforeSnapshotWrite,
                 lab::RecoveryFaultHook::Stage::AfterSnapshotBeforeManifest,
                 lab::RecoveryFaultHook::Stage::AfterManifestBeforeCommitPointer,
                 lab::RecoveryFaultHook::Stage::AtCommitPointerReplace}) {
            lab::RecoveryFaultHook rfh{st};
            LAB_CHECK(!lab::save_project_recovery_snapshot_cpp(
                tmp_dir, u1, target, doc_a2, jcs_a2, eng_a2, &err, {}, "sess_a", gen_a1, true, nullptr, &rfh));
            std::string rec_after_fault;
            std::uint64_t gen_after_fault = 0;
            LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, u1, rec_after_fault, &err, {}, &gen_after_fault));
            LAB_CHECK(rec_after_fault == doc_a && gen_after_fault == 1);
        }

        // Concurrent session conflict detection
        std::uint64_t gen_a2 = 0;
        LAB_CHECK(lab::save_project_recovery_snapshot_cpp(
            tmp_dir, u1, target, doc_a2, jcs_a2, eng_a2, &err, {}, "sess_a", gen_a1, true, &gen_a2));
        LAB_CHECK(gen_a2 > gen_a1);
        LAB_CHECK(!lab::save_project_recovery_snapshot_cpp(
            tmp_dir, u1, target, doc_a, jcs_sha_a, eng_sha_a, &err, {}, "sess_other", gen_a1, true));
        std::string rec_concurrent;
        std::filesystem::path asset_root_a2;
        LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, u1, rec_concurrent, &err, {}, nullptr, nullptr, &asset_root_a2));
        LAB_CHECK(rec_concurrent == doc_a2);
        LAB_CHECK(asset_root_a2 != asset_root_a && read_file_str(asset_root_a2 / "snapshot.v2.json") == rec_concurrent);

        // Overlapping multi-thread recovery writes do not clobber each other's staging/generations
        {
            const std::string race_u = lab::generate_uuid_v4();
            const std::string rdoc = "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + race_u + "\",\"revision_id\":\"" + lab::generate_uuid_v4() + "\",\"name\":\"RaceRec\"}}";
            const auto rp = lab::json::parse(rdoc);
            const std::string rjcs = lab::json::jcs_sha256_hex(*rp);
            const std::string reng = lab::compute_v2_engineering_input_sha256(*rp);
            std::uint64_t gens[4]{};
            bool oks[4]{};
            std::vector<std::thread> threads;
            for (int ti = 0; ti < 4; ++ti) {
                threads.emplace_back([&, ti]() {
                    std::string terr;
                    oks[ti] = lab::save_project_recovery_snapshot_cpp(
                        tmp_dir, race_u, tmp_dir / "race.json", rdoc, rjcs, reng, &terr, {},
                        "sess_" + std::to_string(ti), 0, false, &gens[ti]);
                });
            }
            for (auto &t : threads) t.join();
            std::set<std::uint64_t> seen_gens;
            for (int ti = 0; ti < 4; ++ti) {
                LAB_CHECK(oks[ti]);
                seen_gens.insert(gens[ti]);
            }
            LAB_CHECK(seen_gens.size() == 4);
            std::string r_out;
            std::uint64_t r_final_gen = 0;
            LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, race_u, r_out, &err, {}, &r_final_gen));
            LAB_CHECK(r_final_gen == 4 && r_out == rdoc);
        }

        // Tampering or missing manifest/digest/project_id on a recovery dir MUST fail closed (Test H)
        const auto bad_u = lab::generate_uuid_v4();
        const std::string bad_doc = "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + bad_u + "\",\"revision_id\":\"" + lab::generate_uuid_v4() + "\",\"name\":\"BadRec\"}}";
        const auto p_bad = lab::json::parse(bad_doc);
        std::uint64_t bgen = 0;
        LAB_CHECK(lab::save_project_recovery_snapshot_cpp(
            tmp_dir, bad_u, tmp_dir / "bad.json", bad_doc,
            lab::json::jcs_sha256_hex(*p_bad), lab::compute_v2_engineering_input_sha256(*p_bad),
            &err, {}, "sb", 0, false, &bgen));
        const auto man_path = tmp_dir / "recovery" / bad_u / "gen_000001" / "manifest.v2.json";
        {
            const std::string orig_man = read_file_str(man_path);
            // Missing digest in manifest
            LAB_CHECK(lab::atomic_write_file(man_path, "{\"document_version\":\"2.0\",\"project_id\":\"" + bad_u + "\"}").ok);
            std::string dummy;
            LAB_CHECK(!lab::recover_project_snapshot_cpp(tmp_dir, bad_u, dummy, &err));
            // Corrupt JSON manifest
            LAB_CHECK(lab::atomic_write_file(man_path, "{corrupt").ok);
            LAB_CHECK(!lab::recover_project_snapshot_cpp(tmp_dir, bad_u, dummy, &err));
            // Missing manifest entirely
            std::filesystem::remove(man_path);
            LAB_CHECK(!lab::recover_project_snapshot_cpp(tmp_dir, bad_u, dummy, &err));
            LAB_CHECK(lab::atomic_write_file(man_path, orig_man).ok);
            LAB_CHECK(lab::recover_project_snapshot_cpp(tmp_dir, bad_u, dummy, &err));
        }

        // Hierarchical SE(3) transforms + quaternion q/-q physical equivalence (Test E & Section 5)
        {
            const std::string hdoc = R"({
                "schema_id": "aeroforge.engineering_document.v2",
                "document_version": "2.0",
                "metadata": {
                    "project_id": ")" + u1 + R"(",
                    "revision_id": ")" + lab::generate_uuid_v4() + R"(",
                    "name": "HierarchyTest"
                },
                "assembly": {
                    "part_definitions": [{"part_def_id": "d1"}],
                    "instances": [
                        {
                            "instance_id": "root_p",
                            "part_def_id": "d1",
                            "parent_instance_id": null,
                            "position_m": [1.0, 2.0, 0.0],
                            "orientation_wxyz": [-0.7071067811865476, 0.0, 0.0, -0.7071067811865475]
                        },
                        {
                            "instance_id": "child_c",
                            "part_def_id": "d1",
                            "parent_instance_id": "root_p",
                            "position_m": [1.0, 0.0, 0.0],
                            "orientation_wxyz": [1.0, 0.0, 0.0, 0.0]
                        }
                    ]
                }
            })";
            const auto hp = lab::json::parse(hdoc, &err);
            LAB_CHECK(hp.has_value());
            lab::json::Value hv2;
            LAB_CHECK(lab::normalize_to_v2_document(*hp, hv2).ok);
            std::map<std::string, lab::RigidTransform3D> poses;
            LAB_CHECK(lab::compute_assembly_world_transforms(hv2, poses, &err));
            const auto &wc = poses.at("child_c");
            LAB_CHECK(std::abs(wc.position_m[0] - 1.0) < 1e-6);
            LAB_CHECK(std::abs(wc.position_m[1] - 3.0) < 1e-6);
            LAB_CHECK(std::abs(wc.position_m[2] - 0.0) < 1e-6);
            LAB_CHECK(lab::same_physical_rotation_wxyz(wc.orientation_wxyz, {0.7071067811865476, 0.0, 0.0, 0.7071067811865475}));
        }

        // Strict C++20 Section 10 validation parity checks
        {
            const std::string base_rid = lab::generate_uuid_v4();
            const std::vector<std::string> invalid_docs = {
                // Wrong schema_id
                "{\"schema_id\":\"wrong.schema.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"}}",
                // Unsupported units
                "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"conventions\":{\"units\":\"Imperial\"},\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"}}",
                // Wrong coordinate frame
                "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"conventions\":{\"world_frame\":\"ned\"},\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"}}",
                // Malformed field type
                "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"},\"vehicle_params\":{\"rotor_count\":\"four\"}}",
                // Invalid physical range
                "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"},\"vehicle_params\":{\"wingspan_m\":-2.0}}",
                // Invalid classification
                "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"},\"classification\":{\"vehicle_family\":\"submarine\"}}",
                // Unsupported mandatory extension
                "{\"schema_id\":\"aeroforge.engineering_document.v2\",\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" + u1 + "\",\"revision_id\":\"" + base_rid + "\",\"name\":\"X\"},\"mandatory_extension\":{\"enabled\":true}}"
            };
            for (const auto &inv : invalid_docs) {
                const auto p = lab::json::parse(inv);
                LAB_CHECK(p.has_value());
                lab::json::Value out;
                const auto vr = lab::normalize_to_v2_document(*p, out);
                LAB_CHECK(!vr.ok);
            }
        }

        LAB_CHECK(lab::save_project_version_snapshot_cpp(tmp_dir, u1, "ProjA", lab::generate_uuid_v4(), 1, doc_a, jcs_sha_a, eng_sha_a, "v1"));
        LAB_CHECK(lab::save_project_version_snapshot_cpp(tmp_dir, u2, "ProjB", lab::generate_uuid_v4(), 1, doc_b, jcs_sha_b, eng_sha_b, "v1"));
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

        // F1 UI01: structural_material_id, structural_youngs_modulus_pa, structural_yield_mpa strict validation
        lab::json::Value v2_mat = *base_parsed;
        lab::json::Value v2_mat_norm;
        LAB_CHECK(lab::normalize_to_v2_document(v2_mat, v2_mat_norm).ok);
        const auto unset_material_hash = lab::compute_v2_engineering_input_sha256(v2_mat_norm);
        auto null_material = v2_mat_norm;
        null_material.find_mut("discipline_params")->set("structural_material_id", nullptr);
        null_material.find_mut("discipline_params")->set("structural_youngs_modulus_pa", nullptr);
        null_material.find_mut("discipline_params")->set("structural_yield_mpa", nullptr);
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(null_material) == unset_material_hash);
        lab::json::Value normalized_null_material;
        LAB_CHECK(lab::normalize_to_v2_document(null_material, normalized_null_material).ok);
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(normalized_null_material) == unset_material_hash);
        v2_mat_norm.find_mut("discipline_params")->set("structural_material_id", "alu_6061_t6");
        v2_mat_norm.find_mut("discipline_params")->set("structural_youngs_modulus_pa", 68.9e9);
        v2_mat_norm.find_mut("discipline_params")->set("structural_yield_mpa", 276.0);
        lab::json::Value v2_out;
        LAB_CHECK(lab::normalize_to_v2_document(v2_mat_norm, v2_out).ok);
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(v2_mat_norm) != unset_material_hash);

        lab::json::Value bad_mat = v2_mat_norm;
        bad_mat.find_mut("discipline_params")->set("structural_youngs_modulus_pa", -1.0);
        LAB_CHECK(!lab::normalize_to_v2_document(bad_mat, v2_out).ok);
        bad_mat = v2_mat_norm;
        bad_mat.find_mut("discipline_params")->set("structural_material_id", "");
        LAB_CHECK(!lab::normalize_to_v2_document(bad_mat, v2_out).ok);
    }

    std::cout << "test_engineering_document: ALL PASSED\n";
    return 0;
}
