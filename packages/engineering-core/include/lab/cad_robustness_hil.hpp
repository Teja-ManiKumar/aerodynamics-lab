#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

struct TopologyFuzzReport {
    bool valid = false;
    bool passed = false;
    int iterations = 0;
    int tracked_faces = 0;
    int broken_references = 0;
    double survival_rate_pct = 0.0;
};

struct MeshHealReport {
    bool valid = false;
    bool healed_watertight = false;
    int input_tris = 0;
    int removed_slivers = 0;
    int flipped_normals_fixed = 0;
    int stitched_vertices = 0;
    int open_boundary_edges = 0;
    int euler_characteristic = 0;
};

struct HilJitterFaultReport {
    bool valid = false;
    bool passed = false;
    int steps = 0;
    double target_dt_us = 2500.0;
    double p99_host_step_us = 0.0;
    double max_host_step_us = 0.0;
    int host_budget_overruns = 0;
    int biased_sensor_samples_verified = 0;
    int dropped_command_holds_verified = 0;
    int cutout_steps_verified = 0;
    bool watchdog_timeout_verified = false;
};

struct SobolUqReport {
    bool valid = false;
    bool passed = false;
    int samples = 0;
    double mean_endurance_min = 0.0;
    double std_endurance_min = 0.0;
    double p05_endurance_min = 0.0;
    double p95_endurance_min = 0.0;
    std::vector<std::string> param_names;
    std::vector<double> first_order_si;
    std::vector<double> total_order_sti;
    double sum_first_order = 0.0;
};

// Stress-test persistent topological edge/face IDs across N randomized parametric edits & rebuilds.
TopologyFuzzReport run_persistent_topology_fuzzer(int iterations = 400);

// Heal dirty non-manifold/sliver/inverted STL/B-Rep surface meshes and verify Euler-Poincare closure.
MeshHealReport heal_dirty_surface_mesh(
    std::vector<std::array<float, 3>> &verts,
    std::vector<std::uint32_t> &indices);

// Exercise an in-process sensor and command-link fixture on a logical clock.
// Host compute durations and the synthetic command responses are software evidence.
HilJitterFaultReport run_deterministic_hil_fault_campaign(int steps = 200);

// Saltelli Sobol global sensitivity indices (S_i, S_Ti) across mass, CD0, battery Wh, and hover efficiency.
SobolUqReport run_sobol_variance_uq(int base_n = 256);

} // namespace lab
