#pragma once
#include "cad_types.hpp"
#include "cad_mesh_builder.hpp"
#include "lab/solver_identity.hpp"

namespace aerolab {

// Frozen before dispatch. These fields include CAD semantics that are
// not part of the existing position/index-only analysis mesh hash.
inline std::string study_source(const GeneratedCADScene &scene) {
    lab::ScientificDigest d("native.source");
    d.field("mesh", compute_scene_mesh_sha256(scene));
    d.field("faces", scene.tri_face_ids);
    d.field("solids", scene.tri_solid_ids);
    d.field("reference_area_m2", scene.reference_area_m2);
    d.field("regions", scene.solid_regions.size());
    for (const auto &s : scene.solid_regions) {
        d.field("id", s.solid_id);
        d.field("material", s.material_id);
        d.field("resolved", s.material_resolved);
        d.field("participates", s.participate_structural);
        d.field("rho", s.density_kg_m3);
        d.field("E", s.youngs_modulus_pa);
        d.field("nu", s.poisson_ratio);
        d.field("cte", s.thermal_expansion_per_k);
    }
    d.field("rotors", scene.installed_rotors.size());
    for (const auto &r : scene.installed_rotors) {
        d.field("center_m", r.center_m);
        d.field("axis", r.thrust_axis);
        d.field("diameter_m", r.diameter_m);
        d.field("blades", r.blade_count);
        d.field("spin", r.spin_direction);
        d.field("torque_per_thrust_nm_n", r.torque_per_thrust_nm_n);
    }
    return d.finish();
}

inline std::string fluid_boundary(const lab::ViscousCfdConfig &x) {
    lab::ScientificDigest d("viscous.boundary");
    d.field("mode", x.boundary_mode);
    d.field("airspeed_m_s", x.airspeed_m_s);
    d.field("alpha_deg", x.alpha_deg);
    d.field("beta_deg", x.beta_deg);
    d.field("rho", x.air_density_kg_m3);
    d.field("turbulence", x.turbulence_intensity);
    d.field("temperature_k", x.temperature_k);
    d.field("outlet_gauge_pressure_pa", x.outlet_gauge_pressure_pa);
    d.field("thermal_bc", x.thermal_bc);
    d.field("wall_temperature_k", x.wall_temperature_k);
    d.field("wall_heat_flux_w_m2", x.wall_heat_flux_w_m2);
    d.field("wall_roughness_m", x.wall_roughness_m);
    d.field("couette_top_u_m_s", x.couette_top_u_m_s);
    d.field("rotors", x.rotor_disks);
    return d.finish();
}

inline std::string structural_boundary(const lab::NonlinearFeaConfig &x) {
    lab::ScientificDigest d("nonlinear.boundary");
    d.field("default_support", x.enforce_default_root_y_mid_bc);
    d.field("fixed_nodes", x.fixed_node_indices);
    d.field("prescribed", x.prescribed_dofs);
    d.field("load_source", x.load_source);
    d.field("forces_n", x.nodal_forces_n);
    d.field("gravity", x.enable_gravity_inertia);
    d.field("body_accel_m_s2", x.body_accel_m_s2);
    d.field("factor", x.load_factor_g);
    d.field("history", x.load_history_factors);
    d.field("aero_lift_n", x.aero_lift_n);
    d.field("pressure", x.cfd_provenance);
    d.field("cp", x.tri_cp);
    d.field("thermal_delta_c", x.thermal_delta_c);
    d.field("elem_thermal_delta_c", x.elem_thermal_delta_c);
    return d.finish();
}

struct StudyContent {
    std::string source, config, mesh, boundary, upstream, output;
    std::string units, support;

    void publish(EmbeddedCfdFeaCache &cache, const std::string &solver,
                 const std::string &input, bool fluid_ok, bool structural_ok) const {
        lab::ScientificDigest request("native.request");
        request.field("solver", solver);
        request.field("input", input);
        request.field("source", source);
        request.field("configuration", config);
        request.field("boundary", boundary);
        request.field("upstream_content", upstream);
        cache.request_sha256 = request.finish();
        cache.computational_mesh_sha256 = mesh;
        cache.boundary_conditions_sha256 = boundary;

        lab::ScientificDigest result("native.result");
        result.field("request", cache.request_sha256);
        result.field("mesh", mesh);
        result.field("fields", output);
        result.field("units", units);
        result.field("support", support);
        result.field("fluid_ok", fluid_ok);
        result.field("structural_ok", structural_ok);
        result.field("field_available", cache.has_field);
        result.field("panel_cp", cache.panel_cp);
        result.field("panel_cf", cache.panel_cf);
        result.field("panel_y_plus", cache.panel_y_plus);
        result.field("panel_vm_mpa", cache.panel_vm_mpa);
        result.field("panel_plastic_strain", cache.panel_plastic_strain);
        result.field("panel_damage_fi", cache.panel_damage_fi);
        cache.result_sha256 = result.finish();
    }
};

} // namespace aerolab
