#include "lab/solver_identity.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/unstructured_poly_fvm.hpp"
#include "lab/nonlinear_fea.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/cfd_multiphysics_pro.hpp"

namespace lab {

// v5 domain schemas. Order and names are part of the content contract.
// Exclude display products, checkpoint paths, progress callbacks and host timing.
#define FIELD(key) d.field(#key, x.key)
void append_science(ScientificDigest &d, const ConformalCfdMesh &x) {
    FIELD(valid); FIELD(watertight_sealed); FIELD(mesh_status); FIELD(status_detail); FIELD(mesh_type_label);
    FIELD(is_cut_cell_mesh); FIELD(input_dirty_gaps); FIELD(hexcore_cells); FIELD(cut_cells);
    FIELD(prism_bl_cells); FIELD(tet_cells); FIELD(wall_faces); FIELD(min_orthogonality_deg);
    FIELD(max_skewness); FIELD(estimated_y_plus); FIELD(surface_diag); FIELD(represented_solid_volume_m3);
    FIELD(represented_fluid_volume_m3); FIELD(represented_wall_area_m2); FIELD(volume_error_rel);
    FIELD(area_error_rel); FIELD(max_surface_deviation_m); FIELD(mean_surface_deviation_m);
    FIELD(max_normal_deviation_deg); FIELD(min_resolved_thickness_m); FIELD(min_cell_volume_m3);
    FIELD(max_cell_volume_m3); FIELD(max_closure_error); FIELD(mean_closure_error);
    FIELD(inverted_or_degenerate_cells); FIELD(connectivity_valid); FIELD(fluid_region_count);
    FIELD(connectivity_error); FIELD(nodes_m); FIELD(cells); FIELD(faces); FIELD(boundary_face_cad_ids);
    FIELD(cell_vol_frac); FIELD(cell_full_vol_m3); FIELD(cell_wall_dist_m); FIELD(cell_wall_normal);
    FIELD(cell_wall_centroid_m); FIELD(cell_wall_area_m2); FIELD(nx); FIELD(ny); FIELD(nz); FIELD(domain_min_m);
    FIELD(domain_max_m); FIELD(x_coords_m); FIELD(y_coords_m); FIELD(z_coords_m); FIELD(axis_bounds_valid);
    FIELD(min_dx_m); FIELD(max_dx_m); FIELD(avg_dx_m); FIELD(min_dy_m); FIELD(max_dy_m); FIELD(avg_dy_m);
    FIELD(min_dz_m); FIELD(max_dz_m); FIELD(avg_dz_m); FIELD(bg_total_vol_m3); FIELD(solid_contained_in_domain);
    FIELD(split_cell_fragments_detected); FIELD(requested_nx); FIELD(requested_ny); FIELD(requested_nz);
    if (x.split_bricks_partitioned > 0) FIELD(split_bricks_partitioned);
    FIELD(resolution_clamped); FIELD(total_component_count); FIELD(unresolved_component_count);
    FIELD(discretized_cutcell_solid_volume_m3); FIELD(subcell_solid_volume_m3); FIELD(geometry_accuracy_status);
    FIELD(component_solid_ids); FIELD(unresolved_component_ids); FIELD(cell_grid_ijk);
}

void append_science(ScientificDigest &d, const ConformalFeaMesh &x) {
    FIELD(valid); FIELD(nodes_m); FIELD(hex_elements); FIELD(quad_faces); FIELD(boundary_quad_face_ids);
    FIELD(face_id_to_nodes); FIELD(min_jacobian); FIELD(volume_m3); FIELD(snapped_surface_nodes);
    FIELD(inverted_or_degenerate_elements);
}

void append_science(ScientificDigest &d, const ViscousCfdConfig &x) {
    FIELD(closure); FIELD(nx); FIELD(ny); FIELD(nz); FIELD(max_outer_iters); FIELD(transient_steps);
    FIELD(dt_s); FIELD(airspeed_m_s); FIELD(alpha_deg); FIELD(beta_deg); FIELD(air_density_kg_m3);
    FIELD(temperature_k); FIELD(wall_heat_flux_w_m2); FIELD(turbulence_intensity); FIELD(wall_roughness_m);
    FIELD(outlet_gauge_pressure_pa); FIELD(chord_ref_m); FIELD(ref_area_m2); FIELD(enable_cht_thermal);
    FIELD(thermal_bc); FIELD(wall_temperature_k); FIELD(rotor_disks); FIELD(use_cut_cells);
    FIELD(allow_overlapping_multi_part); FIELD(use_staircase_legacy); FIELD(enable_cut_cell_redistribution);
    FIELD(enable_transient_cut_cell_redistribution); FIELD(redistribute_before_pressure_correction);
    FIELD(use_consistent_volume_preconditioning); FIELD(small_cell_precond_floor_frac);
    FIELD(pin_neumann_pressure_reference); FIELD(apply_subsonic_prandtl_glauert); FIELD(stretch_farfield_grid);
    FIELD(dom_pad_upstream_x_mult); FIELD(dom_pad_downstream_x_mult); FIELD(dom_pad_y_mult);
    FIELD(dom_pad_z_mult); FIELD(use_rhie_chow); FIELD(enable_outlet_flux_correction);
    FIELD(disable_immersed_solid); FIELD(use_central_advection); FIELD(integrate_forces_on_cad_surface);
    FIELD(custom_domain_bounds); FIELD(custom_dom_min_m); FIELD(custom_dom_max_m);
    FIELD(use_custom_axis_coords); FIELD(custom_x_coords_m); FIELD(custom_y_coords_m); FIELD(custom_z_coords_m);
    FIELD(align_axes_to_thin_features); FIELD(tri_solid_ids); FIELD(moment_ref_m);
    FIELD(hydrostatic_ref_point_m); FIELD(hydrostatic_ref_p_pa); FIELD(boundary_mode); FIELD(couette_top_u_m_s);
    FIELD(body_force_x_n_m3); FIELD(body_force_y_n_m3); FIELD(body_force_z_n_m3);
    FIELD(dynamic_viscosity_override_pa_s); FIELD(convergence_cont_tol); FIELD(convergence_mom_tol);
    FIELD(convergence_qoi_tol);
}

void append_science(ScientificDigest &d, const ViscousCfdResult &x) {
    FIELD(computational_mesh_sha256); FIELD(valid); FIELD(converged); FIELD(numerical_admissibility_ok);
    FIELD(spatial_convergence_qualified); FIELD(model_applicability_ok); FIELD(physical_validation_ok);
    FIELD(closure_name); FIELD(requested_closure); FIELD(executed_closure); FIELD(turbulence_model_label);
    FIELD(turbulence_equation_status); FIELD(turbulence_caveat); FIELD(eddy_viscosity_enabled);
    FIELD(molecular_viscosity_pa_s); FIELD(effective_viscosity_model); FIELD(mesh_type_label);
    FIELD(wall_treatment_label); FIELD(wall_function_active); FIELD(y_plus_applicable);
    FIELD(compressibility_treatment_label); FIELD(boundary_condition_label); FIELD(fallback_occurred);
    FIELD(fallback_reason); FIELD(redistribution_method_label); FIELD(stabilization_policy_label);
    FIELD(volume_treatment_label); FIELD(advection_form_label); FIELD(residual_equation_spec);
    FIELD(mesh_status); FIELD(surface_diag); FIELD(nx); FIELD(ny); FIELD(nz); FIELD(total_cells);
    FIELD(solid_cells); FIELD(fluid_cells); FIELD(cut_cells); FIELD(actual_bl_prism_cells);
    FIELD(wall_face_count); FIELD(iterations_run); FIELD(canceled_by_user); FIELD(incompatible_checkpoint);
    FIELD(corrupted_checkpoint); FIELD(dx_m); FIELD(dy_m); FIELD(dz_m); FIELD(min_dx_m); FIELD(max_dx_m);
    FIELD(avg_dx_m); FIELD(min_dy_m); FIELD(max_dy_m); FIELD(avg_dy_m); FIELD(min_dz_m); FIELD(max_dz_m);
    FIELD(avg_dz_m); FIELD(x_coords_m); FIELD(y_coords_m); FIELD(z_coords_m); FIELD(axis_bounds_valid);
    FIELD(mesh_mapping_verified); FIELD(mesh_mapping_error); FIELD(bg_total_vol_m3); FIELD(mapped_fluid_vol_m3);
    FIELD(volume_partition_residual_rel); FIELD(solid_contained_in_domain);
    FIELD(redistribution_conservation_ok); FIELD(redistribution_last_abs_err);
    FIELD(redistribution_max_abs_err); FIELD(cont_before_pp); FIELD(cont_after_pp_pre_redist);
    FIELD(cont_after_redist); FIELD(cont_after_bc); FIELD(cont_final); FIELD(cont_flux_projected);
    FIELD(neumann_pressure_nullspace_handled); FIELD(neumann_div_compatibility_sum_m3_s);
    FIELD(neumann_pp_mean_pa); FIELD(last_max_pp_pa); FIELD(effective_volume_consistent);
    FIELD(small_cut_cells_alpha_lt_025); FIELD(min_cut_alpha); FIELD(represented_solid_volume_m3);
    FIELD(represented_fluid_volume_m3); FIELD(represented_wall_area_m2);
    FIELD(discretized_cutcell_solid_volume_m3); FIELD(subcell_solid_volume_m3); FIELD(total_component_count);
    FIELD(unresolved_component_count); FIELD(fluid_region_count); FIELD(source_solid_ids);
    FIELD(geometry_accuracy_status); FIELD(gross_volume_guard_passed); FIELD(domain_geometry_resolved);
    FIELD(volume_error_rel); FIELD(area_error_rel); FIELD(max_closure_error); FIELD(continuity_residual);
    FIELD(continuity_residual_initial); FIELD(continuity_reduction_ratio); FIELD(domain_continuity_residual);
    FIELD(momentum_residual); FIELD(momentum_residual_initial); FIELD(momentum_reduction_ratio);
    FIELD(momentum_residual_raw_m_s2); FIELD(recomputed_final_momentum_residual);
    FIELD(recomputed_final_cont_residual); FIELD(phys_mom_ext_l2_n); FIELD(phys_mom_ext_linf_n);
    FIELD(phys_mom_accel_l2_m_s2); FIELD(phys_mom_accel_linf_m_s2); FIELD(phys_mom_norm_l2);
    FIELD(phys_mom_near_wall_l2); FIELD(phys_mom_cut_cell_l2); FIELD(phys_mom_regular_cell_l2);
    FIELD(phys_mom_cut_cell_max_n); FIELD(phys_mom_cut_cell_max_m_s2); FIELD(phys_mom_cons_ext_l2_n);
    FIELD(cl_tail_delta); FIELD(cd_tail_delta); FIELD(reynolds); FIELD(mach_inf); FIELD(peak_local_mach);
    FIELD(coeffs_available); FIELD(cl); FIELD(cd_total); FIELD(cd_pressure); FIELD(cd_friction); FIELD(cd_wave);
    FIELD(cy); FIELD(lift_n); FIELD(drag_n); FIELD(side_force_n); FIELD(moment_nm); FIELD(cm);
    FIELD(wall_shear_bottom_pa); FIELD(wall_shear_top_pa); FIELD(channel_flow_rate_m2_s); FIELD(mean_cf);
    FIELD(wall_y_plus_available); FIELD(min_wall_distance_m); FIELD(min_y_plus); FIELD(mean_y_plus);
    FIELD(max_y_plus); FIELD(median_y_plus); FIELD(p95_y_plus); FIELD(separation_frac);
    FIELD(wake_recirculation_length_m); FIELD(wake_recirculation_length_d); FIELD(wake_recirculation_resolved);
    FIELD(outer_cv_drag_n); FIELD(outer_cv_cd); FIELD(outer_cv_vs_surface_drag_diff_pct);
    FIELD(outer_cv_report); FIELD(tight_cv_report); FIELD(interior_cell_mom_residual_sum_n);
    FIELD(interior_noncons_mom_defect_n); FIELD(interior_cons_phys_mom_residual_sum_n);
    FIELD(interior_cons_phys_defect_n); FIELD(geometry_diag_status); FIELD(mass_cons_diag_status);
    FIELD(momentum_cons_diag_status); FIELD(wall_y_plus_diag_status); FIELD(force_balance_diag_status);
    FIELD(max_wall_temp_k); FIELD(strouhal_estimate); FIELD(prism_resolved_y_plus);
    FIELD(energy_equation_solved); FIELD(mass_conservation_available); FIELD(momentum_conservation_available);
    FIELD(energy_conservation_available); FIELD(mass_imbalance_pct); FIELD(raw_mass_imbalance_pct);
    FIELD(raw_mass_in_kg_s); FIELD(raw_mass_out_kg_s); FIELD(corrected_mass_out_kg_s);
    FIELD(momentum_imbalance_pct); FIELD(momentum_imbalance_xyz_pct); FIELD(momentum_imbalance_vec_pct);
    FIELD(energy_imbalance_pct); FIELD(force_pressure_n); FIELD(force_viscous_n); FIELD(conservation_ok);
    FIELD(outlet_flux_correction_applied); FIELD(last_outlet_m_scale); FIELD(nonfinite_detected);
    FIELD(clamp_activations); FIELD(mut_cap_activations); FIELD(clamp_counts); FIELD(corr_delta_vel_sum_m3_s);
    FIELD(corr_delta_p_sum_pa_m3); FIELD(corr_delta_rho_sum_kg); FIELD(corr_delta_k_sum_m5_s2);
    FIELD(corr_delta_omega_sum_m3_s); FIELD(corr_delta_srd_vel_sum_m4_s); FIELD(termination_reason);
    FIELD(warnings); FIELD(residual_history); FIELD(checkpoint_loaded); FIELD(tri_cp); FIELD(tri_cf);
    FIELD(tri_y_plus); FIELD(tri_temp_k); FIELD(domain_min_m); FIELD(domain_max_m); FIELD(field_cp);
    FIELD(field_p_pa); FIELD(field_mach); FIELD(field_u); FIELD(field_v); FIELD(field_w); FIELD(field_temp_k);
    FIELD(field_solid); FIELD(cell_centroids_m);
}

void append_science(ScientificDigest &d, const NonlinearFeaConfig &x) {
    FIELD(mode); FIELD(nx); FIELD(ny); FIELD(nz); FIELD(load_steps); FIELD(explicit_steps);
    FIELD(youngs_modulus_pa); FIELD(poisson_ratio); FIELD(density_kg_m3); FIELD(yield_strength_mpa);
    FIELD(hardening_modulus_mpa); FIELD(load_factor_g); FIELD(participating_structural_mass_kg);
    FIELD(expected_assembly_mass_kg); FIELD(complete_assembly_mass_kg); FIELD(nonstructural_lumped_mass_kg);
    FIELD(aero_lift_n); FIELD(reference_temp_c); FIELD(thermal_delta_c); FIELD(thermal_expansion_per_k);
    FIELD(material_id); FIELD(enforce_material_temp_limits); FIELD(ramp_thermal_with_load);
    FIELD(elem_youngs_modulus_pa); FIELD(elem_density_kg_m3); FIELD(elem_material_ids); FIELD(tri_solid_ids);
    FIELD(region_materials); FIELD(elem_thermal_expansion_per_k); FIELD(elem_thermal_delta_c);
    FIELD(load_history_factors); FIELD(impact_velocity_m_s); FIELD(impactor_mass_kg); FIELD(wall_temp_k);
    FIELD(newton_tol); FIELD(enforce_default_root_y_mid_bc); FIELD(enable_gravity_inertia);
    FIELD(allow_displacement_clamp); FIELD(allow_large_displacement_linear_fallback); FIELD(load_source);
    FIELD(cfd_provenance); FIELD(body_accel_m_s2); FIELD(moment_ref_m); FIELD(fixed_node_indices);
    FIELD(prescribed_dofs); FIELD(nodal_forces_n); FIELD(plies); FIELD(tri_cp);
    if (x.integrate_single_solid_mass) FIELD(integrate_single_solid_mass);
    if (x.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
        d.field("hashin_matrix_compression_revision", 2);
    }
}

void append_science(ScientificDigest &d, const NonlinearFeaResult &x) {
    FIELD(computational_mesh_sha256); FIELD(valid); FIELD(converged); FIELD(linear_solve_converged);
    FIELD(model_within_applicability); FIELD(authoritative_result_accepted);
    FIELD(exploratory_unqualified_cfd_load); FIELD(used_synthetic_teaching_load);
    FIELD(fabricated_pressure_detected); FIELD(solver_name); FIELD(element_type_label);
    FIELD(material_model_label); FIELD(load_source_label); FIELD(boundary_condition_label);
    FIELD(constitutive_applicability_status); FIELD(n_elements); FIELD(n_nodes); FIELD(inverted_elements);
    FIELD(min_jacobian); FIELD(clamp_activations); FIELD(used_default_root_fixture); FIELD(nonfinite_detected);
    FIELD(termination_reason); FIELD(load_steps_completed); FIELD(newton_final_residual);
    FIELD(final_post_update_res_ratio); FIELD(max_disp_mm); FIELD(geometric_nonlinear_ratio);
    FIELD(peak_von_mises_mpa); FIELD(peak_eq_plastic_strain); FIELD(structural_fos_available);
    FIELD(structural_fos_status); FIELD(structural_fos); FIELD(fpf_observed); FIELD(lpf_observed);
    FIELD(fpf_status); FIELD(lpf_status); FIELD(fpf_load_factor); FIELD(lpf_ultimate_factor);
    FIELD(interlaminar_shear_available); FIELD(interlaminar_shear_status); FIELD(peak_interlaminar_tau_mpa);
    FIELD(peak_impact_accel_g); FIELD(peak_contact_force_n); FIELD(residual_dent_mm); FIELD(eff_ex_gpa);
    FIELD(eff_ey_gpa); FIELD(eff_gxy_gpa); FIELD(recoverable_elastic_energy_j); FIELD(plastic_dissipation_j);
    FIELD(thermal_strain_energy_j); FIELD(max_yield_consistency_err_mpa); FIELD(plastic_gauss_points_active);
    FIELD(rejected_newton_rollbacks); FIELD(equilibrium); FIELD(warnings); FIELD(nodal_disp_m);
    FIELD(elem_von_mises_mpa); FIELD(elem_stress_avg_pa); FIELD(elem_strain_avg); FIELD(elem_eq_plastic_strain);
    FIELD(ply_report); FIELD(ply_strain_source); FIELD(ply_local_stress_verified);
    FIELD(spatial_damage_field_available); FIELD(damage_field_status); FIELD(f12_assumed_hoffman);
    FIELD(global_worst_ply_hashin_fi); FIELD(tri_vm_mpa); FIELD(tri_plastic_strain); FIELD(tri_damage_fi);
}

void append_science(ScientificDigest &d, const ConformalCfdSolveResult &x) {
    FIELD(valid); FIELD(converged); FIELD(n_cells); FIELD(n_faces); FIELD(mass_flux_imbalance_pct); FIELD(cl);
    FIELD(cd); FIELD(peak_suction_cp); FIELD(max_vel_m_s); FIELD(cell_p_pa); FIELD(cell_vel_m_s); FIELD(tri_cp);
    FIELD(surface_cp_pressure_scale_pa);
}

void append_science(ScientificDigest &d, const UnstructuredCompRansConfig &x) {
    FIELD(mach_freestream); FIELD(static_pressure_pa); FIELD(static_temp_k); FIELD(alpha_deg); FIELD(beta_deg);
    FIELD(flow_from_pos_x); FIELD(turbulence_intensity); FIELD(bl_growth_rate); FIELD(max_iters);
    FIELD(implicit_block_jacobi); FIELD(linear_solver); FIELD(second_order_muscl); FIELD(use_wall_functions);
    FIELD(enable_reacting_species); FIELD(fuel_equivalence_ratio); FIELD(enable_mrf); FIELD(mrf_omega_rad_s);
    FIELD(mrf_radius_m); FIELD(mass_res_tol); FIELD(mom_res_tol); FIELD(energy_res_tol); FIELD(ref_area_m2);
    FIELD(chord_ref_m); FIELD(moment_ref_m); FIELD(thermal_bc); FIELD(wall_temperature_k);
    FIELD(wall_heat_flux_w_m2); FIELD(enable_srd_cut_cells); FIELD(redistribution_mode);
    FIELD(verify_interior_face_flux_balance); FIELD(dynamic_viscosity_override_pa_s);
    FIELD(inviscid_euler_only); FIELD(enable_positivity_floors); FIELD(unsteady_global_dt); FIELD(fixed_dt_s);
    FIELD(cfl_override); FIELD(checkpoint_every_iters);
    if (x.transient_sample_stride != 0) FIELD(transient_sample_stride);
}

void append_science(ScientificDigest &d, const RansTransientSample &x) {
    FIELD(step); FIELD(time_s); FIELD(pressure_pa); FIELD(density_kg_m3);
    FIELD(temperature_k); FIELD(mach); FIELD(velocity_m_s);
}

void append_science(ScientificDigest &d, const UnstructuredCompRansResult &x) {
    FIELD(valid); FIELD(converged); FIELD(used_muscl); FIELD(used_implicit); FIELD(used_wall_functions);
    FIELD(used_reacting_species); FIELD(used_lusgs); FIELD(used_mrf); FIELD(canceled_by_user);
    FIELD(nonfinite_detected); FIELD(clamp_activations); FIELD(mut_cap_activations);
    FIELD(srd_redistributed_cells); FIELD(clamp_counts); FIELD(iters_completed); FIELD(termination_reason);
    FIELD(mesh_type_label); FIELD(turbulence_model_label); FIELD(wall_treatment_label);
    FIELD(redistribution_method_label); FIELD(energy_convention_spec); FIELD(interior_face_flux_pair_max_err);
    FIELD(interior_face_conservation_verified); FIELD(redistribution_conservation_verified);
    FIELD(redistribution_abs_err); FIELD(correction_breakdown); FIELD(n_cells); FIELD(n_faces);
    FIELD(boundary_cut_cells); FIELD(wall_faces); FIELD(sharp_ridges_captured); FIELD(coeffs_available);
    FIELD(cl); FIELD(cd); FIELD(cy); FIELD(force_n); FIELD(moment_nm); FIELD(cm); FIELD(cl_tail_delta_5);
    FIELD(surface_cp_pressure_scale_pa);
    FIELD(cd_tail_delta_5); FIELD(max_local_mach); FIELD(peak_temp_k); FIELD(mean_cf);
    FIELD(wall_y_plus_available); FIELD(wall_y_plus_unclamped); FIELD(wall_y_plus_min); FIELD(wall_y_plus_mean);
    FIELD(wall_y_plus_max); FIELD(wall_y_plus_median); FIELD(wall_y_plus_p95); FIELD(min_wall_distance_m);
    FIELD(peak_fuel_mass_frac); FIELD(peak_product_mass_frac); FIELD(mass_residual); FIELD(momentum_residual);
    FIELD(energy_residual); FIELD(mass_residual_initial); FIELD(mom_residual_initial);
    FIELD(energy_residual_initial); FIELD(mass_residual_reduction); FIELD(mom_residual_reduction);
    FIELD(energy_residual_reduction); FIELD(mass_conservation_available);
    FIELD(momentum_conservation_available); FIELD(energy_conservation_available);
    FIELD(global_mass_imbalance_pct); FIELD(momentum_imbalance_xyz_pct); FIELD(momentum_imbalance_vec_pct);
    FIELD(energy_imbalance_pct); FIELD(delta_q_rho); FIELD(delta_q_mom); FIELD(delta_q_rhoE); FIELD(delta_q_k);
    FIELD(delta_q_omega); FIELD(delta_q_srd); FIELD(sim_time_s); FIELD(checkpoint_resumed);
    FIELD(cell_rho_kg_m3); FIELD(cell_p_pa); FIELD(cell_temp_k); FIELD(cell_mach); FIELD(cell_k);
    FIELD(cell_omega); FIELD(cell_mut_pa_s); FIELD(cell_vel_m_s); FIELD(tri_cp); FIELD(tri_cf);
    FIELD(tri_temp_k); FIELD(convergence_history);
    if (!x.transient_samples.empty()) FIELD(transient_samples);
}

void append_science(ScientificDigest &d, const ConformalFeaLoadConfig &x) {
    FIELD(fixed_face_ids); FIELD(loaded_face_ids); FIELD(prescribed_dofs); FIELD(nodal_forces_n);
    FIELD(total_force_n); FIELD(uniform_surface_pressure_pa); FIELD(uniform_pressure_all_boundary);
    FIELD(uniform_pressure_face_ids); FIELD(body_accel_m_s2); FIELD(density_kg_m3); FIELD(youngs_modulus_pa);
    FIELD(poisson_ratio); FIELD(yield_strength_mpa); FIELD(reference_temp_c); FIELD(thermal_delta_c);
    FIELD(thermal_expansion_per_k); FIELD(material_id); FIELD(enforce_material_temp_limits);
    FIELD(elem_density_kg_m3); FIELD(elem_youngs_modulus_pa); FIELD(moment_ref_m);
    FIELD(allow_default_cantilever_bc); FIELD(solver_rel_tol); FIELD(load_source); FIELD(cfd_provenance);
    FIELD(tri_verts); FIELD(tri_indices); FIELD(tri_cp); FIELD(tri_tractions_pa);
}

void append_science(ScientificDigest &d, const ArbitraryMeshFeaResult &x) {
    FIELD(valid); FIELD(converged); FIELD(n_nodes); FIELD(n_elements); FIELD(fixed_dofs);
    FIELD(active_gap_closed); FIELD(inverted_elements); FIELD(min_jacobian); FIELD(used_default_cantilever_bc);
    FIELD(nonfinite_detected); FIELD(termination_reason); FIELD(element_type_label);
    FIELD(material_model_label); FIELD(load_source_label); FIELD(boundary_condition_label);
    FIELD(creep_model_evaluated); FIELD(creep_within_small_strain_regime); FIELD(creep_applicability_status);
    FIELD(structural_fos_available); FIELD(structural_fos_status); FIELD(structural_fos);
    FIELD(model_within_applicability); FIELD(authoritative_result_accepted);
    FIELD(exploratory_unqualified_cfd_load); FIELD(warnings); FIELD(creep_strain_pct); FIELD(max_disp_mm);
    FIELD(peak_von_mises_mpa); FIELD(equilibrium); FIELD(nodal_disp_m); FIELD(elem_vm_mpa);
    FIELD(elem_gauss_vm_max_mpa); FIELD(quad_vm_mpa); FIELD(node_vm_mpa);
}

void append_science(ScientificDigest &d, const SurfaceIntegrityReport &x) {
    FIELD(valid); FIELD(closed); FIELD(consistent_orientation); FIELD(manifold); FIELD(has_degenerate_tris);
    FIELD(has_duplicate_tris); FIELD(has_nonmanifold_edges); FIELD(has_invalid_indices);
    FIELD(has_nonfinite_coords); FIELD(has_self_intersections); FIELD(inward_winding); FIELD(triangle_count);
    FIELD(vertex_count); FIELD(open_boundary_edges); FIELD(nonmanifold_edges); FIELD(orientation_mismatches);
    FIELD(degenerate_triangles); FIELD(duplicate_triangles); FIELD(self_intersections); FIELD(component_count);
    FIELD(closed_valid_components); FIELD(nested_cavity_count); FIELD(has_overlapping_components);
    FIELD(cad_surface_area_m2); FIELD(cad_solid_volume_m3); FIELD(per_component_signed_volume_sum_m3);
    FIELD(union_solid_volume_m3); FIELD(union_surface_area_m2); FIELD(union_approximation_method);
    FIELD(union_subdivision_n); FIELD(component_solid_ids); FIELD(component_volumes_m3); FIELD(detail);
}

void append_science(ScientificDigest &d, const UnstructuredCell &x) {
    FIELD(node_indices); FIELD(face_indices); FIELD(centroid_m); FIELD(volume_m3); FIELD(cell_type_vtk);
}

void append_science(ScientificDigest &d, const UnstructuredFace &x) {
    FIELD(node_indices); FIELD(owner); FIELD(neighbor); FIELD(patch); FIELD(centroid_m); FIELD(normal_area_m2);
    FIELD(area_m2);
}

void append_science(ScientificDigest &d, const RotorActuatorDisk &x) {
    FIELD(center_m); FIELD(axis); FIELD(radius_m); FIELD(thrust_n); FIELD(torque_nm);
}

void append_science(ScientificDigest &d, const ContinuityStageNorm &x) {
    FIELD(l1_1_s); FIELD(l2_1_s); FIELD(linf_1_s); FIELD(l1_norm); FIELD(l2_norm); FIELD(linf_norm);
}

void append_science(ScientificDigest &d, const ControlVolumeForceReport &x) {
    FIELD(status); FIELD(status_reason); FIELD(surface_closed); FIELD(body_fully_enclosed);
    FIELD(intersects_solid); FIELD(source_region_consistent); FIELD(has_discrete_fluxes); FIELD(box);
    FIELD(bounds_min_m); FIELD(bounds_max_m); FIELD(surface_closure_vector_m2); FIELD(total_surface_area_m2);
    FIELD(mass_flux_net_phys_kg_s); FIELD(mass_flux_in_phys_kg_s); FIELD(mass_flux_net_disc_kg_s);
    FIELD(mass_flux_in_disc_kg_s); FIELD(phys_convective_flux_n); FIELD(phys_pressure_force_n);
    FIELD(phys_viscous_traction_n); FIELD(included_body_force_n); FIELD(phys_cv_force_n); FIELD(phys_cv_drag_n);
    FIELD(phys_cv_cd); FIELD(disc_convective_flux_n); FIELD(disc_pressure_force_n);
    FIELD(disc_viscous_traction_n); FIELD(disc_cv_force_n); FIELD(disc_cv_drag_n); FIELD(disc_cv_cd);
    FIELD(face_viscous_traction_n); FIELD(delta_f_phys_n); FIELD(delta_f_disc_n); FIELD(eps_f_phys_n);
    FIELD(eps_f_disc_n); FIELD(eps_f_star_phys); FIELD(eps_f_star_disc); FIELD(rel_drag_diff_phys_pct);
    FIELD(rel_drag_diff_disc_pct); FIELD(coeff_diff_status); FIELD(rel_drag_diff_status);
}

void append_science(ScientificDigest &d, const ViscousClampCounts &x) {
    FIELD(velocity); FIELD(pressure); FIELD(density); FIELD(turbulence_k); FIELD(turbulence_omega);
    FIELD(eddy_viscosity); FIELD(temperature); FIELD(outlet_scale);
}

void append_science(ScientificDigest &d, const ViscousIterDiag &x) {
    FIELD(iter); FIELD(continuity_residual); FIELD(momentum_residual); FIELD(raw_mass_imbalance_pct);
    FIELD(corrected_mass_imbalance_pct); FIELD(outlet_m_scale); FIELD(cl_est); FIELD(cd_est);
}

void append_science(ScientificDigest &d, const ViscousSliceCell &x) {
    FIELD(center_m); FIELD(vel_m_s); FIELD(cp); FIELD(mach); FIELD(temp_k); FIELD(mut_ratio);
    FIELD(q_criterion); FIELD(solid);
}

void append_science(ScientificDigest &d, const SolidRegionMaterialSpec &x) {
    FIELD(solid_id); FIELD(material_id); FIELD(density_kg_m3); FIELD(youngs_modulus_pa);
    FIELD(thermal_expansion_per_k); FIELD(thermal_delta_c); FIELD(participate_structural);
}

void append_science(ScientificDigest &d, const CfdLoadProvenance &x) {
    FIELD(source_geometry_id); FIELD(source_design_rev_hash); FIELD(expected_design_rev_hash);
    FIELD(solver_name); FIELD(pressure_convention); FIELD(dynamic_pressure_pa); FIELD(reference_pressure_pa);
    FIELD(reference_area_m2); FIELD(cfd_total_force_n); FIELD(cfd_total_moment_nm); FIELD(cfd_converged);
    FIELD(cfd_qualified); FIELD(qualification_note);
}

void append_science(ScientificDigest &d, const StructuralPrescribedDof &x) {
    FIELD(node); FIELD(comp); FIELD(value_m);
}

void append_science(ScientificDigest &d, const CompositePlySpec &x) {
    FIELD(material); FIELD(angle_deg); FIELD(thickness_mm);
}

void append_science(ScientificDigest &d, const StructuralEquilibriumReport &x) {
    FIELD(linear_system_symmetric); FIELD(linear_solve_converged); FIELD(linear_solve_tol);
    FIELD(linear_relative_residual); FIELD(free_dof_residual_l2); FIELD(free_dof_rhs_l2);
    FIELD(free_dof_rel_residual); FIELD(connected_components); FIELD(rigid_body_constrained_modes);
    FIELD(rigid_body_min_gram_eig); FIELD(structural_mass_kg); FIELD(center_of_mass_m);
    FIELD(applied_force_total_n); FIELD(applied_moment_total_nm); FIELD(reaction_force_total_n);
    FIELD(reaction_moment_total_nm); FIELD(force_balance_discrepancy_n); FIELD(moment_balance_discrepancy_nm);
    FIELD(source_load_force_n); FIELD(source_load_moment_nm); FIELD(load_transfer_force_err_n);
    FIELD(load_transfer_moment_err_nm); FIELD(strain_energy_global_j); FIELD(strain_energy_element_j);
    FIELD(external_work_j); FIELD(energy_assembly_discrepancy_j); FIELD(energy_equilibrium_discrepancy_j);
    FIELD(energy_conservation_verified); FIELD(peak_vm_gauss_mpa); FIELD(peak_vm_elem_avg_mpa);
    FIELD(peak_vm_nodal_extrap_mpa); FIELD(equilibrium_verified); FIELD(expected_assembly_mass_kg);
    FIELD(mass_discrepancy_ratio); FIELD(mass_consistency_verified); FIELD(gross_mass_band_passed);
    FIELD(tight_mesh_mass_verified); FIELD(geometry_solid_volume_m3); FIELD(mesh_integrated_volume_m3);
    FIELD(geometry_solid_mass_kg); FIELD(mesh_integrated_mass_kg); FIELD(participating_structural_mass_kg);
    FIELD(complete_assembly_mass_kg); FIELD(lumped_nonstructural_mass_kg); FIELD(mass_reference_source);
    FIELD(mass_consistency_status); FIELD(unmapped_solid_ids_count); FIELD(all_regions_mapped);
    FIELD(element_region_ids); FIELD(region_masses_kg);
}

void append_science(ScientificDigest &d, const PlyFailureSummary &x) {
    FIELD(ply_index); FIELD(material); FIELD(angle_deg); FIELD(sigma1_mpa); FIELD(sigma2_mpa); FIELD(tau12_mpa);
    FIELD(tsai_wu_fi); FIELD(hashin_fi); FIELD(damage_fiber); FIELD(damage_matrix); FIELD(controlling_mode);
}

void append_science(ScientificDigest &d, const RansClampCounts &x) {
    FIELD(input); FIELD(rho); FIELD(mom); FIELD(rhoE); FIELD(k); FIELD(omega); FIELD(muscl_limiter);
}

void append_science(ScientificDigest &d, const RansCorrectionBreakdown &x) {
    FIELD(rho); FIELD(rhoE); FIELD(k); FIELD(omega); FIELD(muscl_limiter); FIELD(mut_cap);
    FIELD(cons_to_prim_floor);
}

void append_science(ScientificDigest &d, const LiveRansProgress &x) {
    FIELD(iter); FIELD(log10_mass_res); FIELD(log10_mom_res); FIELD(log10_energy_res); FIELD(raw_mass_res);
    FIELD(raw_mom_res); FIELD(raw_energy_res); FIELD(cl); FIELD(cd);
}

void append_science(ScientificDigest &d, const ControlVolumeBox &x) {
    FIELD(i0); FIELD(i1); FIELD(j0); FIELD(j1); FIELD(k0); FIELD(k1);
}

void append_science(ScientificDigest &d, const VariableCorrectionStats &x) {
    FIELD(count); FIELD(affected_cells); FIELD(signed_net); FIELD(abs_sum); FIELD(max_local); FIELD(first_iter);
    FIELD(last_iter); FIELD(max_loc_m);
}

#undef FIELD
} // namespace lab
