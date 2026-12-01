#include "engineering_suites_ui.hpp"
#include "worker_ipc.hpp"

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <sstream>

namespace aerolab {
namespace {

void draw_bode_and_carpet_chart(const char *title, const std::vector<double> &xs,
                                const std::vector<double> &y1, const std::vector<double> &y2,
                                const char *legend, double marker_x, double marker_y,
                                bool show_marker) {
    ImGui::TextDisabled("%s (%s)", title, legend);
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 sz(std::max(220.0f, avail.x), 125.0f);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, IM_COL32(248, 250, 253, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(198, 208, 222, 255), 4.0f);

    if (xs.size() >= 2 && y1.size() == xs.size()) {
        double xmin = xs.front(), xmax = xs.back();
        double ymin = 1e9, ymax = -1e9;
        for (double v : y1) { ymin = std::min(ymin, v); ymax = std::max(ymax, v); }
        for (double v : y2) { ymin = std::min(ymin, v); ymax = std::max(ymax, v); }
        if (show_marker) { ymin = std::min(ymin, marker_y); ymax = std::max(ymax, marker_y); }
        if (ymax - ymin < 1e-4) ymax = ymin + 1.0;
        if (xmax - xmin < 1e-4) xmax = xmin + 1.0;

        const float pad = 12.0f;
        const float gx0 = p0.x + pad, gx1 = p1.x - pad;
        const float gy0 = p0.y + pad, gy1 = p1.y - pad;
        auto map_pt = [&](double x, double y) -> ImVec2 {
            const float u = static_cast<float>((x - xmin) / (xmax - xmin));
            const float v = static_cast<float>((y - ymin) / (ymax - ymin));
            return ImVec2(gx0 + u * (gx1 - gx0), gy1 - v * (gy1 - gy0));
        };
        for (std::size_t i = 0; i + 1 < xs.size(); ++i) {
            dl->AddLine(map_pt(xs[i], y1[i]), map_pt(xs[i + 1], y1[i + 1]), IM_COL32(37, 99, 235, 255), 2.0f);
            if (y2.size() == xs.size()) {
                dl->AddLine(map_pt(xs[i], y2[i]), map_pt(xs[i + 1], y2[i + 1]), IM_COL32(220, 38, 38, 255), 1.8f);
            }
        }
        if (show_marker) {
            const ImVec2 mp = map_pt(marker_x, marker_y);
            dl->AddCircleFilled(mp, 4.5f, IM_COL32(16, 185, 129, 255));
            dl->AddCircle(mp, 7.0f, IM_COL32(6, 95, 70, 255), 12, 1.5f);
        }
    }
    ImGui::Dummy(sz);
}

} // namespace

void draw_engineering_suites_window(
    AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &push_undo,
    const std::function<void()> &rebuild_geometry) {
    if (!params.show_engineering_suites) {
        return;
    }
    ImGui::SetNextWindowSize(ImVec2(560.0f, 520.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Full-Spectrum Engineering Suites (Controls, Stealth, Subsystems, CAM)", &params.show_engineering_suites)) {
        ImGui::End();
        return;
    }
    bool changed = false;
    if (ImGui::BeginTabBar("EngSuitesTabs")) {
        if (ImGui::BeginTabItem("Dynamics & LQR/Bode")) {
            const auto &c = evidence.ext_controls;
            ImGui::Text("6-DoF Linearized Modes: %s", c.modes_stable ? "STABLE" : "MARGINAL/UNSTABLE");
            ImGui::Text("Short-Period: wn=%.2f rad/s, zeta=%.3f | Phugoid: wn=%.3f, zeta=%.3f",
                        c.short_period_wn_rad_s, c.short_period_zeta, c.phugoid_wn_rad_s, c.phugoid_zeta);
            ImGui::Text("Dutch Roll: wn=%.2f rad/s, zeta=%.3f | Roll tau=%.3fs | Spiral=%.4f",
                        c.dutch_roll_wn_rad_s, c.dutch_roll_zeta, c.roll_tau_s, c.spiral_pole_1_s);
            ImGui::Separator();
            ImGui::Text("CARE LQR Pitch Gains: K_theta = %.3f | K_q = %.3f", c.lqr_k_theta, c.lqr_k_q);
            ImGui::Text("Bode Margins: GM = %.1f dB | PM = %.1f deg (%s)",
                        c.bode_gain_margin_db, c.bode_phase_margin_deg, c.control_margins_ok ? "OK" : "TIGHT");
            ImGui::Text("Avionics Buses: ARINC 429 = %.1f%% | MIL-STD-1553B = %.1f%%",
                        c.arinc429_bus_util_pct, c.mil1553_bus_util_pct);
            ImGui::Text("MIL-F-8785C Level %d | TECS BW=%.2f Hz | L1=%.1f m | ES-EKF15=%.2f m",
                        c.flying_qualities_level, c.tecs_crossover_hz, c.l1_lookahead_m, c.ekf15_pos_std_m);
            if (ImGui::Button("Solve 6-DoF Trim & LQR") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"airspeed_m_s\": " << std::max(8.0f, params.airspeed_m_s) << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << "\n}";
                export_banner = ipc->launch_python_command("gnc-trim-lqr", js.str())
                                    ? "6-DoF Nonlinear Trim + 12-State MIMO CARE LQR queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run TECS+L1+Dryden GNC") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"target_airspeed_m_s\": " << std::max(10.0f, params.airspeed_m_s) << ",\n"
                   << "  \"target_altitude_m\": " << std::max(25.0f, params.altitude_asl_m + 20.0f) << "\n}";
                export_banner = ipc->launch_python_command("gnc-tecs-l1-sim", js.str())
                                    ? "Closed-Loop 6-DoF TECS + L1 + Dryden Turbulence GNC queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run 15-State EKF + MAVLink HIL") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"firmware_kind\": \"px4\",\n"
                   << "  \"target_airspeed_m_s\": " << std::max(10.0f, params.airspeed_m_s) << ",\n"
                   << "  \"duration_s\": 3.0\n}";
                export_banner = ipc->launch_python_command("gnc-hil-cosim", js.str())
                                    ? "15-State ES-EKF + Closed-Loop MAVLink v2 HIL Co-Sim queued"
                                    : ipc->snapshot_status().summary_line;
            }
            draw_bode_and_carpet_chart("Open-Loop Pitch Bode (Mag dB [Blue] & Phase/10 [Red])",
                                       c.bode_freq_rad_s, c.bode_mag_db, c.bode_phase_deg, "freq 0.4..500 rad/s", 0, 0, false);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Carpet, RANS & V-n")) {
            if (ImGui::Checkbox("Vortex Generators (+Stall Margin)", &params.vortex_generators)) {
                push_undo();
                changed = true;
            }
            const auto &a = evidence.ext_aero;
            ImGui::Text("Zhukovsky Conformal CL=%.3f | Area-Rule Wave Mult=%.3fx | CD_wave=%.4f",
                        a.zhukovsky_cl, a.area_rule_wave_mult, a.sears_haack_cd_wave);
            ImGui::Text("2D RANS FVM: CL=%.3f | CD=%.4f | Cf=%.5f | Sep x/c=%.2f | Res=%.2e",
                        a.rans_cl, a.rans_cd, a.rans_cf_skin, a.rans_sep_xc, a.rans_residual_l2);
            const auto &sz = evidence.ext_sizing;
            ImGui::Separator();
            ImGui::Text("Design Point: W/S=%.1f N/m2 (Max Stall %.1f) | T/W=%.2f (MinReq %.2f) -> %s",
                        sz.design_wing_loading_n_m2, sz.ws_max_stall_n_m2, sz.design_tw, sz.min_tw_at_design_ws,
                        sz.sizing_point_feasible ? "FEASIBLE" : "UNDERSIZED");
            ImGui::Text("MTOW Closure: %.2f kg (OEW %.2f, Energy %.2f) | L/D=%.1f | y+1 Cell=%.4f mm (%s)",
                        sz.converged_mtow_kg, sz.empty_weight_kg, sz.energy_or_fuel_kg,
                        sz.cruise_ld, sz.y_plus_1_cell_mm, sz.sizing_converged ? "CONVERGED" : "OPEN");
            if (ImGui::Button("Run 3D VLM + Trim/SM") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << "\n}";
                export_banner = ipc->launch_python_command("aero-vlm-trim", js.str())
                                    ? "Prandtl-Glauert 3D VLM + Trim/Neutral Point queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Iterative MTOW Sizing") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"cruise_speed_m_s\": " << std::max(8.0f, params.airspeed_m_s) << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << "\n}";
                export_banner = ipc->launch_python_command("conceptual-sizing", js.str())
                                    ? "Iterative MTOW & Mission Sizing queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run 2D Riemann CFD + OpenFOAM/SU2") && ipc != nullptr) {
                const auto cfd_dir = ipc->tmp_dir() / "cfd_cases";
                std::ostringstream js;
                js << "{\n  \"mach\": " << std::max(0.08, evidence.mach) << ",\n"
                   << "  \"chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
                   << "  \"airspeed_m_s\": " << std::max(5.0f, params.airspeed_m_s) << ",\n"
                   << "  \"export_dir\": \"" << cfd_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("high-fidelity-cfd", js.str())
                                    ? ("2D Riemann CFD + OpenFOAM/SU2 queued -> " + cfd_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            draw_bode_and_carpet_chart("Constraint Carpet (T/W Cruise [Blue] & Turn [Red], Green=Design)",
                                       sz.sweep_ws_n_m2, sz.tw_cruise_curve, sz.tw_turn_curve, "W/S N/m2",
                                       sz.design_wing_loading_n_m2, sz.design_tw, true);
            const auto &m = evidence.ext_mfg;
            ImGui::Text("V-n Envelope: Va=%.1f m/s | Gust Peak=%.2fg | Autoclave DOC=%.1f%% (Void %.2f%%)",
                        m.maneuver_corner_va_m_s, m.gust_peak_load_g, m.resin_degree_of_cure * 100.0, m.void_fraction_pct);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Flutter, Fracture & MRO")) {
            if (ImGui::SliderFloat("Initial Crack (mm)", &params.initial_crack_mm, 0.2f, 8.0f, "%.2f")) {
                changed = true;
            }
            const auto &f = evidence.ext_flutter;
            ImGui::Text("2-DoF Flutter Vf = %.1f m/s | Divergence Vd = %.1f m/s | Margin=%.2fx (%s)",
                        f.flutter_speed_m_s, f.divergence_speed_m_s, f.flutter_margin, f.flutter_safe ? "SAFE" : "FLUTTER RISK");
            ImGui::Text("Paris Law Fracture: Kc Critical=%.1f mm | Cycles=%.0f | NDI Every=%.0f cyc (%s)",
                        f.critical_crack_mm, f.cycles_to_critical, f.ndi_interval_cycles, f.fracture_safe ? "OK" : "FAIL");
            ImGui::Text("Thin-Wall Bredt Shear Flow=%.0f N/m | Diag Tension k=%.2f", f.shear_flow_n_m, f.diagonal_tension_k);
            ImGui::Text("WingBox Modes: f1=%.1f Hz | f_tors=%.1f Hz | Buckling LF=%.2fx (%s)",
                        f.first_bending_hz, f.first_torsion_hz, f.buckling_load_factor,
                        f.buckling_safe ? "STABLE" : "BUCKLE RISK");
            ImGui::Text("2-Way Aeroelastic FSI: Lift Ratio=%.3fx | Aileron Eff=%.1f%%",
                        f.aeroelastic_lift_ratio, f.aileron_effectiveness * 100.0);
            if (ImGui::Button("Run Wing-Box FEM") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << "\n}";
                export_banner = ipc->launch_python_command("wingbox-fea", js.str())
                                    ? "Timoshenko + Bredt Wing-Box FEM queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Modal/Buckling/p-k Flutter") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"airspeed_m_s\": " << std::max(5.0f, params.airspeed_m_s) << "\n}";
                export_banner = ipc->launch_python_command("modal-buckling-flutter", js.str())
                                    ? "SOL 103 Modal / SOL 105 Buckling / SOL 145 p-k Flutter queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run Two-Way FSI + NASTRAN/CalculiX") && ipc != nullptr) {
                const auto fsi_dir = ipc->tmp_dir() / "wingbox_decks";
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"airspeed_m_s\": " << std::max(5.0f, params.airspeed_m_s) << ",\n"
                   << "  \"alpha_deg\": " << params.alpha_deg << ",\n"
                   << "  \"export_dir\": \"" << fsi_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("two-way-fsi", js.str())
                                    ? ("Two-Way Static FSI + NASTRAN .bdf / CalculiX S4 queued -> " + fsi_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::Separator();
            const auto &mro = evidence.ext_mro;
            ImGui::Text("System MTBF=%.0f hr | LRU MTTR=%.0f min | Galvanic Risk=%s | Recycle=%.0f%%",
                        mro.system_mtbf_hours, mro.mttr_minutes, mro.galvanic_corrosion_risk ? "HIGH" : "LOW", mro.recyclability_pct);
            ImGui::Text("Propulsion Cycles: Surge Margin=%.1f%% (%s) | Scramjet Isp=%.0fs | PDE eta=%.1f%%",
                        evidence.ext_cycles.compressor_surge_margin_pct,
                        evidence.ext_cycles.surge_safe ? "SAFE" : "SURGE",
                        evidence.ext_cycles.scramjet_isp_s,
                        evidence.ext_cycles.pde_humphrey_eta * 100.0);
            ImGui::Separator();
            const char *alt_modes[] = {"Standard / Toroidal Prop", "Ion Wind (EHD) Thruster", "Cyclorotor Drum"};
            changed |= ImGui::Combo("Alternative Propulsion", &params.alt_prop_mode, alt_modes, 3);
            if (params.alt_prop_mode == 0) {
                changed |= ImGui::Checkbox("Toroidal Tip-Loop Blade (Neuronautics)", &params.toroidal_prop_enabled);
            } else if (params.alt_prop_mode == 1) {
                changed |= ImGui::SliderFloat("EHD Voltage (kV)", &params.ehd_voltage_kv, 10.0f, 80.0f, "%.1f");
                changed |= ImGui::SliderFloat("EHD Gap (mm)", &params.ehd_gap_mm, 8.0f, 60.0f, "%.1f");
            } else {
                changed |= ImGui::SliderFloat("Cyclorotor RPM", &params.cyclorotor_rpm, 400.0f, 3600.0f, "%.0f");
            }
            const auto &ap = evidence.ext_alt_prop;
            ImGui::Text("Alt Prop: Thrust=%.2f N | Power=%.0f W | dSPL=%.1f dBA | Hover=%s",
                        ap.thrust_n, ap.power_w, ap.acoustic_delta_dba,
                        ap.hover_feasible ? (ap.breakdown_safe ? "FEASIBLE" : "SPARKOVER") : "LOW T/W");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Subsystems, Stealth & EMC")) {
            changed |= ImGui::SliderFloat("Hyd Pressure (bar)", &params.hyd_pressure_bar, 100.0f, 350.0f, "%.0f");
            changed |= ImGui::Checkbox("Stealth RAM Coating", &params.use_stealth_ram);
            if (params.use_stealth_ram) {
                changed |= ImGui::SliderFloat("RAM Thickness (mm)", &params.ram_thickness_mm, 0.2f, 5.0f, "%.2f");
            }
            changed |= ImGui::SliderFloat("Lightning Zone 1A (kA)", &params.lightning_ka, 30.0f, 220.0f, "%.0f");
            const auto &sub = evidence.ext_subsystems;
            ImGui::Text("Hyd Actuator Margin=%.2fx | Pump=%.2f kW | ECS Cool Margin=%.1f kW",
                        sub.actuator_margin, sub.hyd_pump_power_kw, sub.ecs_cooling_margin_kw);
            ImGui::Text("Oleo Landing=%.2fg | Brake Energy=%.2f MJ | Stop Dist=%.1f m | OBIGGS=%s",
                        sub.oleo_load_factor_g, sub.brake_energy_mj, sub.landing_stop_dist_m,
                        sub.obiggs_inert_ok ? "INERT OK" : "EXPLOSIVE RISK");
            const auto &sig = evidence.ext_signatures;
            ImGui::Separator();
            ImGui::Text("RCS=%.5f m2 (%.1f dBsm) | IR=%.1f W/sr | RWR=%.1f km | BurnThrough=%.2f km",
                        sig.rcs_m2, sig.rcs_dbsm, sig.ir_intensity_w_sr, sig.rwr_detect_km, sig.burn_through_km);
            ImGui::Text("SAE ARP5412 Lightning Foil dT=%.1f C | HIRF Induced=%.2f V (%s)",
                        sig.lightning_temp_rise_c, sig.hirf_induced_v, sig.lightning_emc_ok ? "EMC/LIGHTNING OK" : "FAIL");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Orbital, Safety & CAM")) {
            changed |= ImGui::SliderFloat("Orbit Target Alt (km)", &params.orbit_target_alt_km, 250.0f, 40000.0f, "%.0f");
            changed |= ImGui::SliderInt("Redundant FCC Channels", &params.redundant_fcc_channels, 1, 4);
            const auto &o = evidence.ext_orbital;
            ImGui::Text("Hohmann Total dV=%.0f m/s (%.1f hr) | Bi-Elliptic=%.0f m/s | J2 RAAN=%.2f deg/d",
                        o.hohmann_total_dv_m_s, o.hohmann_time_hr, o.bielliptic_total_dv_m_s, o.j2_raan_drift_deg_day);
            ImGui::Text("RW Saturation=%.1f hr (%s) | Rad Dose=%.2f krad (%s)",
                        o.rw_saturation_hours, o.attitude_ok ? "OK" : "SATURATES",
                        o.radiation_dose_krad, o.radiation_ok ? "OK" : "FAIL");
            ImGui::Separator();
            const auto &sz = evidence.ext_sizing;
            ImGui::Text("ARP4761 FTA Catastrophic=%.2e/hr (%s <=1e-9) | FMEA RPN=%d",
                        sz.fta_catastrophic_prob_hr, sz.arp4761_1e9_ok ? "PASS" : "FAIL", sz.fmea_rpn);
            ImGui::Text("TMR/QMR Fault Voter Isolation: %s (Voted=%.2f) | WCET Margin=%.1f%%",
                        evidence.ext_mro.faulted_channel_isolated ? "ISOLATED" : "NOT ISOLATED",
                        evidence.ext_mro.voted_output, evidence.ext_mro.wcet_margin_pct);
            ImGui::Text("Zero-Zero Ejection Tail Clearance: %s | CNC Scallop Ra=%.2f um",
                        evidence.ext_mro.ejection_tail_clear ? "CLEAR" : "STRIKE RISK",
                        evidence.ext_mfg.cnc_scallop_ra_um);
            ImGui::Text("CLT Quasi-Iso Ex=%.1f GPa | Tsai-Wu FI=%.4f (RF=%.2fx) | Sym=%s",
                        evidence.ext_mfg.laminate_ex_gpa, evidence.ext_mfg.laminate_tsai_wu_fi,
                        evidence.ext_mfg.laminate_fpf_rf, evidence.ext_mfg.laminate_symmetric ? "YES" : "NO");
            ImGui::Text("CAM MRR=%.2f cm3/min | Defl=%.1f um | DFM=%s",
                        evidence.ext_mfg.cnc_mrr_cm3_min, evidence.ext_mfg.cnc_tool_deflection_um,
                        evidence.ext_mfg.dfm_ok ? "PASS" : "TRAP/WARN");
            ImGui::Text("PDM/PLM Release Gate=%s | Offline Win/Linux Parity=%s | Physical Signoff=%s",
                        evidence.ext_mro.plm_release_gate_ok ? "READY" : "LOCKED",
                        evidence.ext_mro.offline_release_parity_ok ? "VERIFIED" : "PENDING",
                        evidence.ext_mro.physical_acceptance_ready ? "SIGNED" : "AWAITING_PHYSICAL_DATA");
            ImGui::TextDisabled("Certification Lock: DESIGN_ASSESSMENT_ONLY (Not FAA/DGCA/EASA Approved)");
            if (ImGui::Button("Export 3-Axis CNC G-Code (.nc)") && ipc != nullptr) {
                const auto out_nc = ipc->tmp_dir() / "cam_wing_rib.nc";
                std::ostringstream js;
                js << "{\n  \"part_name\": \"" << params.project_name << "\",\n"
                   << "  \"span_mm\": " << (params.wingspan_m * 1000.0f) << ",\n"
                   << "  \"chord_mm\": " << (params.root_chord_m * 1000.0f) << ",\n"
                   << "  \"stepover_mm\": 8.0,\n"
                   << "  \"cut_depth_mm\": 4.0,\n"
                   << "  \"output_path\": \"" << out_nc.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("export-gcode", js.str())
                                    ? ("CAM G-Code queued -> " + out_nc.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Adaptive Helical + DFM (.nc)") && ipc != nullptr) {
                const auto out_nc = ipc->tmp_dir() / "cam_adaptive_5ax.nc";
                std::ostringstream js;
                js << "{\n  \"part_name\": \"" << params.project_name << "\",\n"
                   << "  \"strategy\": \"adaptive_pocket_3axis\",\n"
                   << "  \"stock_material\": \"AL_6061_T6\",\n"
                   << "  \"span_mm\": " << (params.wingspan_m * 100.0f) << ",\n"
                   << "  \"chord_mm\": " << (params.root_chord_m * 500.0f) << ",\n"
                   << "  \"cut_depth_mm\": 6.0,\n"
                   << "  \"output_path\": \"" << out_nc.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("cam-toolpath", js.str())
                                    ? ("Adaptive Helical + DFM CAM queued -> " + out_nc.string())
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Evaluate CLT Layup & Export Ply DXF Kit") && ipc != nullptr) {
                const auto ply_dir = ipc->tmp_dir() / "ply_flat_kit";
                std::ostringstream js;
                js << "{\n  \"span_m\": " << params.wingspan_m * 0.5f << ",\n"
                   << "  \"chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"Nx_n_m\": 45000.0,\n"
                   << "  \"export_dir\": \"" << ply_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("composites-layup", js.str())
                                    ? ("CLT + Nested Ply DXF queued -> " + ply_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run PDM/PLM Vault & ECO Rollup") && ipc != nullptr) {
                const auto vault_dir = ipc->tmp_dir() / "plm_vault";
                std::ostringstream js;
                js << "{\n  \"name\": \"" << params.project_name << "\",\n"
                   << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << ",\n"
                   << "  \"vault_dir\": \"" << vault_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("plm-vault-eco", js.str())
                                    ? ("PDM/PLM ECO & BOM Rollup queued -> " + vault_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Seal Physical V&V Dossier") && ipc != nullptr) {
                const auto vv_dir = ipc->tmp_dir() / "physical_vv";
                std::ostringstream js;
                js << "{\n  \"channel\": \"airspeed_m_s\",\n"
                   << "  \"dataset_kind\": \"reported_physical_measurements\",\n"
                   << "  \"partition_role\": \"holdout\",\n"
                   << "  \"out_dir\": \"" << vv_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("physical-vv-dossier", js.str())
                                    ? ("NASA-STD-7009 V&V Dossier queued -> " + vv_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Invention & X-65 AFC")) {
            changed |= ImGui::Checkbox("Enable DARPA X-65 Fluidic Active Flow Control", &params.afc_enabled);
            changed |= ImGui::SliderInt("AFC Bleed Slots", &params.afc_slots, 2, 28);
            changed |= ImGui::SliderFloat("Compressor Bleed Flow (%)", &params.afc_bleed_pct, 0.0f, 12.0f, "%.1f%%");
            changed |= ImGui::Checkbox("Lock Mechanical Backup Flaps (Flapless)", &params.afc_backup_flaps_locked);
            const char *inv_presets[] = {"X-65 Fluidic Sweeping-Jet Wing", "Hybrid Quad-Tilt + Fluidic Tail"};
            changed |= ImGui::Combo("Invention Archetype", &params.inventor_preset_idx, inv_presets, 2);

            const auto &ax = evidence.ext_afc_inventor;
            ImGui::Separator();
            ImGui::Text("Slot Momentum C_mu = %.5f | dCL_AFC = %.3f | Pitch Cm = %.3f | Roll Cl = %.3f",
                        ax.c_mu, ax.delta_cl_afc, ax.pitch_authority_cm, ax.roll_authority_cl);
            ImGui::Text("Bleed Thrust Loss = %.1f%% | Flapless RCS Delta = %.1f dBsm | 6-DoF Rank = %d (%s)",
                        ax.thrust_penalty_pct, ax.flapless_rcs_delta_dbsm, ax.control_rank_6dof,
                        ax.afc_authority_ok ? "AUTHORITY OK" : "ENABLE BLEED OR FLAPS");
            if (ImGui::Button("Run X-65 Fluidic AFC Study") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"airspeed_m_s\": " << std::max(15.0f, params.airspeed_m_s) << ",\n"
                   << "  \"n_slots\": " << params.afc_slots << ",\n"
                   << "  \"sweep_deg\": " << params.sweep_deg << ",\n"
                   << "  \"backup_flaps_locked\": " << (params.afc_backup_flaps_locked ? "true" : "false") << "\n}";
                export_banner = ipc->launch_python_command("afc-x65-solve", js.str())
                                    ? "DARPA X-65 Fluidic Active Flow Control study queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Synthesize & Fly Invention") && ipc != nullptr) {
                const char *p_key = (params.inventor_preset_idx == 0) ? "x65_flapless_crane" : "hybrid_quad_afc_vtol";
                std::ostringstream js;
                js << "{\n  \"preset\": \"" << p_key << "\",\n"
                   << "  \"duration_s\": 2.0\n}";
                export_banner = ipc->launch_python_command("invent-vehicle-sim", js.str())
                                    ? "Universal 6-DoF Invention Control Allocator + Flight test queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Unfold Sheet-Metal Flat Pattern (.dxf)") && ipc != nullptr) {
                const auto dxf_p = ipc->tmp_dir() / "sheet_flat_blank.dxf";
                std::ostringstream js;
                js << "{\n  \"k_factor\": 0.44,\n"
                   << "  \"bend_angle_deg\": 90.0,\n"
                   << "  \"thickness_m\": 0.0015,\n"
                   << "  \"output_dxf\": \"" << dxf_p.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("sheet-flat-pattern", js.str())
                                    ? ("K-Factor Sheet Flat Pattern DXF queued -> " + dxf_p.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    if (changed) {
        rebuild_geometry();
    }
    ImGui::End();
}

void draw_pfd_hud_overlay(
    const AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    float vp_x,
    float vp_y,
    float vp_w,
    float vp_h) {
    if (!params.show_pfd_hud || vp_w < 220.0f || vp_h < 180.0f) {
        return;
    }
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImU32 hud_green = IM_COL32(22, 163, 74, 220);
    const ImU32 hud_warn = IM_COL32(220, 38, 38, 240);
    const float cx = vp_x + 0.5f * vp_w;
    const float cy = vp_y + 0.5f * vp_h;
    const float pitch_px = params.alpha_deg * 3.0f;
    const float bank_rad = params.rc_roll * 0.45f;
    const float c = std::cos(bank_rad), s = std::sin(bank_rad);

    // Horizon & Pitch Ladder
    auto rot_pt = [&](float lx, float ly) -> ImVec2 {
        return ImVec2(cx + lx * c - ly * s, cy + pitch_px + lx * s + ly * c);
    };
    dl->AddLine(rot_pt(-90.0f, 0.0f), rot_pt(-22.0f, 0.0f), hud_green, 2.0f);
    dl->AddLine(rot_pt(22.0f, 0.0f), rot_pt(90.0f, 0.0f), hud_green, 2.0f);
    dl->AddLine(rot_pt(-45.0f, -30.0f), rot_pt(-18.0f, -30.0f), hud_green, 1.4f);
    dl->AddLine(rot_pt(18.0f, -30.0f), rot_pt(45.0f, -30.0f), hud_green, 1.4f);
    // Waterline boresight W
    dl->AddLine(ImVec2(cx - 14.0f, cy), ImVec2(cx - 5.0f, cy), hud_green, 2.0f);
    dl->AddLine(ImVec2(cx + 5.0f, cy), ImVec2(cx + 14.0f, cy), hud_green, 2.0f);
    dl->AddCircle(ImVec2(cx, cy), 4.0f, hud_green, 12, 1.6f);

    // Airspeed & Altitude HUD Tapes
    char buf[96];
    std::snprintf(buf, sizeof(buf), "IAS %.1f m/s\nM %.2f", params.airspeed_m_s, evidence.mach);
    dl->AddRect(ImVec2(vp_x + 14.0f, cy - 26.0f), ImVec2(vp_x + 112.0f, cy + 26.0f), hud_green, 3.0f);
    dl->AddText(ImVec2(vp_x + 20.0f, cy - 18.0f), hud_green, buf);

    std::snprintf(buf, sizeof(buf), "ALT %.0f m\nRCS %.1fdB", params.altitude_asl_m, evidence.ext_signatures.rcs_dbsm);
    dl->AddRect(ImVec2(vp_x + vp_w - 118.0f, cy - 26.0f), ImVec2(vp_x + vp_w - 14.0f, cy + 26.0f), hud_green, 3.0f);
    dl->AddText(ImVec2(vp_x + vp_w - 112.0f, cy - 18.0f), hud_green, buf);

    std::snprintf(buf, sizeof(buf), "Vf %.0f m/s | GM %.1fdB | LQR K=%.2f/%.2f",
                  evidence.ext_flutter.flutter_speed_m_s, evidence.ext_controls.bode_gain_margin_db,
                  evidence.ext_controls.lqr_k_theta, evidence.ext_controls.lqr_k_q);
    dl->AddText(ImVec2(vp_x + 14.0f, vp_y + vp_h - 24.0f),
                evidence.ext_flutter.flutter_safe ? hud_green : hud_warn, buf);
}

} // namespace aerolab
