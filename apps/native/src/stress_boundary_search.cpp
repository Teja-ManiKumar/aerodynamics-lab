#include "stress_boundary_search.hpp"

#include "cad_mesh_builder.hpp"
#include "worker_ipc.hpp"

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <locale>
#include <limits>
#include <set>
#include <sstream>

namespace aerolab {

namespace {

bool is_rotary_family(VehicleFamily fam) {
    return fam == VehicleFamily::Multirotor || fam == VehicleFamily::Helicopter ||
           fam == VehicleFamily::VTOL || fam == VehicleFamily::CargoUAV ||
           fam == VehicleFamily::Tailsitter || fam == VehicleFamily::HumanScale ||
           fam == VehicleFamily::InsectFlapper;
}

bool is_winged_family(VehicleFamily fam) {
    return fam == VehicleFamily::FixedWing || fam == VehicleFamily::Seaplane ||
           fam == VehicleFamily::FlyingWing || fam == VehicleFamily::MorphingWing ||
           fam == VehicleFamily::Airliner || fam == VehicleFamily::Jet;
}

LiveEvidenceSummary evaluate_candidate(const AircraftDesignParams &p,
                                       const GeneratedCADScene &scene,
                                       const EmbeddedCfdFeaCache *cfd_fea) {
    LiveEvidenceSummary s;
    evaluate_live_physics_and_curves(p, scene, s, cfd_fea);
    return s;
}

std::string first_breach_label(const AircraftDesignParams &p,
                               const LiveEvidenceSummary &s,
                               const std::vector<DesignLimitAuditItem> &items) {
    for (const auto &it : items) {
        if (it.violated) {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "%s (actual %.2f vs %.2f)",
                          it.component_or_law.c_str(), it.actual_value, it.limit_value);
            return std::string(buf);
        }
    }
    if (s.validation_status == "FAIL" || s.validation_status == "OUT_OF_ENVELOPE") {
        (void)p;
        return !s.status_detail.empty() ? s.status_detail : s.benchmark_source_tag;
    }
    return "DEVELOPMENT - no screened limit exceeded";
}

double min_margin_from_items(const std::vector<DesignLimitAuditItem> &items) {
    if (items.empty()) return 0.0;
    double m = items[0].margin_pct;
    for (const auto &it : items) {
        m = std::min(m, it.margin_pct);
    }
    return m;
}

bool any_limit_failed(const LiveEvidenceSummary &s, const std::vector<DesignLimitAuditItem> &items) {
    if (s.validation_status == "FAIL" || s.validation_status == "OUT_OF_ENVELOPE") return true;
    for (const auto &it : items) {
        if (it.violated) return true;
    }
    return false;
}

template <typename Setter>
AxisBoundaryResult sweep_single_axis(const char *name,
                                     const char *unit,
                                     double lo,
                                     double hi,
                                     int steps,
                                     const AircraftDesignParams &base,
                                     const GeneratedCADScene &scene,
                                     const EmbeddedCfdFeaCache *cfd_fea,
                                     Setter &&apply_val,
                                     AircraftDesignParams *out_first_fail_params = nullptr) {
    AxisBoundaryResult res;
    res.axis_name = name;
    res.unit = unit;
    res.sweep_min = lo;
    res.sweep_max = hi;
    res.max_safe_value = lo;
    res.first_fail_value = hi;

    double last_safe = lo;
    bool found_fail = false;
    bool first_point_failed = false;

    for (int i = 0; i <= steps; ++i) {
        const double val = lo + (hi - lo) * (static_cast<double>(i) / std::max(1, steps));
        AircraftDesignParams p = base;
        apply_val(p, val);
        const auto ev = evaluate_candidate(p, scene, cfd_fea);
        const auto items = audit_design_limits(p, ev);
        if (any_limit_failed(ev, items)) {
            if (i == 0) {
                first_point_failed = true;
                res.max_safe_value = lo;
                res.first_fail_value = lo;
                res.first_failure_mode = first_breach_label(p, ev, items);
                if (out_first_fail_params) *out_first_fail_params = p;
                found_fail = true;
                break;
            }
            // Refine crossing between last_safe and val via 10-step bisection
            double a = last_safe;
            double b = val;
            AircraftDesignParams best_fail_p = p;
            std::string fail_lbl = first_breach_label(p, ev, items);
            for (int it = 0; it < 10; ++it) {
                const double mid = 0.5 * (a + b);
                AircraftDesignParams pm = base;
                apply_val(pm, mid);
                const auto em = evaluate_candidate(pm, scene, cfd_fea);
                const auto im = audit_design_limits(pm, em);
                if (any_limit_failed(em, im)) {
                    b = mid;
                    best_fail_p = pm;
                    fail_lbl = first_breach_label(pm, em, im);
                } else {
                    a = mid;
                }
            }
            res.max_safe_value = a;
            res.first_fail_value = b;
            res.first_failure_mode = fail_lbl;
            if (out_first_fail_params) *out_first_fail_params = best_fail_p;
            found_fail = true;
            break;
        }
        last_safe = val;
    }

    if (!found_fail && !first_point_failed) {
        res.survived_entire_range = true;
        res.max_safe_value = hi;
        res.first_fail_value = hi;
        res.first_failure_mode = "No violation at sampled points";
    }
    return res;
}

void apply_combined_storm(AircraftDesignParams &p, double s) {
    // s = 0.0 -> calm nominal; s = 1.0 -> harsh storm; s > 1.0 -> extreme beyond-envelope
    const float w = static_cast<float>(std::clamp(35.0 * s, 0.0, 75.0));
    p.wind_x_m_s = w;
    p.wind_y_m_s = static_cast<float>(0.35 * w);
    p.turbulence_pct = static_cast<float>(std::clamp(5.0 + 35.0 * s, 0.0, 60.0));
    p.oat_c = static_cast<float>(std::clamp(25.0 + 25.0 * s, -25.0, 65.0));
    p.rain_mm_h = static_cast<float>(std::clamp(50.0 * std::max(0.0, s - 0.25), 0.0, 80.0));
    p.altitude_asl_m = static_cast<float>(std::clamp(p.altitude_asl_m + 1500.0 * s, 0.0, 8000.0));
}

} // namespace

std::vector<DesignLimitAuditItem> audit_design_limits(const AircraftDesignParams &params,
                                                      const LiveEvidenceSummary &s) {
    std::vector<DesignLimitAuditItem> out;
    auto push_ge = [&](const char *comp, const char *rule, double actual, double lim) {
        DesignLimitAuditItem it;
        it.component_or_law = comp;
        it.limit_rule = rule;
        it.actual_value = actual;
        it.limit_value = lim;
        const double denom = std::max(1e-6, std::abs(lim));
        it.margin_pct = ((actual - lim) / denom) * 100.0;
        it.violated = (actual < lim);
        out.push_back(std::move(it));
    };
    auto push_le = [&](const char *comp, const char *rule, double actual, double lim) {
        DesignLimitAuditItem it;
        it.component_or_law = comp;
        it.limit_rule = rule;
        it.actual_value = actual;
        it.limit_value = lim;
        const double denom = std::max(1e-6, std::abs(lim));
        it.margin_pct = ((lim - actual) / denom) * 100.0;
        it.violated = (actual > lim);
        out.push_back(std::move(it));
    };

    if (params.family != VehicleFamily::CustomPart) {
        push_ge("Structural Arm/Wing FoS", ">= 1.25x", s.structural_fos, 1.25);
    }
    push_ge("Battery Cutoff Bus Sag", ">= V_cutoff", s.loaded_bus_voltage_v, s.cutoff_voltage_v);
    push_le("Motor / ESC Thermal", "<= 95.0 C", s.motor_temp_c, 95.0);
    push_ge("ISO 4762 Fastener Shear", ">= 2.00x", s.bolt_shear_fos, 2.0);
    push_le("AWG Harness Ampacity", "<= Ampacity", s.hover_or_cruise_current_a, s.wire_ampacity_a);

    if (is_rotary_family(params.family)) {
        push_ge("Propulsion Thrust/Weight", ">= 1.05x", s.thrust_to_weight, 1.05);
        push_le("Rotor Blade Tip Mach", "<= 0.70 M", s.rotor_tip_mach, 0.70);
        push_ge("Rotor Tip Clearance", ">= 20.0 mm", s.min_tip_clearance_m * 1000.0, 20.0);
        if (s.rotor_1p_hz > 1e-3 && s.modal_f1_hz > 1e-3) {
            const double sep_ratio = std::abs(s.modal_f1_hz - s.rotor_1p_hz) / std::max(1.0, s.rotor_1p_hz);
            push_ge("Modal 1P Separation", ">= 15%", sep_ratio * 100.0, 15.0);
        }
    }

    if (is_winged_family(params.family)) {
        const double weight_n = std::max(0.5, s.total_mass_kg * 9.80665);
        const double load_g = s.lift_n / weight_n;
        push_le("Wing Positive Load Limit", "<= 3.80 g", load_g, 3.80);
        push_le("Stall Alpha Envelope", "|alpha| <= 14 deg", std::abs(static_cast<double>(params.alpha_deg)), 14.0);
    }

    if (params.family == VehicleFamily::Helicopter) {
        DesignLimitAuditItem vrs;
        vrs.component_or_law = "Helicopter VRS / M_adv";
        vrs.limit_rule = "No VRS / M_adv<=0.90";
        vrs.actual_value = s.heli_vrs ? 1.0 : 0.0;
        vrs.limit_value = 0.0;
        vrs.margin_pct = s.heli_vrs ? -50.0 : 50.0;
        vrs.violated = s.heli_vrs;
        out.push_back(std::move(vrs));
    }

    return out;
}

EnvironmentalBoundaryReport run_progressive_environmental_boundary_search(
    const AircraftDesignParams &base_params,
    const GeneratedCADScene &scene,
    const EmbeddedCfdFeaCache *cfd_fea,
    bool include_mode5_optional) {
    EnvironmentalBoundaryReport rep;
    const auto &p = base_params;
    const bool finite = std::isfinite(p.wind_x_m_s) && std::isfinite(p.wind_y_m_s) &&
                        std::isfinite(p.airspeed_m_s) && std::isfinite(p.oat_c) &&
                        std::isfinite(p.turbulence_pct) && std::isfinite(p.altitude_asl_m) &&
                        std::isfinite(p.rain_mm_h) && std::isfinite(p.mfg_tolerance_pct) &&
                        std::isfinite(p.alpha_deg);
    if (!finite || scene.assembly_parts.empty() || p.family == VehicleFamily::CustomPart ||
        p.family == VehicleFamily::Benchmark200 || p.family == VehicleFamily::Benchmark2000 ||
        p.family == VehicleFamily::RocketSpacecraft) {
        rep.earliest_failure_summary = "INCONCLUSIVE - requires a supported aircraft and finite environment.";
        return rep;
    }
    const auto initial = evaluate_candidate(p, scene, cfd_fea);
    const auto limits = audit_design_limits(p, initial);
    const bool missing_drive = (p.family == VehicleFamily::Multirotor && !multirotor_drive_available(p, scene)) ||
                              (uses_wing_propeller(p.family) &&
                               !(wing_static_thrust_estimate_n(p, scene, initial.air_density_kg_m3) > 0.0));
    if (missing_drive || initial.validation_status == "UNAVAILABLE" ||
        initial.validation_status == "UNSUPPORTED" || initial.validation_status == "INCONCLUSIVE" ||
        !std::isfinite(initial.total_mass_kg) || initial.total_mass_kg <= 0.0 ||
        std::any_of(limits.begin(), limits.end(), [](const auto &l) { return !std::isfinite(l.margin_pct); })) {
        rep.earliest_failure_summary = initial.validation_status == "FAIL"
            ? "FAIL - " + initial.status_detail + " Boundary search unavailable."
            : "INCONCLUSIVE - missing propulsion or invalid screening data.";
        return rep;
    }
    rep.valid = true;
    rep.include_optional_mode5 = include_mode5_optional;
    rep.worst_boundary_params = base_params;

    auto run_mode = [&](int id, const char *name, const char *desc, const AircraftDesignParams &p_test) {
        ModeVerdictSummary mv;
        mv.mode_id = id;
        mv.mode_name = name;
        mv.condition_desc = desc;
        mv.tested_params = p_test;
        mv.result = evaluate_candidate(p_test, scene, cfd_fea);
        const auto items = audit_design_limits(p_test, mv.result);
        mv.passed = !any_limit_failed(mv.result, items) &&
                    (mv.result.validation_status == "DEVELOPMENT" || mv.result.validation_status == "UNVALIDATED_CUSTOM");
        mv.first_breaker = first_breach_label(p_test, mv.result, items);
        if (!mv.passed && !any_limit_failed(mv.result, items)) {
            mv.result.validation_status = "INCONCLUSIVE";
            mv.first_breaker = "Unavailable screening data";
        }
        mv.min_margin_pct = min_margin_from_items(items);
        rep.modes.push_back(std::move(mv));
    };

    // Mode 1: Ideal / Specified Conditions
    {
        AircraftDesignParams p1 = base_params;
        p1.wind_x_m_s = 0.0f;
        p1.wind_y_m_s = 0.0f;
        p1.turbulence_pct = 0.0f;
        p1.rain_mm_h = 0.0f;
        p1.oat_c = 25.0f;
        p1.altitude_asl_m = 0.0f;
        p1.mfg_tolerance_pct = 0.0f;
        run_mode(1, "Mode 1: Ideal Specified", "0 m/s wind, 0% gust, 0% mfg tol, 25 C sea level", p1);
    }

    // Mode 2: Realistic Operating Envelope
    {
        AircraftDesignParams p2 = base_params;
        if (std::hypot(p2.wind_x_m_s, p2.wind_y_m_s) < 6.0f) p2.wind_x_m_s = 6.0f;
        p2.turbulence_pct = std::max(p2.turbulence_pct, 15.0f);
        p2.mfg_tolerance_pct = std::max(p2.mfg_tolerance_pct, 5.0f);
        p2.oat_c = std::clamp(p2.oat_c, 10.0f, 35.0f);
        run_mode(2, "Mode 2: Realistic Envelope", ">=6 m/s wind, >=15% gust, >=5% tol, nominal OAT", p2);
    }

    // Single-Axis Environmental Boundary Sweeps & Combined Worst-Case Storm Discovery (Mode 3 engine)
    AircraftDesignParams p_calm = base_params;
    p_calm.wind_x_m_s = 0.0f;
    p_calm.wind_y_m_s = 0.0f;
    p_calm.turbulence_pct = std::max(10.0f, base_params.turbulence_pct);

    AircraftDesignParams wind_fail_params = base_params;
    const auto wind_axis = sweep_single_axis(
        "Headwind Speed", "m/s", 0.0, 50.0, 50, p_calm, scene, cfd_fea,
        [](AircraftDesignParams &p, double w) {
            p.wind_x_m_s = static_cast<float>(w);
            p.wind_y_m_s = 0.0f;
        },
        &wind_fail_params);

    AircraftDesignParams storm_fail_params = base_params;
    const auto storm_axis = sweep_single_axis(
        "Combined Storm Index", "x", 0.0, 2.0, 60, p_calm, scene, cfd_fea,
        [](AircraftDesignParams &p, double s) { apply_combined_storm(p, s); },
        &storm_fail_params);

    const double max_alt = is_winged_family(base_params.family) ? 18000.0 : 5000.0;
    const auto alt_axis = sweep_single_axis(
        "Density Altitude ASL", "m", 0.0, max_alt, 40, p_calm, scene, cfd_fea,
        [](AircraftDesignParams &p, double alt) { p.altitude_asl_m = static_cast<float>(alt); });

    const auto temp_axis = sweep_single_axis(
        "Ambient Hot OAT", "C", 20.0, 80.0, 40, p_calm, scene, cfd_fea,
        [](AircraftDesignParams &p, double t) { p.oat_c = static_cast<float>(t); });

    const auto rain_axis = sweep_single_axis(
        "Heavy Rain Rate", "mm/h", 0.0, 80.0, 32, p_calm, scene, cfd_fea,
        [](AircraftDesignParams &p, double r) { p.rain_mm_h = static_cast<float>(r); });

    rep.wind_limit_m_s = wind_axis.max_safe_value;
    rep.gust_peak_limit_m_s = wind_axis.max_safe_value * (1.0 + std::clamp(static_cast<double>(p_calm.turbulence_pct) / 100.0, 0.0, 0.6));
    rep.combined_storm_limit_idx = storm_axis.max_safe_value;
    rep.altitude_ceiling_m = alt_axis.max_safe_value;
    rep.oat_hot_limit_c = temp_axis.max_safe_value;
    rep.rain_limit_mm_h = rain_axis.max_safe_value;
    rep.axis_boundaries = {wind_axis, storm_axis, alt_axis, temp_axis, rain_axis};
    rep.worst_boundary_params = (!storm_axis.survived_entire_range) ? storm_fail_params : wind_fail_params;

    // Track exact Failure Onset Sequence along the progressive combined storm ramp (0 -> 2.0)
    std::set<std::string> seen_failures;
    for (int i = 0; i <= 100; ++i) {
        const double s = 2.0 * (static_cast<double>(i) / 100.0);
        AircraftDesignParams ps = p_calm;
        apply_combined_storm(ps, s);
        const auto es = evaluate_candidate(ps, scene, cfd_fea);
        const auto items = audit_design_limits(ps, es);
        for (const auto &it : items) {
            if (it.violated && seen_failures.insert(it.component_or_law).second) {
                FailureOnsetEvent ev;
                ev.sequence_order = static_cast<int>(rep.failure_sequence.size()) + 1;
                ev.wind_m_s = std::hypot(ps.wind_x_m_s, ps.wind_y_m_s);
                ev.turbulence_pct = ps.turbulence_pct;
                ev.oat_c = ps.oat_c;
                ev.altitude_m = ps.altitude_asl_m;
                ev.rain_mm_h = ps.rain_mm_h;
                ev.severity_ratio = s;
                ev.failure_mode = it.component_or_law;
                char dbuf[128];
                std::snprintf(dbuf, sizeof(dbuf), "%s breached %s (actual %.2f vs %.2f) at %.1f m/s wind, %.0f C",
                              it.component_or_law.c_str(), it.limit_rule.c_str(),
                              it.actual_value, it.limit_value, ev.wind_m_s, ev.oat_c);
                ev.detail = dbuf;
                ev.failure_params = ps;
                rep.failure_sequence.push_back(std::move(ev));
            }
        }
    }

    // Mode 3 summary entry: Extreme Environmental Stress (clearly into failing corner if found, else s = 1.50x)
    {
        AircraftDesignParams p3 = p_calm;
        const double s3 = storm_axis.survived_entire_range ? 1.50 : std::min(2.0, storm_axis.first_fail_value + 0.08);
        apply_combined_storm(p3, s3);
        run_mode(3, "Mode 3: Extreme Environment", "Coupled wind+gust+hot+altitude+rain boundary", p3);
    }

    // Mode 4: Design-Induced Component Limit Checking on current active parameters
    {
        const auto &e_cur = initial;
        rep.mode4_limits = audit_design_limits(base_params, e_cur);
        ModeVerdictSummary mv4;
        mv4.mode_id = 4;
        mv4.mode_name = "Mode 4: Design Limit Audit";
        mv4.condition_desc = "Checks geometry/controls vs component & law ratings";
        mv4.tested_params = base_params;
        mv4.result = e_cur;
        mv4.passed = !any_limit_failed(e_cur, rep.mode4_limits);
        mv4.first_breaker = first_breach_label(base_params, e_cur, rep.mode4_limits);
        mv4.min_margin_pct = min_margin_from_items(rep.mode4_limits);
        rep.modes.push_back(std::move(mv4));
    }

    // Mode 5: Optional Manufacturing Variability & Fault Stress (only when enabled)
    if (include_mode5_optional) {
        AircraftDesignParams p5 = base_params;
        p5.mfg_tolerance_pct = 20.0f;
        p5.battery_r0_ohm = std::max(base_params.battery_r0_ohm * 1.8f, base_params.battery_r0_ohm + 0.04f);
        p5.motor_cooling_grade = 0;
        // A missing drive on the same airframe is not a redesigned symmetric N-1 vehicle.
        // Retain its mass and stations. Evaluate the supported degradation terms alone.
        run_mode(5, "Mode 5: Optional Mfg/Fault", "20% mfg tol + aged R0 + poor cooling", p5);
        auto &m = rep.modes.back();
        if (base_params.family == VehicleFamily::Multirotor && base_params.rotor_count >= 4) {
            m.condition_desc += " (N-1 rotor loss unsupported)";
            if (m.passed) {
                m.passed = false;
                m.result.validation_status = "INCONCLUSIVE";
                m.first_breaker = "N-1 control authority unavailable. Degradation checks only.";
            } else {
                m.first_breaker += " (degradation alone, N-1 unavailable)";
            }
        }
    } else {
        ModeVerdictSummary mv5;
        mv5.mode_id = 5;
        mv5.mode_name = "Mode 5: Optional Mfg/Fault";
        mv5.condition_desc = "Optional disabled by default (enable toggle above to run)";
        mv5.passed = false;
        mv5.result.validation_status = "NOT_RUN";
        mv5.first_breaker = "NOT_RUN";
        mv5.min_margin_pct = 0.0;
        mv5.tested_params = base_params;
        rep.modes.push_back(std::move(mv5));
    }

    if (!rep.failure_sequence.empty()) {
        rep.earliest_failure_summary = rep.failure_sequence.front().detail;
    } else if (!wind_axis.survived_entire_range) {
        rep.earliest_failure_summary = wind_axis.first_failure_mode;
    } else {
        rep.earliest_failure_summary = "No storm sequence or headwind breach recorded. See individual axes.";
    }

    return rep;
}

bool export_boundary_report_csv(const EnvironmentalBoundaryReport &report, const std::string &csv_path) {
    if (!report.valid || csv_path.empty()) return false;
    std::ofstream ofs(csv_path, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) return false;
    ofs.imbue(std::locale::classic());
    ofs << std::setprecision(std::numeric_limits<double>::max_digits10);
    const auto field = [](const std::string &value) {
        if (value.find_first_of(",\"\r\n") == std::string::npos) return value;
        std::string quoted = "\"";
        for (char ch : value) {
            if (ch == '"') quoted += '"';
            quoted += ch;
        }
        return quoted + '"';
    };
    ofs << "Section,IndexOrName,RuleOrUnit,ActualOrSafeMax,LimitOrFailStart,MarginPct,Status,Detail\n";
    for (const auto &m : report.modes) {
        ofs << "Mode," << field(m.mode_name) << "," << field(m.condition_desc) << ",";
        if ((m.mode_id == 5 && !report.include_optional_mode5) || m.result.validation_status == "NOT_RUN") {
            ofs << ",,,NOT_RUN,Optional mode disabled\n";
            continue;
        }
        if (m.result.validation_status == "INCONCLUSIVE") {
            ofs << ",,,INCONCLUSIVE," << field(m.first_breaker) << "\n";
            continue;
        }
        ofs << ",," << m.min_margin_pct << "," << (m.passed ? "PASS" : "FAIL") << ","
            << field(m.first_breaker) << "\n";
        ofs << "ModeValue," << field(m.mode_name) << ",Thrust/weight (1)," << m.result.thrust_to_weight
            << ",,,DEVELOPMENT,Screening estimate\n";
        ofs << "ModeValue," << field(m.mode_name) << ",Loaded bus (V)," << m.result.loaded_bus_voltage_v
            << ",,,DEVELOPMENT,Screening estimate\n";
    }
    for (const auto &l : report.mode4_limits) {
        ofs << "DesignLimit," << field(l.component_or_law) << "," << field(l.limit_rule) << ","
            << l.actual_value << "," << l.limit_value << ","
            << l.margin_pct << "," << (l.violated ? "FAIL" : "PASS") << ",Mode4Audit\n";
    }
    for (const auto &ax : report.axis_boundaries) {
        ofs << "AxisBoundary," << field(ax.axis_name) << "," << field(ax.unit) << ",";
        if (ax.survived_entire_range || ax.first_fail_value > ax.sweep_min) ofs << ax.max_safe_value;
        ofs << ",";
        if (!ax.survived_entire_range) ofs << ax.first_fail_value;
        ofs << ",," << (ax.survived_entire_range ? "NO_BREACH_SAMPLED" : "BOUNDARY_FOUND") << ","
            << field(ax.first_failure_mode) << "\n";
    }
    for (const auto &ev : report.failure_sequence) {
        ofs << "FailureSequence,#" << ev.sequence_order << ",Severity (1)," << ev.severity_ratio
            << ",,,BREAK," << field(ev.detail) << "\n";
        ofs << "FailureValue,#" << ev.sequence_order << ",Wind (m/s)," << ev.wind_m_s << ",,,DEVELOPMENT,Storm ramp\n"
            << "FailureValue,#" << ev.sequence_order << ",OAT (C)," << ev.oat_c << ",,,DEVELOPMENT,Storm ramp\n"
            << "FailureValue,#" << ev.sequence_order << ",Altitude (m)," << ev.altitude_m << ",,,DEVELOPMENT,Storm ramp\n";
    }
    ofs.close();
    return ofs.good();
}

void draw_boundary_search_window(
    bool &open_flag,
    bool &include_mode5,
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    const EmbeddedCfdFeaCache *cfd_fea,
    EnvironmentalBoundaryReport &report,
    bool &dirty_flag,
    std::string &export_banner,
    const std::function<void()> &push_undo,
    const std::function<void()> &rebuild_geometry) {
    if (!open_flag) return;

    if ((report.modes.empty() && report.earliest_failure_summary == "Not evaluated") || dirty_flag) {
        report = run_progressive_environmental_boundary_search(params, scene, cfd_fea, include_mode5);
        dirty_flag = false;
    }

    ImGui::SetNextWindowSize(ImVec2(820.0f, 600.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Progressive Stress & Failure-Boundary Search (Modes 1-5)", &open_flag)) {
        ImGui::End();
        return;
    }

    ImGui::TextWrapped(
        "Development screening only. Sampled environmental crossings are estimates. "
        "No measured safety envelope or rotor-out control model is available.");

    if (ImGui::Button("Re-Run Boundary Search")) {
        report = run_progressive_environmental_boundary_search(params, scene, cfd_fea, include_mode5);
        dirty_flag = false;
    }
    ImGui::SameLine();
    if (ImGui::Checkbox("Enable Mode 5 (Tolerance, aged R0 and cooling)", &include_mode5)) {
        report = run_progressive_environmental_boundary_search(params, scene, cfd_fea, include_mode5);
        dirty_flag = false;
    }
    if (!report.valid) {
        ImGui::TextWrapped("%s", report.earliest_failure_summary.c_str());
        ImGui::End();
        return;
    }
    ImGui::SameLine();
    if (ImGui::Button("Export Boundary CSV...")) {
        const std::string out_p = native_save_file_dialog("environmental_boundary_report.csv", "CSV Report", "csv");
        if (!out_p.empty()) {
            export_banner = export_boundary_report_csv(report, out_p)
                                ? ("Exported boundary search CSV: " + out_p)
                                : "Failed to write boundary search CSV";
        }
    }

    ImGui::Separator();
    ImGui::TextWrapped("Headwind Limit: %.1f m/s (%.1f km/h) | Gust Peak Limit: %.1f m/s | Alt Ceiling: %.0f m | Hot OAT Limit: %.1f C",
                       report.wind_limit_m_s, report.wind_limit_m_s * 3.6, report.gust_peak_limit_m_s,
                       report.altitude_ceiling_m, report.oat_hot_limit_c);
    ImGui::PushStyleColor(ImGuiCol_Text,
                          report.failure_sequence.empty() ? ImVec4(0.10f, 0.58f, 0.25f, 1.0f) : ImVec4(0.82f, 0.16f, 0.16f, 1.0f));
    ImGui::TextWrapped("Earliest Limit Breaker: %s", report.earliest_failure_summary.c_str());
    ImGui::PopStyleColor();

    if (ImGui::BeginTabBar("BoundarySearchTabs")) {
        if (ImGui::BeginTabItem("Modes 1-5 Overview")) {
            if (ImGui::BeginTable("ModesTable", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
                ImGui::TableSetupColumn("Testing Mode");
                ImGui::TableSetupColumn("Verdict");
                ImGui::TableSetupColumn("Min Margin");
                ImGui::TableSetupColumn("Primary Breaker / Note");
                ImGui::TableSetupColumn("Inspect");
                ImGui::TableHeadersRow();
                for (std::size_t i = 0; i < report.modes.size(); ++i) {
                    const auto &m = report.modes[i];
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(m.mode_name.c_str());
                    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", m.condition_desc.c_str());
                    ImGui::TableSetColumnIndex(1);
                    const bool skipped = m.mode_id == 5 && !include_mode5;
                    const bool inconclusive = m.result.validation_status == "INCONCLUSIVE";
                    if (skipped || inconclusive) {
                        ImGui::TextDisabled("%s", skipped ? "NOT RUN" : "INCONCLUSIVE");
                    } else {
                        ImGui::TextColored(m.passed ? ImVec4(0.10f, 0.58f, 0.25f, 1.0f) : ImVec4(0.82f, 0.16f, 0.16f, 1.0f),
                                           m.passed ? "PASS" : "FAIL");
                    }
                    ImGui::TableSetColumnIndex(2);
                    if (skipped || inconclusive) ImGui::TextDisabled("N/A");
                    else ImGui::Text("%.1f%%", m.min_margin_pct);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextWrapped("%s", m.first_breaker.c_str());
                    ImGui::TableSetColumnIndex(4);
                    if (!skipped && !inconclusive) {
                        std::string btn_id = "Load##m" + std::to_string(m.mode_id);
                        if (ImGui::SmallButton(btn_id.c_str())) {
                            push_undo();
                            params = m.tested_params;
                            rebuild_geometry();
                            export_banner = "Loaded " + m.mode_name + " into 3D viewport";
                        }
                    }
                }
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Boundaries & Failure Sequence")) {
            if (ImGui::BeginTable("AxisTable", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
                ImGui::TableSetupColumn("Environmental Axis");
                ImGui::TableSetupColumn("Last pass");
                ImGui::TableSetupColumn("First Break");
                ImGui::TableSetupColumn("Status");
                ImGui::TableSetupColumn("First Limit Exceeded");
                ImGui::TableHeadersRow();
                for (const auto &ax : report.axis_boundaries) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::Text("%s (%s)", ax.axis_name.c_str(), ax.unit.c_str());
                    ImGui::TableSetColumnIndex(1);
                    if (!ax.survived_entire_range && ax.first_fail_value <= ax.sweep_min) ImGui::TextDisabled("None");
                    else ImGui::Text("%.2f %s", ax.max_safe_value, ax.unit.c_str());
                    ImGui::TableSetColumnIndex(2);
                    if (ax.survived_entire_range) ImGui::TextDisabled("None");
                    else ImGui::Text("%.2f %s", ax.first_fail_value, ax.unit.c_str());
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextColored(ax.survived_entire_range ? ImVec4(0.10f, 0.58f, 0.25f, 1.0f) : ImVec4(0.85f, 0.45f, 0.08f, 1.0f),
                                       ax.survived_entire_range ? "NO BREACH" : "BOUNDARY");
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextWrapped("%s", ax.first_failure_mode.c_str());
                }
                ImGui::EndTable();
            }

            ImGui::Spacing();
            ImGui::Text("Sampled failure sequence (Coupled Storm Ramp 0 -> 2.0x):");
            if (report.failure_sequence.empty()) {
                ImGui::TextColored(ImVec4(0.10f, 0.58f, 0.25f, 1.0f), "No ledger violation recorded at the sampled storm points.");
            } else if (ImGui::BeginTable("SeqTable", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
                ImGui::TableSetupColumn("#");
                ImGui::TableSetupColumn("Severity");
                ImGui::TableSetupColumn("Wind");
                ImGui::TableSetupColumn("OAT / Alt / Rain");
                ImGui::TableSetupColumn("What Breaks");
                ImGui::TableSetupColumn("Inspect");
                ImGui::TableHeadersRow();
                for (std::size_t k = 0; k < report.failure_sequence.size(); ++k) {
                    const auto &ev = report.failure_sequence[k];
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::Text("%d", ev.sequence_order);
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.2fx", ev.severity_ratio);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.1f m/s (%.0f%%)", ev.wind_m_s, ev.turbulence_pct);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::Text("%.0f C / %.0f m / %.0f", ev.oat_c, ev.altitude_m, ev.rain_mm_h);
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextWrapped("%s", ev.detail.c_str());
                    ImGui::TableSetColumnIndex(5);
                    std::string btn = "Load##ev" + std::to_string(k);
                    if (ImGui::SmallButton(btn.c_str())) {
                        push_undo();
                        params = ev.failure_params;
                        rebuild_geometry();
                        export_banner = "Loaded Failure #" + std::to_string(ev.sequence_order) + " into 3D viewport";
                    }
                }
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Mode 4: Design-Limit Ledger")) {
            if (ImGui::BeginTable("LimitTable", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
                ImGui::TableSetupColumn("Component / Physical Law");
                ImGui::TableSetupColumn("Rated Limit");
                ImGui::TableSetupColumn("Actual");
                ImGui::TableSetupColumn("Limit");
                ImGui::TableSetupColumn("Margin %");
                ImGui::TableSetupColumn("Status");
                ImGui::TableHeadersRow();
                for (const auto &it : report.mode4_limits) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(it.component_or_law.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(it.limit_rule.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.3f", it.actual_value);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::Text("%.3f", it.limit_value);
                    ImGui::TableSetColumnIndex(4);
                    ImGui::Text("%.1f%%", it.margin_pct);
                    ImGui::TableSetColumnIndex(5);
                    ImGui::TextColored(it.violated ? ImVec4(0.82f, 0.16f, 0.16f, 1.0f) : ImVec4(0.10f, 0.58f, 0.25f, 1.0f),
                                       it.violated ? "OVERLOAD" : "OK");
                }
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }

        ImGui::EndTabBar();
    }

    ImGui::End();
}

} // namespace aerolab
