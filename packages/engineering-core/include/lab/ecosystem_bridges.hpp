#pragma once

#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace lab {

struct OpenVspWingSummary {
    bool valid = false;
    int component_count = 0;
    double wingspan_m = 0.0;
    double wing_area_m2 = 0.0;
    double aspect_ratio = 0.0;
    double sweep_deg = 0.0;
    double root_chord_m = 0.0;
    double tip_chord_m = 0.0;
    double fuselage_length_m = 0.0;
    double fuselage_radius_m = 0.0;
    double prop_diameter_m = 0.0;
    int prop_blades = 2;
    std::string vehicle_name = "OpenVSP_Vehicle";
};

struct XfoilPolarRow {
    double alpha_deg = 0.0;
    double cl = 0.0;
    double cd = 0.0;
    double cdp = 0.0;
    double cm = 0.0;
};

struct XfoilPolarSummary {
    bool valid = false;
    std::string airfoil;
    double mach = std::numeric_limits<double>::quiet_NaN();
    double reynolds = std::numeric_limits<double>::quiet_NaN();
    double cl_max = 0.0;
    double cd_min = 0.0;
    double ld_max = 0.0;
    double alpha_stall_deg = std::numeric_limits<double>::quiet_NaN(); // Not determined by a sampled maximum.
    double alpha_at_cl_max_deg = 0.0;
    std::vector<XfoilPolarRow> rows;
};

struct FlightLogSummary {
    bool valid = false;
    std::string format;
    int samples = 0;
    double duration_s = 0.0;
    double loop_rate_hz = 0.0;
    double max_alt_or_gyro = std::numeric_limits<double>::quiet_NaN();
    double min_vbat_v = std::numeric_limits<double>::quiet_NaN();
    double roll_p = 0.0, pitch_p = 0.0, yaw_p = 0.0;
    std::map<std::string, double> params;
};

OpenVspWingSummary parse_openvsp_vsp3_cpp(const std::string &xml_text);
std::string export_openvsp_vsp3_cpp(
    const std::string &name,
    double wingspan_m,
    double root_chord_m,
    double tip_chord_m,
    double sweep_deg,
    double prop_diameter_m);

XfoilPolarSummary parse_xfoil_polar_cpp(const std::string &pol_text);
std::string format_xfoil_polar_cpp(const std::string &name, double mach, double reynolds, const std::vector<XfoilPolarRow> &rows);

FlightLogSummary parse_ardupilot_param_cpp(const std::string &param_text);
FlightLogSummary parse_flight_telemetry_csv_cpp(const std::string &csv_text);

std::string export_paraview_pvd_cpp(const std::vector<std::pair<double, std::string>> &timesteps_and_files);

} // namespace lab
