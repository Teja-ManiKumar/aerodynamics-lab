#include "lab/ecosystem_bridges.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace lab {
namespace {

double extract_xml_parm_value(const std::string &block, const std::string &tag, double def_val) {
    const std::string pat = "<" + tag;
    const auto p0 = block.find(pat);
    if (p0 == std::string::npos) return def_val;
    const auto p_val = block.find("Value=\"", p0);
    if (p_val != std::string::npos && p_val < block.find('>', p0) + 1) {
        const auto s = p_val + 7;
        const auto e = block.find('"', s);
        if (e != std::string::npos) {
            try { return std::stod(block.substr(s, e - s)); } catch (...) {}
        }
    }
    const auto gt = block.find('>', p0);
    const auto cl = block.find("</" + tag, gt);
    if (gt != std::string::npos && cl != std::string::npos && cl > gt + 1) {
        try { return std::stod(block.substr(gt + 1, cl - gt - 1)); } catch (...) {}
    }
    return def_val;
}

std::string extract_xml_text(const std::string &block, const std::string &tag, const std::string &def_val) {
    const auto gt = block.find("<" + tag + ">");
    if (gt == std::string::npos) return def_val;
    const auto s = gt + tag.size() + 2;
    const auto e = block.find("</" + tag + ">", s);
    return (e != std::string::npos) ? block.substr(s, e - s) : def_val;
}

} // namespace

OpenVspWingSummary parse_openvsp_vsp3_cpp(const std::string &xml_text) {
    OpenVspWingSummary out;
    out.vehicle_name = extract_xml_text(xml_text, "Name", "OpenVSP_Vehicle");
    std::size_t pos = 0;
    while (true) {
        const auto g0 = xml_text.find("<Geom>", pos);
        if (g0 == std::string::npos) break;
        const auto g1 = xml_text.find("</Geom>", g0);
        if (g1 == std::string::npos) break;
        const std::string blk = xml_text.substr(g0, g1 - g0 + 7);
        pos = g1 + 7;
        ++out.component_count;

        const std::string tname = extract_xml_text(blk, "TypeName", "");
        if (tname.find("Wing") != std::string::npos || tname.find("wing") != std::string::npos) {
            const double span = extract_xml_parm_value(blk, "TotalSpan", extract_xml_parm_value(blk, "Span", 0.0));
            const double rc = extract_xml_parm_value(blk, "Root_Chord", 0.25);
            const double tc = extract_xml_parm_value(blk, "Tip_Chord", 0.15);
            double area = extract_xml_parm_value(blk, "TotalArea", extract_xml_parm_value(blk, "Area", 0.0));
            if (area <= 0.0 && span > 0.0) area = 0.5 * (rc + tc) * span;
            if (span > out.wingspan_m) {
                out.wingspan_m = span;
                out.root_chord_m = rc;
                out.tip_chord_m = tc;
                out.sweep_deg = extract_xml_parm_value(blk, "Sweep", 0.0);
            }
            out.wing_area_m2 += area;
        } else if (tname.find("Fuselage") != std::string::npos || tname.find("Pod") != std::string::npos) {
            out.fuselage_length_m = std::max(out.fuselage_length_m, extract_xml_parm_value(blk, "Length", 0.0));
            const double d = extract_xml_parm_value(blk, "Diameter", 0.0);
            if (d > 0.0) out.fuselage_radius_m = std::max(out.fuselage_radius_m, 0.5 * d);
        } else if (tname.find("Prop") != std::string::npos || tname.find("prop") != std::string::npos) {
            out.prop_diameter_m = std::max(out.prop_diameter_m, extract_xml_parm_value(blk, "Diameter", 0.0));
            out.prop_blades = std::clamp(static_cast<int>(extract_xml_parm_value(blk, "NumBlade", 2.0)), 2, 6);
        }
    }
    if (out.wing_area_m2 > 1e-6) out.aspect_ratio = (out.wingspan_m * out.wingspan_m) / out.wing_area_m2;
    out.valid = out.component_count > 0;
    return out;
}

std::string export_openvsp_vsp3_cpp(
    const std::string &name,
    double wingspan_m,
    double root_chord_m,
    double tip_chord_m,
    double sweep_deg,
    double prop_diameter_m) {
    const double area = 0.5 * (root_chord_m + tip_chord_m) * wingspan_m;
    std::ostringstream os;
    os << std::fixed << std::setprecision(6)
       << "<?xml version=\"1.0\"?>\n<Vsp_Geometry>\n  <Version>5</Version>\n  <Vehicle>\n"
       << "    <ParmContainer><Name>" << name << "</Name></ParmContainer>\n"
       << "    <Geom>\n      <GeomBase><Name>MainWing</Name><TypeName>Wing</TypeName></GeomBase>\n"
       << "      <ParmContainer><WingGeom><TotalSpan Value=\"" << wingspan_m << "\"/><TotalArea Value=\"" << area << "\"/></WingGeom>\n"
       << "      <XSecCurve><Sweep Value=\"" << sweep_deg << "\"/><Root_Chord Value=\"" << root_chord_m
       << "\"/><Tip_Chord Value=\"" << tip_chord_m << "\"/></XSecCurve></ParmContainer>\n    </Geom>\n"
       << "    <Geom>\n      <GeomBase><Name>MainProp</Name><TypeName>Propeller</TypeName></GeomBase>\n"
       << "      <ParmContainer><PropGeom><Diameter Value=\"" << prop_diameter_m << "\"/><NumBlade Value=\"2\"/></PropGeom></ParmContainer>\n    </Geom>\n"
       << "  </Vehicle>\n</Vsp_Geometry>\n";
    return os.str();
}

XfoilPolarSummary parse_xfoil_polar_cpp(const std::string &pol_text) {
    XfoilPolarSummary res;
    std::istringstream iss(pol_text);
    std::string line;
    while (std::getline(iss, line)) {
        const auto fp = line.find_first_not_of(" \t\r\n");
        if (fp == std::string::npos) continue;
        std::string s = line.substr(fp);
        if (s.find("Calculated polar for:") != std::string::npos) {
            res.airfoil = s.substr(s.find(':') + 1);
            continue;
        }
        if (s.find("Mach =") != std::string::npos) {
            std::istringstream ms(s.substr(s.find("Mach =") + 6));
            ms >> res.mach;
        }
        if (s[0] == '-' && s.size() > 3 && s[1] == '-') continue;
        if (std::isdigit(static_cast<unsigned char>(s[0])) || s[0] == '-' || s[0] == '+' || s[0] == '.') {
            std::istringstream rs(s);
            XfoilPolarRow row;
            if (rs >> row.alpha_deg >> row.cl >> row.cd >> row.cdp) {
                if (!(rs >> row.cm)) row.cm = 0.0;
                res.rows.push_back(row);
            }
        }
    }
    if (!res.rows.empty()) {
        res.valid = true;
        res.cd_min = 1e9;
        res.cl_max = -1e9;
        for (const auto &r : res.rows) {
            if (r.cl > res.cl_max) { res.cl_max = r.cl; res.alpha_stall_deg = r.alpha_deg; }
            if (r.cd > 1e-6 && r.cd < res.cd_min) res.cd_min = r.cd;
            res.ld_max = std::max(res.ld_max, r.cl / std::max(1e-6, r.cd));
        }
    }
    return res;
}

std::string format_xfoil_polar_cpp(const std::string &name, double mach, double reynolds, const std::vector<XfoilPolarRow> &rows) {
    std::ostringstream os;
    os << " Calculated polar for: " << name << "\n\n"
       << " Mach = " << std::fixed << std::setprecision(3) << mach << "  Re = " << std::scientific << reynolds << "\n\n"
       << "  alpha    CL        CD       CDp       CM\n"
       << " ------ -------- --------- --------- --------\n";
    os << std::fixed << std::setprecision(4);
    for (const auto &r : rows) {
        os << " " << std::setw(6) << r.alpha_deg << " " << std::setw(8) << r.cl << " "
           << std::setw(9) << r.cd << " " << std::setw(9) << r.cdp << " " << std::setw(8) << r.cm << "\n";
    }
    return os.str();
}

FlightLogSummary parse_ardupilot_param_cpp(const std::string &param_text) {
    FlightLogSummary res;
    res.format = "ArduPilot_Param";
    std::istringstream iss(param_text);
    std::string line;
    while (std::getline(iss, line)) {
        if (line.empty() || line[0] == '#' || line[0] == '/') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream ls(line);
        std::string key;
        double val = 0.0;
        if (ls >> key >> val) {
            res.params[key] = val;
        }
    }
    res.samples = static_cast<int>(res.params.size());
    res.roll_p = res.params.count("ATC_RAT_RLL_P") ? res.params["ATC_RAT_RLL_P"] : (res.params.count("MC_ROLLRATE_P") ? res.params["MC_ROLLRATE_P"] : 0.0);
    res.pitch_p = res.params.count("ATC_RAT_PIT_P") ? res.params["ATC_RAT_PIT_P"] : (res.params.count("MC_PITCHRATE_P") ? res.params["MC_PITCHRATE_P"] : 0.0);
    res.yaw_p = res.params.count("ATC_RAT_YAW_P") ? res.params["ATC_RAT_YAW_P"] : (res.params.count("MC_YAWRATE_P") ? res.params["MC_YAWRATE_P"] : 0.0);
    res.valid = !res.params.empty();
    return res;
}

FlightLogSummary parse_flight_telemetry_csv_cpp(const std::string &csv_text) {
    FlightLogSummary res;
    std::istringstream iss(csv_text);
    std::string line;
    std::vector<std::string> headers;
    auto split_line = [](const std::string &ln) {
        std::vector<std::string> out;
        std::string cur;
        for (char c : ln) {
            if (c == ',') { out.push_back(cur); cur.clear(); }
            else if (c != '"' && c != '\r' && c != '\n') cur.push_back(c);
        }
        out.push_back(cur);
        return out;
    };

    while (std::getline(iss, line)) {
        if (line.empty()) continue;
        if (headers.empty() && (line.find("loopIteration") != std::string::npos || line.find("timestamp") != std::string::npos || line.find("alt") != std::string::npos)) {
            headers = split_line(line);
            res.format = (line.find("loopIteration") != std::string::npos) ? "Betaflight_Blackbox" : "PX4_ArduPilot_CSV";
            break;
        }
    }
    if (headers.empty()) return res;

    int t_idx = -1, alt_idx = -1, vbat_idx = -1;
    for (int i = 0; i < static_cast<int>(headers.size()); ++i) {
        const auto &h = headers[i];
        if (h.find("time") != std::string::npos) t_idx = i;
        if (h == "alt" || h.find("gyroADC[0]") != std::string::npos) alt_idx = i;
        if (h.find("vbat") != std::string::npos) vbat_idx = i;
    }

    double t_first = -1.0, t_last = 0.0;
    res.min_vbat_v = 1e9;
    while (std::getline(iss, line)) {
        if (line.empty()) continue;
        const auto cols = split_line(line);
        if (cols.size() < headers.size()) continue;
        ++res.samples;
        if (t_idx >= 0) {
            try {
                const double t = std::stod(cols[t_idx]);
                if (t_first < 0.0) t_first = t;
                t_last = t;
            } catch (...) {}
        }
        if (alt_idx >= 0) {
            try { res.max_alt_or_gyro = std::max(res.max_alt_or_gyro, std::abs(std::stod(cols[alt_idx]))); } catch (...) {}
        }
        if (vbat_idx >= 0) {
            try {
                const double vb = std::stod(cols[vbat_idx]);
                if (vb > 1.0) res.min_vbat_v = std::min(res.min_vbat_v, vb);
            } catch (...) {}
        }
    }
    if (res.min_vbat_v > 1e8) res.min_vbat_v = 0.0;
    if (res.samples >= 2 && t_first >= 0.0 && t_last > t_first) {
        const double span_raw = t_last - t_first;
        const bool is_us = (res.format == "Betaflight_Blackbox") || (span_raw > 1e4);
        res.duration_s = is_us ? (span_raw * 1e-6) : span_raw;
        if (res.duration_s > 0.0) res.loop_rate_hz = (res.samples - 1) / res.duration_s;
    }
    res.valid = res.samples > 0;
    return res;
}

std::string export_paraview_pvd_cpp(const std::vector<std::pair<double, std::string>> &timesteps_and_files) {
    std::ostringstream os;
    os << "<?xml version=\"1.0\"?>\n"
       << "<VTKFile type=\"Collection\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
       << "  <Collection>\n";
    os << std::fixed << std::setprecision(6);
    for (const auto &[t, f] : timesteps_and_files) {
        os << "    <DataSet timestep=\"" << t << "\" group=\"\" part=\"0\" file=\"" << f << "\"/>\n";
    }
    os << "  </Collection>\n</VTKFile>\n";
    return os.str();
}

} // namespace lab
