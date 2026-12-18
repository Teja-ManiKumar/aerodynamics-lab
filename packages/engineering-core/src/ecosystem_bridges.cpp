#include "lab/ecosystem_bridges.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace lab {
namespace {

// Escaping for UTF-8 XML text and double-quoted attributes.
std::string xml_text(const std::string &value) {
    std::string out;
    for (unsigned char ch : value) {
        switch (ch) {
        case '&': out += "&amp;"; break;
        case '<': out += "&lt;"; break;
        case '>': out += "&gt;"; break;
        case '"': out += "&quot;"; break;
        default:
            if (ch < 0x20) return {};
            out += static_cast<char>(ch);
        }
    }
    return out;
}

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
    const auto title = xml_text(name);
    if ((!name.empty() && title.empty()) || !std::isfinite(area) || !std::isfinite(sweep_deg) ||
        !std::isfinite(prop_diameter_m)) return {};
    os.imbue(std::locale::classic());
    os << std::setprecision(std::numeric_limits<double>::max_digits10)
       << "<?xml version=\"1.0\"?>\n<Vsp_Geometry>\n  <Version>5</Version>\n  <Vehicle>\n"
       << "    <ParmContainer><Name>" << title << "</Name></ParmContainer>\n"
       << "    <Geom>\n      <GeomBase><Name>MainWing</Name><TypeName>Wing</TypeName></GeomBase>\n"
       << "      <ParmContainer><WingGeom><TotalSpan Value=\"" << wingspan_m << "\"/><TotalArea Value=\"" << area << "\"/></WingGeom>\n"
       << "      <XSecCurve><Sweep Value=\"" << sweep_deg << "\"/><Root_Chord Value=\"" << root_chord_m
       << "\"/><Tip_Chord Value=\"" << tip_chord_m << "\"/></XSecCurve></ParmContainer>\n    </Geom>\n"
       << "    <Geom>\n      <GeomBase><Name>MainProp</Name><TypeName>Propeller</TypeName></GeomBase>\n"
       << "      <ParmContainer><PropGeom><Diameter Value=\"" << prop_diameter_m << "\"/><NumBlade Value=\"2\"/></PropGeom></ParmContainer>\n    </Geom>\n"
       << "  </Vehicle>\n</Vsp_Geometry>\n";
    return os.str();
}

namespace {
std::string trim_field(const std::string &s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    return s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
}

bool read_number(const std::string &token, double &value) {
    std::istringstream input(token);
    input.imbue(std::locale::classic());
    return (input >> value) && input.eof() && std::isfinite(value);
}

bool supported_polar_row(const XfoilPolarRow &r) {
    return std::isfinite(r.alpha_deg) && std::isfinite(r.cl) && std::isfinite(r.cd) &&
           std::isfinite(r.cdp) && std::isfinite(r.cm) && r.cd > 0 && std::isfinite(r.cl / r.cd);
}
} // namespace

XfoilPolarSummary parse_xfoil_polar_cpp(const std::string &pol_text) {
    XfoilPolarSummary res;
    std::istringstream iss(pol_text);
    std::string line;
    std::vector<std::string> columns;
    while (std::getline(iss, line)) {
        const std::string s = trim_field(line);
        if (s.empty() || s.starts_with("--")) continue;
        if (s.starts_with("Calculated polar for:")) {
            res.airfoil = trim_field(s.substr(s.find(':') + 1));
            continue;
        }
        // XFOIL also writes the Reynolds exponent as three tokens, e.g. "1.5 e 6".
        if (s.starts_with("Mach") || s.starts_with("Re ") || s.starts_with("Re=")) {
            auto header = s;
            std::replace(header.begin(), header.end(), '=', ' ');
            std::istringstream fields(header);
            std::string key, token;
            while (fields >> key) {
                if (key != "Mach" && key != "Re") continue;
                if (!(fields >> token)) return {};
                if (key == "Re") {
                    fields >> std::ws;
                    if (fields.peek() == 'e' || fields.peek() == 'E') {
                        fields.get();
                        std::string exponent;
                        if (!(fields >> exponent)) return {};
                        token += "e" + exponent;
                    }
                    if (!read_number(token, res.reynolds) || res.reynolds <= 0) return {};
                } else if (!read_number(token, res.mach) || res.mach < 0) return {};
            }
            continue;
        }
        if (s.starts_with("alpha ")) {
            std::istringstream labels(s);
            std::string label;
            columns.clear();
            while (labels >> label) columns.push_back(label);
            if (columns.size() < 3 || columns[0] != "alpha" || columns[1] != "CL" || columns[2] != "CD") return {};
            continue;
        }
        if (s.starts_with("1 1 Reynolds") || s.find("Reynolds number") != std::string::npos) continue;
        if (s.find_first_of("+-0123456789.") != 0 && !s.starts_with("nan") && !s.starts_with("NaN") && !s.starts_with("inf") && !s.starts_with("Inf")) continue;
        std::istringstream fields(s);
        XfoilPolarRow row;
        std::string token;
        std::vector<double> values;
        while (fields >> token) {
            double value;
            if (!read_number(token, value)) return {};
            values.push_back(value);
        }
        if (columns.empty()) columns = {"alpha", "CL", "CD", "CDp", "CM"};
        if (values.size() < columns.size()) return {};
        row.alpha_deg = values[0];
        row.cl = values[1];
        row.cd = values[2];
        row.cdp = row.cm = std::numeric_limits<double>::quiet_NaN();
        for (size_t i = 3; i < columns.size(); ++i) {
            if (columns[i] == "CDp") row.cdp = values[i];
            if (columns[i] == "CM") row.cm = values[i];
        }
        if (row.cd <= 0 || !std::isfinite(row.cl / row.cd)) return {};
        if (res.rows.empty() || row.cl > res.cl_max) {
            res.cl_max = row.cl;
            res.alpha_at_cl_max_deg = row.alpha_deg;
        }
        if (res.rows.empty() || row.cd < res.cd_min) res.cd_min = row.cd;
        if (res.rows.empty() || row.cl / row.cd > res.ld_max) res.ld_max = row.cl / row.cd;
        res.rows.push_back(row);
    }
    res.valid = !res.rows.empty();
    return res;
}

std::string format_xfoil_polar_cpp(const std::string &name, double mach, double reynolds, const std::vector<XfoilPolarRow> &rows) {
    if (!std::isfinite(mach) || mach < 0 || !std::isfinite(reynolds) || reynolds <= 0 ||
        name.find_first_of("\r\n") != std::string::npos || rows.empty()) return {};
    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << std::setprecision(std::numeric_limits<double>::max_digits10)
       << " Calculated polar for: " << name << "\n\n"
       << " Mach = " << mach << "  Re = " << reynolds << "\n\n"
       << "  alpha    CL        CD       CDp       CM\n"
       << " ------ -------- --------- --------- --------\n";
    for (const auto &r : rows) {
        if (!supported_polar_row(r)) return {};
        os << " " << r.alpha_deg << " " << r.cl << " " << r.cd << " " << r.cdp << " " << r.cm << "\n";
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
    // Decoded numeric CSV subset. Never estimate the time unit from the span.
    FlightLogSummary res;
    std::istringstream iss(csv_text);
    std::string line;
    std::vector<std::string> headers;
    auto split = [](const std::string &ln) {
        std::vector<std::string> out;
        std::istringstream input(ln);
        std::string cell;
        while (std::getline(input, cell, ',')) {
            cell = trim_field(cell);
            if (cell.size() >= 2 && cell.front() == '"' && cell.back() == '"')
                cell = trim_field(cell.substr(1, cell.size() - 2));
            if (cell.empty() || cell.find('"') != std::string::npos) return std::vector<std::string>{};
            out.push_back(cell);
        }
        if (ln.ends_with(',')) out.clear();
        return out;
    };
    while (std::getline(iss, line)) {
        line = trim_field(line);
        if (line.empty() || line.starts_with('#')) continue;
        headers = split(line);
        if (headers.empty()) return {};
        if (std::find(headers.begin(), headers.end(), "loopIteration") != headers.end() ||
            std::any_of(headers.begin(), headers.end(), [](const std::string &h) {
                return h == "timestamp" || h == "time_s" || h == "TimeUS" || h == "time (us)";
            })) break;
        headers.clear(); // Blackbox metadata preamble.
    }
    if (headers.size() < 2) return {};
    const bool blackbox = std::find(headers.begin(), headers.end(), "loopIteration") != headers.end();
    res.format = blackbox ? "Betaflight_Blackbox" : "PX4_ArduPilot_CSV";
    int clock = -1, signal = -1, battery = -1;
    double scale = 1.0;
    for (int i = 0; i < static_cast<int>(headers.size()); ++i) {
        const auto &h = headers[i];
        if (std::count(headers.begin(), headers.end(), h) != 1) return {};
        if (h == "timestamp" || h == "TimeUS" || h == "time_s" || h == "time (us)" || (blackbox && h == "time")) {
            if (clock >= 0) return {};
            clock = i;
            scale = h == "time_s" ? 1.0 : 1e-6;
        }
        if (blackbox ? h == "gyroADC[0]" : (h == "alt" || h == "Alt" || h == "altitude_m")) signal = i;
        if (h == "vbatLatest (V)" || h == "vbat_v") battery = i;
    }
    if (clock < 0) return {};
    double first = 0, last = 0;
    while (std::getline(iss, line)) {
        line = trim_field(line);
        if (line.empty()) continue;
        const auto cols = split(line);
        if (cols.size() != headers.size()) return {};
        double t = 0;
        if (!read_number(cols[clock], t) || t < 0 || (res.samples && t <= last)) return {};
        if (!res.samples) first = t;
        last = t;
        double value;
        if (signal >= 0) {
            if (!read_number(cols[signal], value)) return {};
            if (!res.samples || std::abs(value) > res.max_alt_or_gyro) res.max_alt_or_gyro = std::abs(value);
        }
        if (battery >= 0) {
            if (!read_number(cols[battery], value) || value < 0) return {};
            if (!res.samples || value < res.min_vbat_v) res.min_vbat_v = value;
        }
        ++res.samples;
    }
    if (res.samples < 2) return {};
    res.duration_s = (last - first) * scale;
    if (!(res.duration_s > 0) || !std::isfinite(res.duration_s)) return {};
    res.loop_rate_hz = (res.samples - 1) / res.duration_s;
    res.valid = std::isfinite(res.loop_rate_hz);
    return res;
}

std::string export_paraview_pvd_cpp(const std::vector<std::pair<double, std::string>> &timesteps_and_files) {
    std::ostringstream os;
    os << "<?xml version=\"1.0\"?>\n"
       << "<VTKFile type=\"Collection\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
       << "  <Collection>\n";
    os.imbue(std::locale::classic());
    os << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (const auto &[t, f] : timesteps_and_files) {
        const auto file = xml_text(f);
        if (!std::isfinite(t) || file.empty()) return {};
        os << "    <DataSet timestep=\"" << t << "\" group=\"\" part=\"0\" file=\"" << file << "\"/>\n";
    }
    os << "  </Collection>\n</VTKFile>\n";
    return os.str();
}

} // namespace lab
