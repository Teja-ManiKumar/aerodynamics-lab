#include "freeform_sketch_cad.hpp"
#include "ui_drag.hpp"
#include "cad_mesh_builder.hpp"
#include "lab/engineering_document.hpp"
#include "lab/thermal_physics.hpp"

#include "imgui.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <type_traits>
#include <unordered_map>

namespace aerolab {
namespace {

constexpr float kPiF = 3.14159265358979323846f;

std::array<float, 3> v3_sub(std::array<float, 3> a, std::array<float, 3> b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
std::array<float, 3> v3_add(std::array<float, 3> a, std::array<float, 3> b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
std::array<float, 3> v3_scale(std::array<float, 3> a, float s) {
    return {a[0] * s, a[1] * s, a[2] * s};
}
float v3_dot(std::array<float, 3> a, std::array<float, 3> b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
std::array<float, 3> v3_cross(std::array<float, 3> a, std::array<float, 3> b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
std::array<float, 3> v3_norm(std::array<float, 3> v) {
    const float l = std::sqrt(v3_dot(v, v));
    return l > 1e-7f ? std::array<float, 3>{v[0] / l, v[1] / l, v[2] / l} : std::array<float, 3>{0.0f, 0.0f, 1.0f};
}

WorkplaneSpec make_workplane_from_normal(int face_id, std::array<float, 3> origin, std::array<float, 3> normal) {
    WorkplaneSpec wp;
    wp.preset = (face_id >= 0) ? "FACE" : "XY";
    wp.picked_face_id = face_id;
    wp.origin_m = origin;
    wp.normal = v3_norm(normal);
    const std::array<float, 3> ref = (std::abs(wp.normal[2]) < 0.9f) ? std::array<float, 3>{0, 0, 1} : std::array<float, 3>{0, 1, 0};
    wp.u_axis = v3_norm(v3_cross(ref, wp.normal));
    wp.v_axis = v3_norm(v3_cross(wp.normal, wp.u_axis));
    return wp;
}

bool solve_linear_system(std::vector<double> A, std::vector<double> b, std::vector<double> &x, int n) {
    x.assign(n, 0.0);
    for (int col = 0; col < n; ++col) {
        int piv = col;
        double best = std::abs(A[col * n + col]);
        for (int row = col + 1; row < n; ++row) {
            if (std::abs(A[row * n + col]) > best) {
                best = std::abs(A[row * n + col]);
                piv = row;
            }
        }
        if (best < 1e-12) return false;
        if (piv != col) {
            for (int j = col; j < n; ++j) std::swap(A[col * n + j], A[piv * n + j]);
            std::swap(b[col], b[piv]);
        }
        const double inv = 1.0 / A[col * n + col];
        for (int row = col + 1; row < n; ++row) {
            const double f = A[row * n + col] * inv;
            for (int j = col; j < n; ++j) A[row * n + j] -= f * A[col * n + j];
            b[row] -= f * b[col];
        }
    }
    for (int row = n - 1; row >= 0; --row) {
        double sum = b[row];
        for (int j = row + 1; j < n; ++j) sum -= A[row * n + j] * x[j];
        x[row] = sum / A[row * n + row];
    }
    return true;
}

int matrix_rank(std::vector<double> J, int m, int n) {
    if (m <= 0 || n <= 0) return 0;
    // Row-equilibrated column-pivoted Householder QR for scale-free CAD Jacobian rank.
    std::vector<std::vector<double>> rows;
    rows.reserve(m);
    for (int i = 0; i < m; ++i) {
        double rn2 = 0.0;
        for (int j = 0; j < n; ++j) {
            const double v = J[static_cast<std::size_t>(i) * n + j];
            rn2 += v * v;
        }
        if (rn2 > 1e-24) {
            const double inv = 1.0 / std::sqrt(rn2);
            std::vector<double> r(n);
            for (int j = 0; j < n; ++j) r[j] = J[static_cast<std::size_t>(i) * n + j] * inv;
            rows.push_back(std::move(r));
        }
    }
    const int mr = static_cast<int>(rows.size());
    if (mr == 0) return 0;
    // Work on columns for Householder QR: matrix M of shape (mr x n) stored as n columns of length mr.
    std::vector<std::vector<double>> cols(n, std::vector<double>(mr, 0.0));
    for (int i = 0; i < mr; ++i) {
        for (int j = 0; j < n; ++j) cols[j][i] = rows[i][j];
    }
    int rank = 0;
    const int k_max = std::min(mr, n);
    for (int k = 0; k < k_max; ++k) {
        int piv = k;
        double best_n2 = 0.0;
        for (int j = k; j < n; ++j) {
            double c2 = 0.0;
            for (int i = k; i < mr; ++i) c2 += cols[j][i] * cols[j][i];
            if (c2 > best_n2) {
                best_n2 = c2;
                piv = j;
            }
        }
        if (best_n2 < 1e-12) break;
        if (piv != k) std::swap(cols[k], cols[piv]);
        double norm_x = std::sqrt(best_n2);
        std::vector<double> u(mr - k, 0.0);
        for (int i = k; i < mr; ++i) u[i - k] = cols[k][i];
        u[0] += (u[0] >= 0.0) ? norm_x : -norm_x;
        double u2 = 0.0;
        for (double v : u) u2 += v * v;
        if (u2 > 1e-24) {
            const double scale = 2.0 / u2;
            for (int j = k; j < n; ++j) {
                double dot = 0.0;
                for (int i = k; i < mr; ++i) dot += u[i - k] * cols[j][i];
                for (int i = k; i < mr; ++i) cols[j][i] -= scale * dot * u[i - k];
            }
        }
        ++rank;
    }
    return rank;
}

const char *constraint_kind_str(FreeformConstraintKind k) {
    switch (k) {
    case FreeformConstraintKind::Horizontal: return "horizontal";
    case FreeformConstraintKind::Vertical: return "vertical";
    case FreeformConstraintKind::Length: return "length";
    case FreeformConstraintKind::Radius: return "radius";
    case FreeformConstraintKind::Fixed: return "fixed";
    case FreeformConstraintKind::Coincident: return "coincident";
    case FreeformConstraintKind::Perpendicular: return "perpendicular";
    case FreeformConstraintKind::Parallel: return "parallel";
    case FreeformConstraintKind::Tangent: return "tangent";
    case FreeformConstraintKind::Equal: return "equal";
    case FreeformConstraintKind::Distance: return "distance";
    case FreeformConstraintKind::Collinear: return "collinear";
    case FreeformConstraintKind::Symmetric: return "symmetric";
    case FreeformConstraintKind::Concentric: return "concentric";
    case FreeformConstraintKind::Midpoint: return "midpoint";
    case FreeformConstraintKind::Angle: return "angle";
    case FreeformConstraintKind::CurvatureG3: return "curvature_g3";
    }
    return "length";
}

const char *op_kind_str(FreeformOpKind k) {
    switch (k) {
    case FreeformOpKind::ExtrudeBoss: return "extrude_boss";
    case FreeformOpKind::ExtrudeCut: return "extrude_cut";
    case FreeformOpKind::Revolve: return "revolve";
    case FreeformOpKind::Loft: return "loft";
    case FreeformOpKind::Fillet: return "fillet";
    case FreeformOpKind::Chamfer: return "chamfer";
    case FreeformOpKind::Shell: return "shell";
    case FreeformOpKind::Sweep: return "sweep";
    case FreeformOpKind::AeroLoft: return "aero_loft";
    case FreeformOpKind::TwistedLoft: return "twisted_loft";
    case FreeformOpKind::SubdivShell: return "subdiv_shell";
    case FreeformOpKind::DirectPushPull: return "direct_push_pull";
    case FreeformOpKind::SheetMetalFlange: return "sheet_metal_flange";
    case FreeformOpKind::WeldmentFrame: return "weldment_frame";
    case FreeformOpKind::MirrorSolid: return "mirror_solid";
    case FreeformOpKind::LinearPattern3d: return "linear_pattern_3d";
    }
    return "extrude_boss";
}

const char *op_label_str(FreeformOpKind k) {
    switch (k) {
    case FreeformOpKind::ExtrudeBoss: return "Extrude Boss";
    case FreeformOpKind::ExtrudeCut: return "Extrude Cut";
    case FreeformOpKind::Revolve: return "Revolve";
    case FreeformOpKind::Loft: return "Loft";
    case FreeformOpKind::Fillet: return "Fillet";
    case FreeformOpKind::Chamfer: return "Chamfer";
    case FreeformOpKind::Shell: return "Shell";
    case FreeformOpKind::Sweep: return "Sweep";
    case FreeformOpKind::AeroLoft: return "Aero Loft";
    case FreeformOpKind::TwistedLoft: return "Twisted Loft";
    case FreeformOpKind::SubdivShell: return "Subdiv Cage";
    case FreeformOpKind::DirectPushPull: return "Push/Pull";
    case FreeformOpKind::SheetMetalFlange: return "Sheet Flange";
    case FreeformOpKind::WeldmentFrame: return "Weld Frame";
    case FreeformOpKind::MirrorSolid: return "Mirror Body";
    case FreeformOpKind::LinearPattern3d: return "Pattern 3D";
    }
    return "Feature";
}

std::string make_next_id(const FreeformSketchState &sk, char prefix) {
    int idx = static_cast<int>(sk.entities.size());
    for (;;) {
        std::string cand = std::string(1, prefix) + std::to_string(idx++);
        bool used = false;
        for (const auto &e : sk.entities) {
            if (e.id == cand) { used = true; break; }
        }
        if (!used) return cand;
    }
}

void write_sketch_json(std::ostringstream &oss, const FreeformSketchState &sk, const WorkplaneSpec &wp, int indent = 4) {
    std::string pad(indent, ' ');
    oss << pad << "\"workplane\": {\n"
        << pad << "  \"preset\": \"" << wp.preset << "\",\n"
        << pad << "  \"face_id\": " << wp.picked_face_id << ",\n"
        << pad << "  \"face_topo_id\": \"" << wp.face_topo_id << "\",\n"
        << pad << "  \"origin_m\": [" << wp.origin_m[0] << ", " << wp.origin_m[1] << ", " << wp.origin_m[2] << "],\n"
        << pad << "  \"normal\": [" << wp.normal[0] << ", " << wp.normal[1] << ", " << wp.normal[2] << "],\n"
        << pad << "  \"u_axis\": [" << wp.u_axis[0] << ", " << wp.u_axis[1] << ", " << wp.u_axis[2] << "]\n"
        << pad << "},\n";
    oss << pad << "\"entities\": [\n";
    for (std::size_t i = 0; i < sk.entities.size(); ++i) {
        const auto &e = sk.entities[i];
        oss << pad << "  {\"id\": \"" << e.id << "\", \"construction\": " << (e.construction ? "true" : "false") << ", ";
        if (e.kind == FreeformEntityKind::Line) {
            oss << "\"kind\": \"line\", \"p0\": [" << e.x0 << ", " << e.y0 << "], \"p1\": [" << e.x1 << ", " << e.y1 << "]";
        } else if (e.kind == FreeformEntityKind::Circle) {
            oss << "\"kind\": \"circle\", \"center\": [" << e.x0 << ", " << e.y0 << "], \"radius\": " << e.radius;
        } else if (e.kind == FreeformEntityKind::Arc) {
            oss << "\"kind\": \"arc\", \"center\": [" << e.x0 << ", " << e.y0 << "], \"radius\": " << e.radius
                << ", \"start_deg\": " << e.start_deg << ", \"end_deg\": " << e.end_deg;
        } else if (e.kind == FreeformEntityKind::Slot) {
            oss << "\"kind\": \"slot\", \"center\": [" << e.x0 << ", " << e.y0 << "], \"length_m\": " << e.x1
                << ", \"width_m\": " << e.width_m << ", \"angle_deg\": " << e.start_deg;
        } else if (e.kind == FreeformEntityKind::Polygon) {
            oss << "\"kind\": \"polygon\", \"center\": [" << e.x0 << ", " << e.y0 << "], \"radius_m\": " << e.radius
                << ", \"sides\": " << std::max(3, e.sides) << ", \"rotation_deg\": " << e.start_deg;
        } else {
            oss << "\"kind\": \"spline\", \"closed\": " << (e.closed ? "true" : "false") << ", \"points\": [";
            for (std::size_t k = 0; k < e.spline_pts.size(); ++k) {
                oss << "[" << e.spline_pts[k][0] << ", " << e.spline_pts[k][1] << "]" << (k + 1 < e.spline_pts.size() ? ", " : "");
            }
            oss << "]";
        }
        oss << "}" << (i + 1 < sk.entities.size() ? "," : "") << "\n";
    }
    oss << pad << "],\n" << pad << "\"constraints\": [\n";
    for (std::size_t i = 0; i < sk.constraints.size(); ++i) {
        const auto &c = sk.constraints[i];
        oss << pad << "  {\"kind\": \"" << constraint_kind_str(c.kind) << "\", \"a\": \"" << c.a << "\"";
        if (!c.b.empty()) oss << ", \"b\": \"" << c.b << "\"";
        if (!c.axis.empty()) oss << ", \"axis\": \"" << c.axis << "\"";
        oss << ", \"pt_a\": " << c.pt_a << ", \"pt_b\": " << c.pt_b
            << ", \"value\": " << c.value << ", \"target_xy\": [" << c.target_x << ", " << c.target_y << "]}"
            << (i + 1 < sk.constraints.size() ? "," : "") << "\n";
    }
    oss << pad << "]\n";
}

} // namespace

void detach_picked_face(CustomPartParams &part) {
    // A face index belongs to the input solid. Keep the geometric plane and
    // the feature's own input reference, never the index on the new solid.
    part.picked_face_id = -1;
    for (auto *plane : {&part.active_workplane, &part.freeform_sketch.workplane}) {
        plane->picked_face_id = -1;
        plane->face_topo_id.clear();
    }
}

void init_default_freeform_sketch(CustomPartParams &part) {
    // An empty working sketch is intentional after Clear. Existing feature
    // sketches belong to the history and must survive the next frame.
    if (!part.freeform_sketch.entities.empty() || !part.freeform_features.empty()) return;
    part.sketch_kind = SketchShapeKind::FreeformBrep;
    part.freeform_mode = true;
    part.active_workplane = make_workplane_from_normal(-1, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f});
    part.active_workplane.preset = "XY";

    FreeformSketchState sk;
    sk.workplane = part.active_workplane;
    sk.entities = {
        {"l0", FreeformEntityKind::Line, false, true, -0.05f, -0.04f, 0.05f, -0.04f},
        {"l1", FreeformEntityKind::Line, false, true,  0.05f, -0.04f, 0.05f,  0.04f},
        {"l2", FreeformEntityKind::Line, false, true,  0.05f,  0.04f, -0.05f, 0.04f},
        {"l3", FreeformEntityKind::Line, false, true, -0.05f,  0.04f, -0.05f, -0.04f},
    };
    sk.constraints = {
        {FreeformConstraintKind::Fixed, "l0", "", 0, 0, 0.0f, -0.05f, -0.04f},
        {FreeformConstraintKind::Coincident, "l0", "l1", 1, 0, 0.0f},
        {FreeformConstraintKind::Coincident, "l1", "l2", 1, 0, 0.0f},
        {FreeformConstraintKind::Coincident, "l2", "l3", 1, 0, 0.0f},
        {FreeformConstraintKind::Coincident, "l3", "l0", 1, 0, 0.0f},
        {FreeformConstraintKind::Horizontal, "l0", "", 0, 0, 0.0f},
        {FreeformConstraintKind::Perpendicular, "l0", "l1", 0, 0, 0.0f},
        {FreeformConstraintKind::Parallel, "l0", "l2", 0, 0, 0.0f},
        {FreeformConstraintKind::Perpendicular, "l2", "l3", 0, 0, 0.0f},
        {FreeformConstraintKind::Length, "l0", "", 0, 0, 0.100f},
        {FreeformConstraintKind::Length, "l1", "", 0, 0, 0.080f},
    };
    solve_sketch_constraints_cpp(sk);
    part.freeform_sketch = sk;

    if (part.freeform_features.empty()) {
        FreeformCadFeature f0;
        f0.op = FreeformOpKind::ExtrudeBoss;
        f0.depth_m = 0.036f;
        f0.sketch = sk;
        part.freeform_features.push_back(std::move(f0));
    }
}

const char *tapered_body_shell_input_error(const CustomPartParams &part) {
    if (part.sketch_kind != SketchShapeKind::CustomBodyShell)
        return "Select Custom Body Shell first.";
    if (!std::isfinite(part.length_m) || !std::isfinite(part.width_m) || !std::isfinite(part.thickness_m) ||
        part.length_m < 0.001f || part.width_m < 0.001f || part.thickness_m < 0.0001f)
        return "Shell requires at least 1 mm length and diameter and 0.1 mm radial wall thickness.";
    if (0.31f * part.width_m - part.thickness_m < 0.0001f)
        return "Reduce radial wall thickness to leave a radius of at least 0.1 mm at the narrow end.";
    return nullptr;
}

bool author_tapered_body_shell(CustomPartParams &part) {
    if (tapered_body_shell_input_error(part)) return false;
    const float radius = 0.5f * part.width_m;
    const auto length = part.length_m;
    const auto wall = part.thickness_m;
    // Revolve a closed axial section about world X. Both end openings and
    // both surfaces belong to the profile so the worker builds one solid.
    const std::array<std::array<float, 2>, 8> section{{
        {-0.50f*length, 0.70f*radius}, {-0.25f*length, 0.94f*radius},
        { 0.22f*length,       radius}, { 0.50f*length, 0.62f*radius},
        { 0.50f*length, 0.62f*radius-wall}, { 0.22f*length, radius-wall},
        {-0.25f*length, 0.94f*radius-wall}, {-0.50f*length, 0.70f*radius-wall}
    }};
    FreeformSketchState sketch;
    for (std::size_t i = 0; i < section.size(); ++i) {
        const auto &a = section[i];
        const auto &b = section[(i+1) % section.size()];
        sketch.entities.push_back({"shell_section_" + std::to_string(i), FreeformEntityKind::Line,
                                   false, true, a[0], a[1], b[0], b[1]});
        const auto j = (i+1) % section.size();
        sketch.constraints.push_back({FreeformConstraintKind::Coincident, "shell_section_" + std::to_string(i),
                                       "shell_section_" + std::to_string(j), 1, 0, 0.0f});
    }
    FreeformCadFeature feature;
    feature.op = FreeformOpKind::Revolve;
    feature.angle_deg = 360.0f;
    part.picked_face_id = -1;
    part.sketch_kind = SketchShapeKind::FreeformBrep;
    part.freeform_mode = true;
    part.revolve_360 = false;
    part.active_workplane = sketch.workplane;
    part.freeform_sketch = std::move(sketch);
    // The feature uses the working sketch so edits can rebuild the same shell.
    part.freeform_features = {std::move(feature)};
    return true;
}

static float propeller_hub_radius(const CustomPartParams &part) {
    return std::max(0.07f * part.length_m, 0.85f * part.width_m);
}

const char *pitched_propeller_input_error(const CustomPartParams &part, float pitch_deg, float twist_deg) {
    if (part.sketch_kind != SketchShapeKind::CustomPropeller)
        return "Select Custom Propeller first.";
    if (!std::isfinite(part.length_m) || !std::isfinite(part.width_m) || !std::isfinite(part.thickness_m) ||
        part.length_m < 0.02f || part.width_m < 0.002f || part.thickness_m < 0.001f ||
        part.width_m > 0.20f * part.length_m)
        return "Use at least 20 mm diameter, 2 mm root chord, and 1 mm hub length. Chord may be up to one fifth of diameter.";
    if (!std::isfinite(pitch_deg) || !std::isfinite(twist_deg) ||
        std::abs(pitch_deg) > 36.0f || std::abs(pitch_deg + twist_deg) > 36.0f)
        return "Root and tip section angles must be between -36 and 36 degrees.";
    if (part.circular_pattern_count < 1 || part.circular_pattern_count > 6)
        return "Choose two to six blades.";
    const float bore = part.hole_radius_m;
    if (!std::isfinite(bore) || bore < 0.0f || (bore > 0.0f && bore <= 0.00005f) ||
        bore > 0.45f * propeller_hub_radius(part))
        return "Use zero bore or a bore radius above 0.05 mm and within 45% of the hub radius.";
    return nullptr;
}

PropellerLoftProfile propeller_loft_profile(const CustomPartParams &part, float pitch_deg, float twist_deg) {
    const float hub_radius = propeller_hub_radius(part);
    const float root_radius = 0.55f * hub_radius;
    const float tip_radius = part.length_m * 0.5f;
    const float angle = pitch_deg * std::acos(-1.0f) / 180.0f;
    const float tip_angle = (pitch_deg + twist_deg) * std::acos(-1.0f) / 180.0f;
    std::vector<std::array<float, 2>> section;
    float tangential_extent = 0.0f;
    for (const auto &p : sample_naca4_airfoil("4412", 8)) {
        const float x = (p.x - 0.5f) * part.width_m;
        const float z = p.z * part.width_m;
        const float tangential = x * std::cos(angle) - z * std::sin(angle);
        section.push_back({tangential, x * std::sin(angle) + z * std::cos(angle)});
        const float tip_tangential = x * std::cos(tip_angle) - z * std::sin(tip_angle);
        tangential_extent = std::max(tangential_extent, std::abs(tip_tangential));
    }
    const float tip_offset = tangential_extent * PropellerLoftProfile::tip_scale;
    const float tip_station = std::sqrt(tip_radius * tip_radius - tip_offset * tip_offset);
    return {hub_radius, root_radius, tip_station, std::move(section)};
}

bool author_pitched_propeller(CustomPartParams &part, float pitch_deg, float twist_deg) {
    if (pitched_propeller_input_error(part, pitch_deg, twist_deg)) return false;
    const auto [hub_radius, root_radius, tip_station, section] = propeller_loft_profile(part, pitch_deg, twist_deg);

    FreeformSketchState hub;
    hub.workplane.origin_m[2] = -0.5f * part.thickness_m;
    hub.entities = {{"propeller_hub", FreeformEntityKind::Circle, false, true, 0, 0, 0, 0, hub_radius}};
    FreeformCadFeature boss;
    boss.op = FreeformOpKind::ExtrudeBoss;
    boss.depth_m = part.thickness_m;
    std::vector<FreeformCadFeature> features;
    features.push_back(boss);

    // Each closed pitched profile starts inside the hub. It lofts along a
    // radial workplane normal before the CAD worker fuses it to the hub.
    const int count = part.propeller_blades();
    for (int blade = 0; blade < count; ++blade) {
        const float azimuth = 2.0f * std::acos(-1.0f) * blade / count;
        const float c = std::cos(azimuth), s = std::sin(azimuth);
        FreeformCadFeature loft;
        if (twist_deg == 0.0f) {
            loft.op = FreeformOpKind::Loft;
        } else {
            loft.op = FreeformOpKind::TwistedLoft;
            loft.angle_deg = twist_deg;
        }
        loft.loft_offset_m = tip_station - root_radius;
        loft.loft_scale = PropellerLoftProfile::tip_scale;
        auto &plane = loft.sketch.workplane;
        plane.preset = "CUSTOM";
        plane.origin_m = {root_radius*c, root_radius*s, 0};
        plane.normal = {c, s, 0};
        plane.u_axis = {s == 0.0f ? 0.0f : -s, c, 0};
        plane.v_axis = {0, 0, 1};
        for (std::size_t i = 0; i < section.size(); ++i) {
            const auto &a = section[i];
            const auto &b = section[(i+1) % section.size()];
            loft.sketch.entities.push_back({"blade_section_" + std::to_string(i), FreeformEntityKind::Line,
                                            false, true, a[0], a[1], b[0], b[1]});
        }
        features.push_back(std::move(loft));
    }
    if (part.hole_radius_m > 0.0f) {
        FreeformCadFeature bore;
        bore.op = FreeformOpKind::ExtrudeCut;
        bore.depth_m = 1.25f * part.thickness_m;
        bore.sketch.workplane.origin_m[2] = 0.55f * part.thickness_m;
        bore.sketch.entities = {{"shaft_bore", FreeformEntityKind::Circle, false, true, 0, 0, 0, 0,
                                part.hole_radius_m}};
        features.push_back(std::move(bore));
    }
    part.picked_face_id = -1;
    part.sketch_kind = SketchShapeKind::FreeformBrep;
    part.freeform_mode = true;
    part.revolve_360 = false;
    part.active_workplane = hub.workplane;
    part.freeform_sketch = std::move(hub);
    part.freeform_features = std::move(features);
    return true;
}

bool solve_sketch_constraints_cpp(FreeformSketchState &sketch) {
    const auto backup_entities = sketch.entities;
    std::unordered_map<std::string, std::size_t> by_id;
    std::vector<int> var_start(sketch.entities.size());
    std::vector<double> q;
    for (std::size_t i = 0; i < sketch.entities.size(); ++i) {
        by_id[sketch.entities[i].id] = i;
        var_start[i] = static_cast<int>(q.size());
        const auto &e = sketch.entities[i];
        if (e.kind == FreeformEntityKind::Line) {
            q.push_back(e.x0); q.push_back(e.y0); q.push_back(e.x1); q.push_back(e.y1);
        } else if (e.kind == FreeformEntityKind::Circle) {
            q.push_back(e.x0); q.push_back(e.y0); q.push_back(std::max(0.0005f, e.radius));
        } else if (e.kind == FreeformEntityKind::Arc) {
            q.push_back(e.x0); q.push_back(e.y0); q.push_back(std::max(0.0005f, e.radius));
            q.push_back(e.start_deg); q.push_back(e.end_deg);
        } else if (e.kind == FreeformEntityKind::Slot) {
            q.push_back(e.x0); q.push_back(e.y0); q.push_back(std::max(0.002f, e.x1)); q.push_back(std::max(0.001f, e.width_m));
        } else if (e.kind == FreeformEntityKind::Polygon) {
            q.push_back(e.x0); q.push_back(e.y0); q.push_back(std::max(0.001f, e.radius));
        } else {
            for (const auto &pt : e.spline_pts) {
                q.push_back(pt[0]); q.push_back(pt[1]);
            }
        }
    }
    const int n_vars = static_cast<int>(q.size());
    auto get_pt = [&](const std::vector<double> &qv, const std::string &id, int pt_idx) -> std::pair<double, double> {
        const auto it = by_id.find(id);
        if (it == by_id.end()) return {0.0, 0.0};
        const std::size_t ei = it->second;
        const int s = var_start[ei];
        const auto &e = sketch.entities[ei];
        if (e.kind == FreeformEntityKind::Line) {
            return (pt_idx == 1) ? std::make_pair(qv[s + 2], qv[s + 3]) : std::make_pair(qv[s], qv[s + 1]);
        }
        if (e.kind == FreeformEntityKind::Circle || e.kind == FreeformEntityKind::Slot || e.kind == FreeformEntityKind::Polygon) {
            return {qv[s], qv[s + 1]};
        }
        if (e.kind == FreeformEntityKind::Arc) {
            if (pt_idx == 0) return {qv[s], qv[s + 1]};
            const double ang = (pt_idx == 1 ? qv[s + 3] : qv[s + 4]) * (3.14159265358979323846 / 180.0);
            return {qv[s] + qv[s + 2] * std::cos(ang), qv[s + 1] + qv[s + 2] * std::sin(ang)};
        }
        if (e.spline_pts.empty()) return {0.0, 0.0};
        const int k = std::clamp(pt_idx, 0, static_cast<int>(e.spline_pts.size()) - 1);
        return {qv[s + 2 * k], qv[s + 2 * k + 1]};
    };

    auto eval_res = [&](const std::vector<double> &qv) -> std::vector<double> {
        std::vector<double> r;
        for (const auto &c : sketch.constraints) {
            const auto ia = by_id.find(c.a);
            if (ia == by_id.end()) continue;
            const int sa = var_start[ia->second];
            const auto &ea = sketch.entities[ia->second];
            const auto ib = !c.b.empty() ? by_id.find(c.b) : by_id.end();
            switch (c.kind) {
            case FreeformConstraintKind::Horizontal:
                if (ea.kind == FreeformEntityKind::Line) r.push_back(qv[sa + 3] - qv[sa + 1]);
                break;
            case FreeformConstraintKind::Vertical:
                if (ea.kind == FreeformEntityKind::Line) r.push_back(qv[sa + 2] - qv[sa]);
                break;
            case FreeformConstraintKind::Length:
                if (ea.kind == FreeformEntityKind::Line)
                    r.push_back(std::hypot(qv[sa + 2] - qv[sa], qv[sa + 3] - qv[sa + 1]) - c.value);
                break;
            case FreeformConstraintKind::Radius:
                if (ea.kind == FreeformEntityKind::Circle || ea.kind == FreeformEntityKind::Arc)
                    r.push_back(qv[sa + 2] - c.value);
                break;
            case FreeformConstraintKind::Fixed: {
                const auto [px, py] = get_pt(qv, c.a, c.pt_a);
                r.push_back(px - c.target_x);
                r.push_back(py - c.target_y);
                break;
            }
            case FreeformConstraintKind::Coincident:
                if (ib != by_id.end()) {
                    const auto [ax, ay] = get_pt(qv, c.a, c.pt_a);
                    const auto [bx, by] = get_pt(qv, c.b, c.pt_b);
                    r.push_back(ax - bx);
                    r.push_back(ay - by);
                }
                break;
            case FreeformConstraintKind::Distance:
                if (ib != by_id.end()) {
                    const auto [ax, ay] = get_pt(qv, c.a, c.pt_a);
                    const auto [bx, by] = get_pt(qv, c.b, c.pt_b);
                    r.push_back(std::hypot(bx - ax, by - ay) - c.value);
                }
                break;
            case FreeformConstraintKind::Perpendicular:
                if (ib != by_id.end() && ea.kind == FreeformEntityKind::Line && sketch.entities[ib->second].kind == FreeformEntityKind::Line) {
                    const int sb = var_start[ib->second];
                    const double dxa = qv[sa + 2] - qv[sa], dya = qv[sa + 3] - qv[sa + 1];
                    const double dxb = qv[sb + 2] - qv[sb], dyb = qv[sb + 3] - qv[sb + 1];
                    const double dn = std::max(1e-9, std::hypot(dxa, dya) * std::hypot(dxb, dyb));
                    r.push_back((dxa * dxb + dya * dyb) / dn);
                }
                break;
            case FreeformConstraintKind::Parallel:
                if (ib != by_id.end() && ea.kind == FreeformEntityKind::Line && sketch.entities[ib->second].kind == FreeformEntityKind::Line) {
                    const int sb = var_start[ib->second];
                    const double dxa = qv[sa + 2] - qv[sa], dya = qv[sa + 3] - qv[sa + 1];
                    const double dxb = qv[sb + 2] - qv[sb], dyb = qv[sb + 3] - qv[sb + 1];
                    const double dn = std::max(1e-9, std::hypot(dxa, dya) * std::hypot(dxb, dyb));
                    r.push_back((dxa * dyb - dya * dxb) / dn);
                }
                break;
            case FreeformConstraintKind::Equal:
                if (ib != by_id.end()) {
                    const int sb = var_start[ib->second];
                    const auto &eb = sketch.entities[ib->second];
                    if (ea.kind == FreeformEntityKind::Line && eb.kind == FreeformEntityKind::Line) {
                        r.push_back(std::hypot(qv[sa + 2] - qv[sa], qv[sa + 3] - qv[sa + 1]) -
                                    std::hypot(qv[sb + 2] - qv[sb], qv[sb + 3] - qv[sb + 1]));
                    } else if ((ea.kind == FreeformEntityKind::Circle || ea.kind == FreeformEntityKind::Arc) &&
                               (eb.kind == FreeformEntityKind::Circle || eb.kind == FreeformEntityKind::Arc)) {
                        r.push_back(qv[sa + 2] - qv[sb + 2]);
                    }
                }
                break;
            case FreeformConstraintKind::Tangent:
                if (ib != by_id.end()) {
                    const auto &eb = sketch.entities[ib->second];
                    int sl = -1, sc = -1;
                    if (ea.kind == FreeformEntityKind::Line && (eb.kind == FreeformEntityKind::Circle || eb.kind == FreeformEntityKind::Arc)) {
                        sl = sa; sc = var_start[ib->second];
                    } else if (eb.kind == FreeformEntityKind::Line && (ea.kind == FreeformEntityKind::Circle || ea.kind == FreeformEntityKind::Arc)) {
                        sl = var_start[ib->second]; sc = sa;
                    }
                    if (sl >= 0 && sc >= 0) {
                        const double x0 = qv[sl], y0 = qv[sl + 1], x1 = qv[sl + 2], y1 = qv[sl + 3];
                        const double cx = qv[sc], cy = qv[sc + 1], rad = qv[sc + 2];
                        const double seg = std::max(1e-9, std::hypot(x1 - x0, y1 - y0));
                        const double dist = std::abs((x1 - x0) * (y0 - cy) - (x0 - cx) * (y1 - y0)) / seg;
                        r.push_back(dist - std::abs(rad));
                    }
                }
                break;
            case FreeformConstraintKind::Collinear:
                if (ib != by_id.end() && ea.kind == FreeformEntityKind::Line && sketch.entities[ib->second].kind == FreeformEntityKind::Line) {
                    const int sb = var_start[ib->second];
                    const double dxa = qv[sa + 2] - qv[sa], dya = qv[sa + 3] - qv[sa + 1];
                    const double dxb = qv[sb + 2] - qv[sb], dyb = qv[sb + 3] - qv[sb + 1];
                    const double la = std::max(1e-9, std::hypot(dxa, dya)), lb = std::max(1e-9, std::hypot(dxb, dyb));
                    const double uxa = dxa / la, uya = dya / la, uxb = dxb / lb, uyb = dyb / lb;
                    r.push_back(uxa * uyb - uya * uxb);
                    r.push_back(uxa * (qv[sb + 1] - qv[sa + 1]) - uya * (qv[sb] - qv[sa]));
                }
                break;
            case FreeformConstraintKind::Symmetric:
                if (ib != by_id.end()) {
                    const auto iax = by_id.find(c.axis);
                    if (iax != by_id.end() && sketch.entities[iax->second].kind == FreeformEntityKind::Line) {
                        const int sax = var_start[iax->second];
                        const auto [ax, ay] = get_pt(qv, c.a, c.pt_a);
                        const auto [bx, by] = get_pt(qv, c.b, c.pt_b);
                        const double ux = qv[sax + 2] - qv[sax], uy = qv[sax + 3] - qv[sax + 1];
                        const double lax = std::max(1e-9, std::hypot(ux, uy));
                        const double tx = ux / lax, ty = uy / lax, nx = -ty, ny = tx;
                        r.push_back((ax - bx) * tx + (ay - by) * ty);
                        r.push_back((0.5 * (ax + bx) - qv[sax]) * nx + (0.5 * (ay + by) - qv[sax + 1]) * ny);
                    }
                }
                break;
            case FreeformConstraintKind::Concentric:
                if (ib != by_id.end()) {
                    const auto [ax, ay] = get_pt(qv, c.a, 0);
                    const auto [bx, by] = get_pt(qv, c.b, 0);
                    r.push_back(ax - bx);
                    r.push_back(ay - by);
                }
                break;
            case FreeformConstraintKind::Midpoint:
                if (ib != by_id.end() && sketch.entities[ib->second].kind == FreeformEntityKind::Line) {
                    const int sb = var_start[ib->second];
                    const auto [ax, ay] = get_pt(qv, c.a, c.pt_a);
                    r.push_back(ax - 0.5 * (qv[sb] + qv[sb + 2]));
                    r.push_back(ay - 0.5 * (qv[sb + 1] + qv[sb + 3]));
                }
                break;
            case FreeformConstraintKind::Angle:
                if (ib != by_id.end() && ea.kind == FreeformEntityKind::Line && sketch.entities[ib->second].kind == FreeformEntityKind::Line) {
                    const int sb = var_start[ib->second];
                    const double dxa = qv[sa + 2] - qv[sa], dya = qv[sa + 3] - qv[sa + 1];
                    const double dxb = qv[sb + 2] - qv[sb], dyb = qv[sb + 3] - qv[sb + 1];
                    const double la = std::max(1e-9, std::hypot(dxa, dya)), lb = std::max(1e-9, std::hypot(dxb, dyb));
                    const double rad = static_cast<double>(c.value) * (3.14159265358979323846 / 180.0);
                    const double ct = std::cos(rad), st = std::sin(rad);
                    const double rxa = (dxa / la) * ct - (dya / la) * st, rya = (dxa / la) * st + (dya / la) * ct;
                    r.push_back(rxa * (dyb / lb) - rya * (dxb / lb));
                }
                break;
            case FreeformConstraintKind::CurvatureG3:
                if (ib != by_id.end() && ea.kind == FreeformEntityKind::Spline && ea.spline_pts.size() >= 4 &&
                    sketch.entities[ib->second].kind == FreeformEntityKind::Line) {
                    const int sb = var_start[ib->second];
                    const int npts = static_cast<int>(ea.spline_pts.size());
                    const int ps = (c.pt_a == 0) ? sa : sa + 2 * (npts - 2);
                    const int pn = (c.pt_a == 0) ? sa + 2 : sa + 2 * (npts - 1);
                    const int p2 = (c.pt_a == 0) ? sa + 4 : sa + 2 * (npts - 3);
                    const double dxa = qv[pn] - qv[ps], dya = qv[pn + 1] - qv[ps + 1];
                    const double dxb = qv[sb + 2] - qv[sb], dyb = qv[sb + 3] - qv[sb + 1];
                    const double la = std::max(1e-9, std::hypot(dxa, dya)), lb = std::max(1e-9, std::hypot(dxb, dyb));
                    const double uxb = dxb / lb, uyb = dyb / lb;
                    r.push_back((dxa / la) * uyb - (dya / la) * uxb);
                    r.push_back((qv[p2] - qv[ps]) * (-uyb) + (qv[p2 + 1] - qv[ps + 1]) * uxb);
                }
                break;
            }
        }
        return r;
    };

    double max_r = 0.0;
    int rank = 0;
    int n_eq = 0;
    bool has_zero_row = false;
    auto compute_jacobian = [&](const std::vector<double> &qv, int m) -> std::vector<double> {
        std::vector<double> J(static_cast<std::size_t>(m) * n_vars, 0.0);
        constexpr double h = 1e-7;
        for (int j = 0; j < n_vars; ++j) {
            auto qp = qv;
            auto qm = qv;
            qp[j] += h;
            qm[j] -= h;
            const auto rp = eval_res(qp);
            const auto rm = eval_res(qm);
            for (int i = 0; i < m; ++i) J[i * n_vars + j] = (rp[i] - rm[i]) / (2.0 * h);
        }
        return J;
    };
    if (n_vars > 0 && !sketch.constraints.empty()) {
        double lam = 1e-5;
        for (int it = 0; it < 40; ++it) {
            const auto r = eval_res(q);
            if (r.empty()) break;
            const int m = static_cast<int>(r.size());
            double norm2 = 0.0;
            max_r = 0.0;
            for (double v : r) { norm2 += v * v; max_r = std::max(max_r, std::abs(v)); }
            if (max_r < 1e-9) break;

            const auto J = compute_jacobian(q, m);
            std::vector<double> A(static_cast<std::size_t>(n_vars) * n_vars, 0.0), b(n_vars, 0.0), dq;
            for (int row = 0; row < n_vars; ++row) {
                A[row * n_vars + row] = lam;
                for (int i = 0; i < m; ++i) {
                    b[row] -= J[i * n_vars + row] * r[i];
                    for (int col = 0; col < n_vars; ++col) {
                        A[row * n_vars + col] += J[i * n_vars + row] * J[i * n_vars + col];
                    }
                }
            }
            if (!solve_linear_system(std::move(A), std::move(b), dq, n_vars)) break;
            auto qn = q;
            for (int j = 0; j < n_vars; ++j) qn[j] += dq[j];
            for (std::size_t i = 0; i < sketch.entities.size(); ++i) {
                if (sketch.entities[i].kind == FreeformEntityKind::Circle || sketch.entities[i].kind == FreeformEntityKind::Arc) {
                    qn[var_start[i] + 2] = std::max(0.0005, qn[var_start[i] + 2]);
                }
            }
            const auto rn = eval_res(qn);
            double norm2_n = 0.0;
            for (double v : rn) norm2_n += v * v;
            if (norm2_n <= norm2 + 1e-16) {
                q = std::move(qn);
                lam = std::max(1e-8, lam * 0.5);
            } else {
                lam = std::min(1e3, lam * 4.0);
            }
        }
        const auto rf = eval_res(q);
        n_eq = static_cast<int>(rf.size());
        max_r = 0.0;
        for (double v : rf) max_r = std::max(max_r, std::abs(v));
        if (!rf.empty()) {
            const int m = static_cast<int>(rf.size());
            auto Jf = compute_jacobian(q, m);
            for (int i = 0; i < m; ++i) {
                double rn2 = 0.0;
                for (int j = 0; j < n_vars; ++j) rn2 += Jf[i * n_vars + j] * Jf[i * n_vars + j];
                if (rn2 <= 1e-18) has_zero_row = true;
            }
            rank = matrix_rank(std::move(Jf), m, n_vars);
        }
    }

    const bool ok = (n_eq == 0) || (max_r < 2e-4);
    const int redundant = std::max(0, n_eq - rank);
    const int dof = std::max(0, n_vars - rank);
    sketch.max_residual = max_r;
    sketch.redundant_constraints = redundant;
    sketch.dof = dof;
    if (ok && !(n_eq > 0 && (rank == 0 || has_zero_row))) {
        for (std::size_t i = 0; i < sketch.entities.size(); ++i) {
            const int s = var_start[i];
            auto &e = sketch.entities[i];
            if (e.kind == FreeformEntityKind::Line) {
                e.x0 = static_cast<float>(q[s]); e.y0 = static_cast<float>(q[s + 1]);
                e.x1 = static_cast<float>(q[s + 2]); e.y1 = static_cast<float>(q[s + 3]);
            } else if (e.kind == FreeformEntityKind::Circle) {
                e.x0 = static_cast<float>(q[s]); e.y0 = static_cast<float>(q[s + 1]);
                e.radius = static_cast<float>(q[s + 2]);
            } else if (e.kind == FreeformEntityKind::Arc) {
                e.x0 = static_cast<float>(q[s]); e.y0 = static_cast<float>(q[s + 1]);
                e.radius = static_cast<float>(q[s + 2]);
                e.start_deg = static_cast<float>(q[s + 3]); e.end_deg = static_cast<float>(q[s + 4]);
            } else if (e.kind == FreeformEntityKind::Slot) {
                e.x0 = static_cast<float>(q[s]); e.y0 = static_cast<float>(q[s + 1]);
                e.x1 = static_cast<float>(q[s + 2]); e.width_m = static_cast<float>(q[s + 3]);
            } else if (e.kind == FreeformEntityKind::Polygon) {
                e.x0 = static_cast<float>(q[s]); e.y0 = static_cast<float>(q[s + 1]);
                e.radius = static_cast<float>(q[s + 2]);
            } else {
                for (std::size_t k = 0; k < e.spline_pts.size(); ++k) {
                    e.spline_pts[k][0] = static_cast<float>(q[s + 2 * k]);
                    e.spline_pts[k][1] = static_cast<float>(q[s + 2 * k + 1]);
                }
            }
        }
        sketch.converged = true;
        sketch.preserved_last_valid_on_fail = false;
        if (n_eq > 0 && dof == 0 && redundant > 0) {
            sketch.constraint_status = SketchConstraintStatus::RedundantlyConstrained;
            sketch.solver_diagnostic = "Compatibly over-constrained (0 DOF, " + std::to_string(redundant) + " redundant)";
        } else if (n_eq > 0 && dof == 0) {
            sketch.constraint_status = SketchConstraintStatus::FullyConstrained;
            sketch.solver_diagnostic = "Fully constrained (0 DOF)";
        } else {
            sketch.constraint_status = SketchConstraintStatus::UnderConstrained;
            sketch.solver_diagnostic = "Under-constrained (" + std::to_string(dof) + " DOF)";
        }
    } else {
        // Preserve last valid sketch geometry when constraints conflict or are singular.
        sketch.entities = backup_entities;
        sketch.converged = false;
        sketch.preserved_last_valid_on_fail = true;
        if (rank == 0 || has_zero_row) {
            sketch.constraint_status = SketchConstraintStatus::Singular;
            sketch.solver_diagnostic = "Singular constraint Jacobian (degenerate geometry or rank 0); last valid sketch preserved";
        } else {
            sketch.constraint_status = SketchConstraintStatus::Inconsistent;
            sketch.solver_diagnostic = "Inconsistent / conflicting constraints (residual=" + std::to_string(max_r) + "); last valid sketch preserved";
        }
    }
    return sketch.converged;
}

PickedFaceResult pick_face_under_cursor(const GeneratedCADScene &scene, const FreeformBrepCache &brep,
                                        const CameraOrbitState &cam, ViewportLayout layout, int vp_w, int vp_h,
                                        float local_mx, float local_my) {
    PickedFaceResult out;
    if (vp_w <= 2 || vp_h <= 2 || scene.indices.size() < 3) return out;
    if (layout != ViewportLayout::Single3D) return out;

    const float yaw = cam.yaw_deg * kPiF / 180.0f;
    const float pitch = std::clamp(cam.pitch_deg, -85.0f, 85.0f) * kPiF / 180.0f;
    const std::array<float, 3> eye{
        cam.target_m[0] + cam.distance_m * std::cos(pitch) * std::cos(yaw),
        cam.target_m[1] + cam.distance_m * std::cos(pitch) * std::sin(yaw),
        cam.target_m[2] + cam.distance_m * std::sin(pitch),
    };
    const auto f = v3_norm(v3_sub(cam.target_m, eye));
    const auto s = v3_norm(v3_cross(f, {0.0f, 0.0f, 1.0f}));
    const auto u = v3_cross(s, f);
    const float aspect = static_cast<float>(vp_w) / static_cast<float>(vp_h);
    const float tan_hy = std::tan(42.0f * 0.5f * kPiF / 180.0f);
    const float tan_hx = tan_hy * aspect;
    const float ndc_x = 2.0f * (local_mx / static_cast<float>(vp_w)) - 1.0f;
    const float ndc_y = 1.0f - 2.0f * (local_my / static_cast<float>(vp_h));
    const auto ray_d = v3_norm(v3_add(v3_add(f, v3_scale(s, ndc_x * tan_hx)), v3_scale(u, ndc_y * tan_hy)));

    float best_t = 1e9f;
    std::size_t best_tri = 0;
    std::array<float, 3> best_n{0.0f, 0.0f, 1.0f};
    const std::size_t n_tris = scene.indices.size() / 3;
    for (std::size_t ti = 0; ti < n_tris; ++ti) {
        const auto &v0 = scene.vertices[scene.indices[3 * ti + 0]];
        const auto &v1 = scene.vertices[scene.indices[3 * ti + 1]];
        const auto &v2 = scene.vertices[scene.indices[3 * ti + 2]];
        const std::array<float, 3> p0{v0.px, v0.py, v0.pz}, p1{v1.px, v1.py, v1.pz}, p2{v2.px, v2.py, v2.pz};
        const auto e1 = v3_sub(p1, p0), e2 = v3_sub(p2, p0);
        const auto pvec = v3_cross(ray_d, e2);
        const float det = v3_dot(e1, pvec);
        if (std::abs(det) < 1e-8f) continue;
        const float inv_det = 1.0f / det;
        const auto tvec = v3_sub(eye, p0);
        const float bu = v3_dot(tvec, pvec) * inv_det;
        if (bu < 0.0f || bu > 1.0f) continue;
        const auto qvec = v3_cross(tvec, e1);
        const float bv = v3_dot(ray_d, qvec) * inv_det;
        if (bv < 0.0f || bu + bv > 1.0f) continue;
        const float t = v3_dot(e2, qvec) * inv_det;
        if (t > 0.02f && t < best_t) {
            best_t = t;
            best_tri = ti;
            best_n = v3_norm(v3_cross(e1, e2));
            if (v3_dot(best_n, ray_d) > 0.0f) best_n = v3_scale(best_n, -1.0f);
        }
    }
    if (best_t > 1e8f) return out;
    out.hit = true;
    out.hit_pos_m = v3_add(eye, v3_scale(ray_d, best_t));
    if (best_tri < scene.tri_face_ids.size() && scene.tri_face_ids[best_tri] >= 0) {
        out.face_id = scene.tri_face_ids[best_tri];
        for (const auto &fm : brep.faces) {
            if (fm.face_id == out.face_id) {
                out.workplane.preset = "FACE";
                out.workplane.picked_face_id = out.face_id;
                out.workplane.face_topo_id = fm.topo_id;
                out.workplane.origin_m = fm.center_m;
                out.workplane.normal = fm.normal;
                out.workplane.u_axis = fm.u_axis;
                out.workplane.v_axis = fm.v_axis;
                return out;
            }
        }
    }
    out.face_id = static_cast<int>(best_tri);
    out.workplane = make_workplane_from_normal(-1, out.hit_pos_m, best_n);
    out.workplane.preset = "FACE";
    return out;
}

std::string build_freeform_cad_payload_json(const CustomPartParams &part, const std::filesystem::path &mesh_out_path,
                                            const std::filesystem::path &export_dir,
                                            std::uint64_t design_rev_hash) {
    std::ostringstream oss;
    oss << "{\n"
        << "  \"part_name\": " << lab::json::serialize_jcs(part.part_name) << ",\n"
        << "  \"design_rev_hash\": " << design_rev_hash << ",\n"
        << "  \"density_kg_m3\": " << part.density_kg_m3 << ",\n"
        << "  \"density_source\": " << lab::json::serialize_jcs(part.density_source()) << ",\n"
        << "  \"material_name\": " << lab::json::serialize_jcs(part.material_name) << ",\n"
        << "  \"mesh_out_path\": \"" << mesh_out_path.generic_string() << "\",\n"
        << "  \"export_dir\": \"" << export_dir.generic_string() << "\",\n"
        << "  \"features\": [\n";
    for (std::size_t fi = 0; fi < part.freeform_features.size(); ++fi) {
        const auto &ft = part.freeform_features[fi];
        const bool face_edit = ft.op == FreeformOpKind::DirectPushPull || ft.op == FreeformOpKind::Shell;
        const auto &sk = ft.sketch.entities.empty() && !face_edit ? part.freeform_sketch : ft.sketch;
        const auto &wp = sk.workplane.normal[0] == 0.0f && sk.workplane.normal[1] == 0.0f && sk.workplane.normal[2] == 0.0f
                             ? part.active_workplane
                             : sk.workplane;
        oss << "    {\n"
            << "      \"op\": \"" << op_kind_str(ft.op) << "\",\n"
            << "      \"suppressed\": " << (ft.suppressed ? "true" : "false") << ",\n"
            << "      \"symmetric\": " << (ft.symmetric ? "true" : "false") << ",\n"
            << "      \"depth_m\": " << ft.depth_m << ",\n"
            << "      \"angle_deg\": " << ft.angle_deg << ",\n"
            << "      \"radius_m\": " << ft.radius_m << ",\n"
            << "      \"distance_m\": " << ft.radius_m << ",\n"
            << "      \"thickness_m\": " << ft.radius_m << ",\n"
            << "      \"loft_offset_m\": " << ft.loft_offset_m << ",\n"
            << "      \"loft_scale\": " << ft.loft_scale << ",\n"
            << "      \"k_factor\": " << ft.k_factor << ",\n"
            << "      \"flange_length_m\": " << ft.flange_length_m << ",\n"
            << "      \"plane\": \"" << ft.mirror_plane << "\",\n"
            << "      \"count\": " << ft.pattern_count << ",\n"
            << "      \"dx_m\": " << ft.pattern_step_m[0] << ",\n"
            << "      \"dy_m\": " << ft.pattern_step_m[1] << ",\n"
            << "      \"dz_m\": " << ft.pattern_step_m[2] << ",\n";
        if (ft.op == FreeformOpKind::Fillet || ft.op == FreeformOpKind::Chamfer) {
            oss << "      \"edge_indices\": [";
        } else {
            oss << "      \"face_indices\": [";
        }
        for (std::size_t ti = 0; ti < ft.target_indices.size(); ++ti) {
            oss << ft.target_indices[ti] << (ti + 1 < ft.target_indices.size() ? ", " : "");
        }
        oss << "],\n      \"workplane\": {\n"
            << "        \"preset\": \"" << wp.preset << "\",\n"
            << "        \"face_id\": " << wp.picked_face_id << ",\n"
            << "        \"face_topo_id\": \"" << wp.face_topo_id << "\",\n"
            << "        \"origin_m\": [" << wp.origin_m[0] << ", " << wp.origin_m[1] << ", " << wp.origin_m[2] << "],\n"
            << "        \"normal\": [" << wp.normal[0] << ", " << wp.normal[1] << ", " << wp.normal[2] << "],\n"
            << "        \"u_axis\": [" << wp.u_axis[0] << ", " << wp.u_axis[1] << ", " << wp.u_axis[2] << "]\n"
            << "      },\n"
            << "      \"sketch\": {\n";
        write_sketch_json(oss, sk, wp, 8);
        oss << "      }\n"
            << "    }" << (fi + 1 < part.freeform_features.size() ? "," : "") << "\n";
    }
    oss << "  ]\n}\n";
    return oss.str();
}

namespace {
std::vector<double> parse_number_array_section(const std::string &text, const std::string &key) {
    std::vector<double> nums;
    const auto kpos = text.find("\"" + key + "\"");
    if (kpos == std::string::npos) return nums;
    const auto lb = text.find('[', kpos);
    if (lb == std::string::npos) return nums;
    int depth = 0;
    std::size_t end_pos = text.size();
    for (std::size_t i = lb; i < text.size(); ++i) {
        if (text[i] == '[') ++depth;
        else if (text[i] == ']') {
            --depth;
            if (depth == 0) { end_pos = i; break; }
        }
    }
    const char *p = text.c_str() + lb;
    const char *pend = text.c_str() + end_pos;
    while (p < pend) {
        if ((*p >= '0' && *p <= '9') || *p == '-' || *p == '.') {
            char *next_p = nullptr;
            double v = std::strtod(p, &next_p);
            if (next_p > p) {
                nums.push_back(v);
                p = next_p;
                continue;
            }
        }
        ++p;
    }
    return nums;
}

std::string read_str_field(const std::string &obj, const char *key, const char *def_val = "") {
    const std::string pat = std::string("\"") + key + "\"";
    const auto kp = obj.find(pat);
    if (kp == std::string::npos) return def_val;
    const auto col = obj.find(':', kp + pat.size());
    if (col == std::string::npos) return def_val;
    const auto q1 = obj.find('"', col + 1);
    if (q1 == std::string::npos) return def_val;
    const auto q2 = obj.find('"', q1 + 1);
    return (q2 != std::string::npos) ? obj.substr(q1 + 1, q2 - q1 - 1) : def_val;
}
} // namespace

bool restore_last_valid_brep_cache(FreeformBrepCache &cache) {
    if (!cache.last_valid_available || cache.last_valid_indices.empty()) return false;
    cache.vertices = cache.last_valid_vertices;
    cache.indices = cache.last_valid_indices;
    cache.tri_face_ids = cache.last_valid_tri_face_ids;
    cache.edges = cache.last_valid_edges;
    cache.faces = cache.last_valid_faces;
    cache.volume_m3 = cache.last_valid_volume_m3;
    cache.mass_kg = cache.last_valid_mass_kg;
    cache.cog_m = cache.last_valid_cog_m;
    cache.design_rev_hash = cache.last_valid_rev_hash;
    cache.healing_applied = cache.last_valid_healing_applied;
    cache.healing_disclosure = cache.last_valid_healing_disclosure;
    cache.failure_reason.clear();
    cache.failed_feature_id.clear();
    cache.has_occt_mesh = true;
    cache.occt_exact_brep = true;
    cache.validity_status = GeometryValidityStatus::ValidAuthoritative;
    cache.status_summary = "Restored last valid OCCT B-Rep (" + std::to_string(cache.faces.size()) + " faces, " +
                           std::to_string(cache.indices.size() / 3) + " tris)";
    return true;
}

namespace {
using lab::json::Value;

template<class T>
bool read_occt_vector(const Value *field, std::array<T, 3> &out) {
    const auto *values = field ? field->as_array() : nullptr;
    if (!values || values->size() != out.size()) return false;
    for (std::size_t i = 0; i < out.size(); ++i) {
        if constexpr (std::is_same_v<T, float>) {
            if (!(*values)[i].try_float(out[i])) return false;
        } else if (!(*values)[i].try_double(out[i])) return false;
    }
    return true;
}

bool read_occt_row(const Value &value, std::array<float, 6> &xyz, int &id) {
    const auto *row = value.as_array();
    if (!row || row->size() != 7 || !row->back().try_int(id) || id < 0) return false;
    for (std::size_t i = 0; i < xyz.size(); ++i) {
        if (!(*row)[i].try_float(xyz[i])) return false;
    }
    return true;
}

bool read_occt_tessellation(const Value &mesh, int face_count, FreeformBrepCache &cache) {
    const auto array = [&](const char *key) {
        const auto *field = mesh.find(key);
        return field ? field->as_array() : nullptr;
    };
    const auto *faces = array("faces");
    const auto *vertices = array("vertices");
    const auto *indices = array("indices");
    const auto *edges = array("edges");
    if (!faces || face_count <= 0 || faces->size() != static_cast<std::size_t>(face_count) ||
        !vertices || vertices->size() < 3 || !indices || indices->empty() ||
        indices->size() % 3 != 0 || !edges) return false;

    cache.faces.reserve(faces->size());
    for (const auto &item : *faces) {
        BrepFaceMeta face;
        const auto *id = item.find("face_id");
        const auto *topo = item.find("topo_id");
        if (!id || !id->try_int(face.face_id) || face.face_id != static_cast<int>(cache.faces.size()) ||
            !topo || topo->get_string().empty() ||
            !read_occt_vector(item.find("center_m"), face.center_m) ||
            !read_occt_vector(item.find("normal"), face.normal) ||
            !read_occt_vector(item.find("u_axis"), face.u_axis) ||
            !read_occt_vector(item.find("v_axis"), face.v_axis)) return false;
        face.topo_id = topo->get_string();
        if (const auto *kind = item.find("kind")) face.kind = kind->get_string();
        if (const auto *area = item.find("area_m2"); area && !area->try_double(face.area_m2)) return false;
        cache.faces.push_back(std::move(face));
    }

    std::vector<int> vertex_faces;
    vertex_faces.reserve(vertices->size());
    cache.vertices.reserve(vertices->size());
    std::array<float, 6> v{};
    int id = 0;
    for (const auto &vertex : *vertices) {
        if (!read_occt_row(vertex, v, id) || id >= face_count) return false;
        vertex_faces.push_back(id);
        cache.vertices.push_back({v[0], v[1], v[2], v[3], v[4], v[5], 0.76f, 0.82f, 0.90f, 0.0f});
    }
    cache.indices.reserve(indices->size());
    cache.tri_face_ids.reserve(indices->size() / 3);
    for (const auto &index : *indices) {
        if (!index.try_int(id) || id < 0 || static_cast<std::size_t>(id) >= vertices->size()) return false;
        // The worker tessellates one face at a time. All three vertices share its ID.
        if (cache.indices.size() % 3 == 0) cache.tri_face_ids.push_back(vertex_faces[id]);
        else if (vertex_faces[id] != cache.tri_face_ids.back()) return false;
        cache.indices.push_back(static_cast<std::uint32_t>(id));
    }
    cache.edges.reserve(edges->size() * 2);
    for (const auto &edge : *edges) {
        if (!read_occt_row(edge, v, id)) return false;
        cache.edges.push_back({v[0], v[1], v[2], 0.14f, 0.18f, 0.24f});
        cache.edges.push_back({v[3], v[4], v[5], 0.14f, 0.18f, 0.24f});
    }
    return true;
}
} // namespace

bool load_occt_mesh_json(const std::filesystem::path &mesh_json_path, FreeformBrepCache &cache,
                         const std::string &worker_failure) {
    FreeformBrepCache next;
    const auto fail = [&](const std::string &reason) {
        cache.last_attempted_rev_hash = next.design_rev_hash;
        cache.design_rev_hash = next.design_rev_hash;
        cache.has_occt_mesh = cache.occt_exact_brep = false;
        cache.validity_status = GeometryValidityStatus::Failed;
        cache.failure_reason = reason;
        cache.failed_feature_id = next.failed_feature_id;
        cache.vertices.clear();
        cache.indices.clear();
        cache.tri_face_ids.clear();
        cache.edges.clear();
        cache.faces.clear();
        cache.volume_m3 = cache.mass_kg = 0.0;
        cache.cog_m = {};
        cache.healing_applied = false;
        cache.healing_disclosure.clear();
        cache.ambiguous_topo_refs.clear();
        cache.unresolved_topo_refs.clear();
        cache.status_summary = "OCCT B-Rep Failed: " + reason +
                               (cache.last_valid_available ? " (prior valid solid invalidated pending rebuild/restore)" : "");
        return false;
    };
    if (!worker_failure.empty()) return fail(worker_failure);
    std::ifstream input(mesh_json_path, std::ios::binary);
    if (!input) return fail("Missing OCCT mesh payload");
    std::string error;
    const auto root = lab::json::parse(std::string(std::istreambuf_iterator<char>(input), {}), &error);
    if (!root || !root->is_object()) return fail("Invalid OCCT mesh payload: " + error);
    const auto label = [&](const char *key) {
        const auto *field = root->find(key);
        return field ? field->get_string() : std::string{};
    };
    const auto flag = [&](const char *key) {
        const auto *field = root->find(key);
        return field && field->get_bool();
    };
    const auto *revision = root->find("design_rev_hash");
    std::int64_t value = 0;
    if (revision && revision->try_i64(value) && value > 0) next.design_rev_hash = static_cast<std::uint64_t>(value);
    if (!flag("ok") || label("status") == "failed" || !label("error").empty()) {
        next.failed_feature_id = label("failed_feature");
        const auto stage = label("failed_stage");
        error = label("error");
        if (error.empty()) error = "Worker build failed";
        if (!stage.empty() && error.find(stage) == std::string::npos) error += " [stage=" + stage + "]";
        return fail(error);
    }
    if (!next.design_rev_hash) return fail("Missing or invalid OCCT design revision");
    if (!flag("brep_check_valid") || !flag("is_valid") || label("shape_topology_kind") != "SOLID")
        return fail("OCCT worker did not confirm a valid solid");
    const auto *volume = root->find("volume_m3");
    const auto *mass = root->find("mass_kg");
    if (!volume || !volume->try_double(next.volume_m3) || next.volume_m3 <= 0 ||
        !mass || !mass->try_double(next.mass_kg) || next.mass_kg <= 0 ||
        !read_occt_vector(root->find("center_of_mass_m"), next.cog_m))
        return fail("Invalid OCCT mass properties");
    const auto *mesh = root->find("tessellation");
    const auto *count = root->find("face_count");
    int face_count = 0;
    if (!mesh || !count || !count->try_int(face_count) || !read_occt_tessellation(*mesh, face_count, next))
        return fail("Invalid OCCT tessellation");

    next.healing_applied = flag("healing_applied");
    next.healing_disclosure = label("healing_summary");
    next.has_occt_mesh = next.occt_exact_brep = true;
    next.validity_status = GeometryValidityStatus::ValidAuthoritative;
    next.last_valid_rev_hash = next.last_attempted_rev_hash = next.design_rev_hash;
    next.last_valid_available = true;
    next.last_valid_vertices = next.vertices;
    next.last_valid_indices = next.indices;
    next.last_valid_tri_face_ids = next.tri_face_ids;
    next.last_valid_edges = next.edges;
    next.last_valid_faces = next.faces;
    next.last_valid_volume_m3 = next.volume_m3;
    next.last_valid_mass_kg = next.mass_kg;
    next.last_valid_cog_m = next.cog_m;
    next.last_valid_healing_applied = next.healing_applied;
    next.last_valid_healing_disclosure = next.healing_disclosure;
    next.status_summary = "OCCT B-Rep Ready (" + std::to_string(next.faces.size()) + " faces, " +
                          std::to_string(next.indices.size() / 3) + " tris)" +
                          (next.healing_applied ? " [HEALED]" : "");
    cache = std::move(next);
    return true;
}

std::string build_part_occt_cad_payload_json(const CustomPartParams &part, const std::filesystem::path &mesh_out_path,
                                             const std::filesystem::path &export_dir,
                                             std::uint64_t design_rev_hash) {
    if (part.freeform_mode && part.sketch_kind == SketchShapeKind::FreeformBrep &&
        (!part.freeform_features.empty() || !part.freeform_sketch.entities.empty())) {
        return build_freeform_cad_payload_json(part, mesh_out_path, export_dir, design_rev_hash);
    }

    CustomPartParams synth = part;
    synth.freeform_mode = true;
    synth.freeform_features.clear();
    synth.freeform_sketch = FreeformSketchState{};
    WorkplaneSpec wp = make_workplane_from_normal(-1, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f});
    wp.preset = "XY";
    synth.active_workplane = wp;

    if (part.parametric_input_error() || part.unavailable_exact_preset() ||
        (part.is_stadium() && part.circular_pattern_count != 1)) return {};
    const float w = part.is_stadium() ? part.width_m : std::max(0.01f, part.width_m);
    const float l = part.is_stadium() ? part.length_m : std::max(0.02f, part.length_m);
    const float t = part.is_stadium() ? part.thickness_m : std::max(0.003f, part.thickness_m);
    const float hr = part.is_stadium() ? part.hole_radius_m :
        std::max(0.0f, std::min(part.hole_radius_m, 0.45f * std::min(w, l)));

    FreeformCadFeature boss;
    boss.op = part.revolve_360 ? FreeformOpKind::Revolve : FreeformOpKind::ExtrudeBoss;
    boss.depth_m = t;
    boss.angle_deg = 360.0f;
    boss.sketch.workplane = wp;

    if (part.is_revolved_preset()) {
        // Workplane U is the axial coordinate along world Z; V is radius along X.
        // Revolve about U, keeping the complete rectangle away from the axis.
        wp.preset = "CUSTOM";
        wp.normal = {0.0f, 1.0f, 0.0f};
        wp.u_axis = {0.0f, 0.0f, 1.0f};
        wp.v_axis = {1.0f, 0.0f, 0.0f};
        boss.sketch.workplane = wp;
        const float ri = part.revolution_inner_radius_m();
        const float ro = part.revolution_outer_radius_m();
        boss.sketch.entities = {
            {"annulus_0", FreeformEntityKind::Line, false, true, 0.0f, ri, t, ri},
            {"annulus_1", FreeformEntityKind::Line, false, true, t, ri, t, ro},
            {"annulus_2", FreeformEntityKind::Line, false, true, t, ro, 0.0f, ro},
            {"annulus_3", FreeformEntityKind::Line, false, true, 0.0f, ro, 0.0f, ri},
        };
        synth.active_workplane = wp;
        synth.freeform_sketch = boss.sketch;
        synth.freeform_features.push_back(std::move(boss));
        return build_freeform_cad_payload_json(synth, mesh_out_path, export_dir, design_rev_hash);
    } else if (part.sketch_kind == SketchShapeKind::RoundedPlate) {
        FreeformSketchEntity s;
        s.id = "slot_profile";
        s.kind = l == w ? FreeformEntityKind::Circle : FreeformEntityKind::Slot;
        s.radius = w * 0.5f;
        s.x0 = 0.0f; s.y0 = 0.0f;
        s.x1 = l; s.width_m = w;
        s.start_deg = 0.0f;
        boss.sketch.entities.push_back(std::move(s));
    } else if (part.sketch_kind == SketchShapeKind::RingDuct) {
        FreeformSketchEntity outer;
        outer.id = "ring_outer";
        outer.kind = FreeformEntityKind::Circle;
        outer.x0 = 0.0f; outer.y0 = 0.0f;
        outer.radius = 0.5f * w;
        boss.sketch.entities.push_back(std::move(outer));
    } else if (part.sketch_kind == SketchShapeKind::HexMount) {
        FreeformSketchEntity hex;
        hex.id = "hex_profile";
        hex.kind = FreeformEntityKind::Polygon;
        hex.x0 = 0.0f; hex.y0 = 0.0f;
        hex.radius = 0.5f * w;
        hex.sides = 6;
        boss.sketch.entities.push_back(std::move(hex));
    } else if (part.sketch_kind == SketchShapeKind::AirfoilSection) {
        const auto profile = airfoil_rib_profile(part);
        if (profile.empty()) return {};
        for (std::size_t i = 0; i < profile.size(); ++i) {
            const auto &a = profile[i];
            const auto &b = profile[(i + 1) % profile.size()];
            boss.sketch.entities.push_back({"rib_" + std::to_string(i), FreeformEntityKind::Line,
                                            false, true, a[0], a[1], b[0], b[1]});
        }
    } else {
        const float hx = 0.5f * l, hy = 0.5f * w;
        boss.sketch.entities = {
            {"l0", FreeformEntityKind::Line, false, true, -hx, -hy,  hx, -hy},
            {"l1", FreeformEntityKind::Line, false, true,  hx, -hy,  hx,  hy},
            {"l2", FreeformEntityKind::Line, false, true,  hx,  hy, -hx,  hy},
            {"l3", FreeformEntityKind::Line, false, true, -hx,  hy, -hx, -hy},
        };
    }
    synth.freeform_sketch = boss.sketch;
    synth.freeform_features.push_back(std::move(boss));

    const bool airfoil_rib = part.sketch_kind == SketchShapeKind::AirfoilSection;
    const float cut_r = airfoil_rib ? part.hole_radius_m
                        : (part.sketch_kind == SketchShapeKind::RingDuct || part.is_radial_extrusion())
                              ? part.radial_bore_radius_m() : hr;
    if (cut_r > (part.is_stadium() || part.is_radial_extrusion() || airfoil_rib ? 0.0f : 1e-4f)) {
        FreeformCadFeature hole;
        hole.op = FreeformOpKind::ExtrudeCut;
        hole.depth_m = t * 1.25f;
        hole.sketch.workplane = wp;
        hole.sketch.workplane.origin_m = {0.0f, 0.0f, t * 1.05f};
        hole.sketch.entities = {
            {"center_hole", FreeformEntityKind::Circle, false, true, 0.0f, 0.0f, 0.0f, 0.0f, cut_r},
        };
        synth.freeform_features.push_back(std::move(hole));
    }

    return build_freeform_cad_payload_json(synth, mesh_out_path, export_dir, design_rev_hash);
}

std::string serialize_freeform_part_json(const CustomPartParams &part) {
    std::ostringstream oss;
    oss << std::setprecision(std::numeric_limits<float>::max_digits10);
    oss << "{\n"
        << "  \"freeform_mode\": " << (part.freeform_mode ? "true" : "false") << ",\n"
        << "  \"picked_face_id\": " << part.picked_face_id << ",\n"
        << "  \"freeform_sketch\": {\n";
    write_sketch_json(oss, part.freeform_sketch, part.active_workplane, 4);
    oss << "  },\n"
        << "  \"freeform_features\": [\n";
    for (std::size_t fi = 0; fi < part.freeform_features.size(); ++fi) {
        const auto &ft = part.freeform_features[fi];
        oss << "    {\n"
            << "      \"op\": \"" << op_kind_str(ft.op) << "\",\n"
            << "      \"suppressed\": " << (ft.suppressed ? "true" : "false") << ",\n"
            << "      \"symmetric\": " << (ft.symmetric ? "true" : "false") << ",\n"
            << "      \"depth_m\": " << ft.depth_m << ",\n"
            << "      \"angle_deg\": " << ft.angle_deg << ",\n"
            << "      \"radius_m\": " << ft.radius_m << ",\n"
            << "      \"loft_offset_m\": " << ft.loft_offset_m << ",\n"
            << "      \"loft_scale\": " << ft.loft_scale << ",\n"
            << "      \"k_factor\": " << ft.k_factor << ",\n"
            << "      \"flange_length_m\": " << ft.flange_length_m << ",\n"
            << "      \"plane\": \"" << ft.mirror_plane << "\",\n"
            << "      \"count\": " << ft.pattern_count << ",\n"
            << "      \"dx_m\": " << ft.pattern_step_m[0] << ",\n"
            << "      \"dy_m\": " << ft.pattern_step_m[1] << ",\n"
            << "      \"dz_m\": " << ft.pattern_step_m[2] << ",\n"
            << "      \"sketch\": {\n";
        write_sketch_json(oss, ft.sketch, ft.sketch.workplane, 8);
        oss << "      }\n"
            << "    }" << (fi + 1 < part.freeform_features.size() ? "," : "") << "\n";
    }
    oss << "  ]\n}";
    return oss.str();
}

namespace {
std::vector<std::string> split_json_objects_in_array(const std::string &arr_slice) {
    std::vector<std::string> objs;
    int depth = 0;
    std::size_t start = std::string::npos;
    for (std::size_t i = 0; i < arr_slice.size(); ++i) {
        if (arr_slice[i] == '{') {
            if (depth == 0) start = i;
            ++depth;
        } else if (arr_slice[i] == '}') {
            --depth;
            if (depth == 0 && start != std::string::npos) {
                objs.push_back(arr_slice.substr(start, i - start + 1));
                start = std::string::npos;
            }
        }
    }
    return objs;
}

std::string find_array_slice(const std::string &obj, const std::string &key) {
    const auto kp = obj.find("\"" + key + "\"");
    if (kp == std::string::npos) return {};
    const auto lb = obj.find('[', kp);
    if (lb == std::string::npos) return {};
    int depth = 0;
    for (std::size_t i = lb; i < obj.size(); ++i) {
        if (obj[i] == '[') ++depth;
        else if (obj[i] == ']') {
            --depth;
            if (depth == 0) return obj.substr(lb, i - lb + 1);
        }
    }
    return {};
}

std::string find_obj_slice(const std::string &obj, const std::string &key) {
    const auto kp = obj.find("\"" + key + "\"");
    if (kp == std::string::npos) return {};
    const auto lb = obj.find('{', kp);
    if (lb == std::string::npos) return {};
    int depth = 0;
    for (std::size_t i = lb; i < obj.size(); ++i) {
        if (obj[i] == '{') ++depth;
        else if (obj[i] == '}') {
            --depth;
            if (depth == 0) return obj.substr(lb, i - lb + 1);
        }
    }
    return {};
}

double read_num_field(const std::string &obj, const char *key, double def_val) {
    const std::string pat = std::string("\"") + key + "\"";
    const auto kp = obj.find(pat);
    if (kp == std::string::npos) return def_val;
    const auto col = obj.find(':', kp + pat.size());
    if (col == std::string::npos) return def_val;
    return std::atof(obj.c_str() + col + 1);
}

bool read_bool_field(const std::string &obj, const char *key, bool def_val) {
    const std::string pat = std::string("\"") + key + "\"";
    const auto kp = obj.find(pat);
    if (kp == std::string::npos) return def_val;
    const auto col = obj.find(':', kp + pat.size());
    if (col == std::string::npos) return def_val;
    const auto sub = obj.substr(col + 1, 12);
    if (sub.find("true") != std::string::npos) return true;
    if (sub.find("false") != std::string::npos) return false;
    return def_val;
}

void parse_sketch_block(const std::string &sk_obj, FreeformSketchState &sk) {
    if (sk_obj.empty()) return;
    const std::string wp_obj = find_obj_slice(sk_obj, "workplane");
    if (!wp_obj.empty()) {
        sk.workplane.preset = read_str_field(wp_obj, "preset", "XY");
        sk.workplane.picked_face_id = static_cast<int>(read_num_field(wp_obj, "face_id", -1.0));
        sk.workplane.face_topo_id = read_str_field(wp_obj, "face_topo_id", "");
        const auto om = parse_number_array_section(wp_obj, "origin_m");
        const auto nm = parse_number_array_section(wp_obj, "normal");
        const auto um = parse_number_array_section(wp_obj, "u_axis");
        if (om.size() == 3) sk.workplane.origin_m = {static_cast<float>(om[0]), static_cast<float>(om[1]), static_cast<float>(om[2])};
        if (nm.size() == 3) sk.workplane.normal = {static_cast<float>(nm[0]), static_cast<float>(nm[1]), static_cast<float>(nm[2])};
        if (um.size() == 3) {
            sk.workplane.u_axis = {static_cast<float>(um[0]), static_cast<float>(um[1]), static_cast<float>(um[2])};
            sk.workplane.v_axis = v3_norm(v3_cross(sk.workplane.normal, sk.workplane.u_axis));
        }
    }
    sk.entities.clear();
    for (const auto &eo : split_json_objects_in_array(find_array_slice(sk_obj, "entities"))) {
        FreeformSketchEntity e;
        e.id = read_str_field(eo, "id", "e0");
        e.construction = read_bool_field(eo, "construction", false);
        const std::string kd = read_str_field(eo, "kind", "line");
        if (kd == "circle") {
            e.kind = FreeformEntityKind::Circle;
            const auto c = parse_number_array_section(eo, "center");
            if (c.size() >= 2) { e.x0 = static_cast<float>(c[0]); e.y0 = static_cast<float>(c[1]); }
            e.radius = static_cast<float>(read_num_field(eo, "radius", 0.015));
        } else if (kd == "arc") {
            e.kind = FreeformEntityKind::Arc;
            const auto c = parse_number_array_section(eo, "center");
            if (c.size() >= 2) { e.x0 = static_cast<float>(c[0]); e.y0 = static_cast<float>(c[1]); }
            e.radius = static_cast<float>(read_num_field(eo, "radius", 0.015));
            e.start_deg = static_cast<float>(read_num_field(eo, "start_deg", 0.0));
            e.end_deg = static_cast<float>(read_num_field(eo, "end_deg", 180.0));
        } else if (kd == "slot") {
            e.kind = FreeformEntityKind::Slot;
            const auto c = parse_number_array_section(eo, "center");
            if (c.size() >= 2) { e.x0 = static_cast<float>(c[0]); e.y0 = static_cast<float>(c[1]); }
            e.x1 = static_cast<float>(read_num_field(eo, "length_m", 0.06));
            e.width_m = static_cast<float>(read_num_field(eo, "width_m", 0.02));
            e.start_deg = static_cast<float>(read_num_field(eo, "angle_deg", 0.0));
        } else if (kd == "polygon") {
            e.kind = FreeformEntityKind::Polygon;
            const auto c = parse_number_array_section(eo, "center");
            if (c.size() >= 2) { e.x0 = static_cast<float>(c[0]); e.y0 = static_cast<float>(c[1]); }
            e.radius = static_cast<float>(read_num_field(eo, "radius_m", 0.03));
            e.sides = static_cast<int>(read_num_field(eo, "sides", 6.0));
            e.start_deg = static_cast<float>(read_num_field(eo, "rotation_deg", 0.0));
        } else if (kd == "spline") {
            e.kind = FreeformEntityKind::Spline;
            e.closed = read_bool_field(eo, "closed", true);
            const auto pts = parse_number_array_section(eo, "points");
            for (std::size_t k = 0; k + 1 < pts.size(); k += 2) {
                e.spline_pts.push_back({static_cast<float>(pts[k]), static_cast<float>(pts[k + 1])});
            }
        } else {
            e.kind = FreeformEntityKind::Line;
            const auto p0 = parse_number_array_section(eo, "p0");
            const auto p1 = parse_number_array_section(eo, "p1");
            if (p0.size() >= 2) { e.x0 = static_cast<float>(p0[0]); e.y0 = static_cast<float>(p0[1]); }
            if (p1.size() >= 2) { e.x1 = static_cast<float>(p1[0]); e.y1 = static_cast<float>(p1[1]); }
        }
        sk.entities.push_back(std::move(e));
    }
    sk.constraints.clear();
    for (const auto &co : split_json_objects_in_array(find_array_slice(sk_obj, "constraints"))) {
        FreeformSketchConstraint c;
        const std::string ck = read_str_field(co, "kind", "length");
        if (ck == "horizontal") c.kind = FreeformConstraintKind::Horizontal;
        else if (ck == "vertical") c.kind = FreeformConstraintKind::Vertical;
        else if (ck == "radius") c.kind = FreeformConstraintKind::Radius;
        else if (ck == "fixed") c.kind = FreeformConstraintKind::Fixed;
        else if (ck == "coincident") c.kind = FreeformConstraintKind::Coincident;
        else if (ck == "perpendicular") c.kind = FreeformConstraintKind::Perpendicular;
        else if (ck == "parallel") c.kind = FreeformConstraintKind::Parallel;
        else if (ck == "tangent") c.kind = FreeformConstraintKind::Tangent;
        else if (ck == "equal") c.kind = FreeformConstraintKind::Equal;
        else if (ck == "distance") c.kind = FreeformConstraintKind::Distance;
        else if (ck == "collinear") c.kind = FreeformConstraintKind::Collinear;
        else if (ck == "symmetric") c.kind = FreeformConstraintKind::Symmetric;
        else if (ck == "concentric") c.kind = FreeformConstraintKind::Concentric;
        else if (ck == "midpoint") c.kind = FreeformConstraintKind::Midpoint;
        else if (ck == "angle") c.kind = FreeformConstraintKind::Angle;
        else if (ck == "curvature_g3" || ck == "g3_flow") c.kind = FreeformConstraintKind::CurvatureG3;
        else c.kind = FreeformConstraintKind::Length;
        c.a = read_str_field(co, "a", "");
        c.b = read_str_field(co, "b", "");
        c.axis = read_str_field(co, "axis", "");
        c.pt_a = static_cast<int>(read_num_field(co, "pt_a", 0.0));
        c.pt_b = static_cast<int>(read_num_field(co, "pt_b", 0.0));
        c.value = static_cast<float>(read_num_field(co, "value", 0.05));
        const auto tx = parse_number_array_section(co, "target_xy");
        if (tx.size() >= 2) { c.target_x = static_cast<float>(tx[0]); c.target_y = static_cast<float>(tx[1]); }
        sk.constraints.push_back(std::move(c));
    }
    solve_sketch_constraints_cpp(sk);
}
} // namespace

bool deserialize_freeform_part_json(const std::string &json_text, CustomPartParams &part) {
    if (json_text.find("\"freeform_mode\": true") == std::string::npos) return false;
    part.freeform_mode = true;
    part.sketch_kind = SketchShapeKind::FreeformBrep;
    part.picked_face_id = static_cast<int>(read_num_field(json_text, "picked_face_id", -1.0));
    const std::string sk_obj = find_obj_slice(json_text, "freeform_sketch");
    if (!sk_obj.empty()) {
        parse_sketch_block(sk_obj, part.freeform_sketch);
        part.active_workplane = part.freeform_sketch.workplane;
    }
    const std::string f_arr = find_array_slice(json_text, "freeform_features");
    if (!f_arr.empty()) {
        part.freeform_features.clear();
        for (const auto &fo : split_json_objects_in_array(f_arr)) {
            FreeformCadFeature ft;
            const std::string op = read_str_field(fo, "op", "extrude_boss");
            if (op == "extrude_cut") ft.op = FreeformOpKind::ExtrudeCut;
            else if (op == "revolve") ft.op = FreeformOpKind::Revolve;
            else if (op == "loft") ft.op = FreeformOpKind::Loft;
            else if (op == "fillet") ft.op = FreeformOpKind::Fillet;
            else if (op == "chamfer") ft.op = FreeformOpKind::Chamfer;
            else if (op == "shell") ft.op = FreeformOpKind::Shell;
            else if (op == "sweep") ft.op = FreeformOpKind::Sweep;
            else if (op == "aero_loft") ft.op = FreeformOpKind::AeroLoft;
            else if (op == "twisted_loft") ft.op = FreeformOpKind::TwistedLoft;
            else if (op == "subdiv_shell" || op == "tspline_cage") ft.op = FreeformOpKind::SubdivShell;
            else if (op == "direct_push_pull") ft.op = FreeformOpKind::DirectPushPull;
            else if (op == "sheet_metal_flange") ft.op = FreeformOpKind::SheetMetalFlange;
            else if (op == "weldment_frame") ft.op = FreeformOpKind::WeldmentFrame;
            else if (op == "mirror_solid") ft.op = FreeformOpKind::MirrorSolid;
            else if (op == "linear_pattern_3d") ft.op = FreeformOpKind::LinearPattern3d;
            else ft.op = FreeformOpKind::ExtrudeBoss;
            ft.suppressed = read_bool_field(fo, "suppressed", false);
            ft.symmetric = read_bool_field(fo, "symmetric", false);
            ft.depth_m = static_cast<float>(read_num_field(fo, "depth_m", 0.030));
            ft.angle_deg = static_cast<float>(read_num_field(fo, "angle_deg", 360.0));
            ft.radius_m = static_cast<float>(read_num_field(fo, "radius_m", 0.002));
            ft.loft_offset_m = static_cast<float>(read_num_field(fo, "loft_offset_m", 0.060));
            ft.loft_scale = static_cast<float>(read_num_field(fo, "loft_scale", 0.55));
            ft.k_factor = static_cast<float>(read_num_field(fo, "k_factor", 0.44));
            ft.flange_length_m = static_cast<float>(read_num_field(fo, "flange_length_m", 0.025));
            ft.mirror_plane = read_str_field(fo, "plane", "YZ");
            ft.pattern_count = static_cast<int>(read_num_field(fo, "count", 3.0));
            ft.pattern_step_m = {
                static_cast<float>(read_num_field(fo, "dx_m", 0.05)),
                static_cast<float>(read_num_field(fo, "dy_m", 0.0)),
                static_cast<float>(read_num_field(fo, "dz_m", 0.0)),
            };
            const std::string fsk = find_obj_slice(fo, "sketch");
            if (!fsk.empty()) parse_sketch_block(fsk, ft.sketch);
            part.freeform_features.push_back(std::move(ft));
        }
    }
    if (part.freeform_sketch.entities.empty() && part.freeform_features.empty()) {
        init_default_freeform_sketch(part);
    }
    return true;
}

std::string build_embedded_cfd_fea_payload_json(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                                const LiveEvidenceSummary &summary,
                                                const std::filesystem::path &field_out_path,
                                                const std::filesystem::path &export_dir) {
    const std::uint64_t rev_hash = compute_design_revision_hash(params);
    lab::StructuralMaterialSpec material{};
    if (!lab::lookup_structural_material(params.structural_material_id, material)) return {};
    std::ostringstream oss;
    oss << std::setprecision(std::numeric_limits<double>::max_digits10);
    oss << "{\n"
        << "  \"design_rev_hash\": " << rev_hash << ",\n"
        << "  \"analysis_mesh_sha256\": \"" << scene.analysis_mesh_sha256 << "\",\n"
        << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
        << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
        << "  \"tip_chord_m\": " << params.tip_chord_m << ",\n"
        << "  \"sweep_deg\": " << params.sweep_deg << ",\n"
        << "  \"airfoil_code\": \"" << params.airfoil_code << "\",\n"
        << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
        << "  \"alpha_deg\": " << params.alpha_deg << ",\n"
        << "  \"air_density_kg_m3\": " << summary.air_density_kg_m3 << ",\n"
        << "  \"mach\": " << summary.mach << ",\n"
        << "  \"total_mass_kg\": " << std::max(0.1, summary.total_mass_kg) << ",\n"
        << "  \"structural_material_id\": \"" << material.id << "\",\n"
        << "  \"fastener_material\": \"" << (params.titanium_screws ? "Ti-6Al-4V" : "Steel_Class_12_9") << "\",\n"
        << "  \"constitutive_scope\": \"homogeneous_equivalent_isotropic_solid\",\n"
        << "  \"youngs_modulus_pa\": " << material.youngs_modulus_pa << ",\n"
        << "  \"yield_strength_mpa\": " << material.yield_strength_pa * 1e-6 << ",\n"
        << "  \"mesh_resolution\": \"medium\",\n"
        << "  \"field_out_path\": \"" << field_out_path.generic_string() << "\",\n"
        << "  \"export_dir\": \"" << export_dir.generic_string() << "\"";

    const std::size_t n_tris = scene.indices.size() / 3;
    if (!scene.vertices.empty() && n_tris >= 4 && n_tris <= 12000) {
        oss << ",\n  \"vertices\": [\n";
        for (std::size_t i = 0; i < scene.vertices.size(); ++i) {
            const auto &v = scene.vertices[i];
            oss << "    [" << v.px << ", " << v.py << ", " << v.pz << "]"
                << (i + 1 < scene.vertices.size() ? "," : "") << "\n";
        }
        oss << "  ],\n  \"triangles\": [\n";
        for (std::size_t t = 0; t < n_tris; ++t) {
            oss << "    [" << scene.indices[3 * t] << ", " << scene.indices[3 * t + 1] << ", "
                << scene.indices[3 * t + 2] << "]" << (t + 1 < n_tris ? "," : "") << "\n";
        }
        oss << "  ]\n";
    } else {
        oss << "\n";
    }
    oss << "}";
    return oss.str();
}

bool load_embedded_cfd_fea_json(const std::filesystem::path &field_json_path, EmbeddedCfdFeaCache &cache) {
    std::ifstream ifs(field_json_path);
    if (!ifs) return false;
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    if (text.empty()) return false;

    const auto root = lab::json::parse(text);
    if (!root || !root->is_object()) return false;

    // Field names also occur in units and support metadata. Resolve only
    // root members and validate the entire response before replacing a field.
    const auto field = [&](const char* name, std::vector<float>& values) {
        const auto* member = root->find(name);
        if (!member || !member->is_array() || member->as_array()->empty()) return false;
        values.reserve(member->as_array()->size());
        for (const auto& sample : *member->as_array()) {
            float x;
            if (!sample.try_float(x) || !std::isfinite(x)) return false;
            values.push_back(x);
        }
        return true;
    };
    const auto count = [&](const char* name, int& value) {
        const auto* member = root->find(name);
        return !member || (member->try_int(value) && value >= 0);
    };
    const auto number = [&](const char* name, double& value, bool nullable = false) {
        const auto* member = root->find(name);
        if (!member || (nullable && member->is_null())) {
            value = std::numeric_limits<double>::quiet_NaN();
            return true;
        }
        return member->try_double(value) && std::isfinite(value);
    };
    const auto label = [&](const char* name) {
        const auto* member = root->find(name);
        return member ? member->get_string() : std::string{};
    };
    EmbeddedCfdFeaCache next{};
    if (!field("panel_cp", next.panel_cp) || !field("panel_von_mises_mpa", next.panel_vm_mpa) ||
        next.panel_cp.size() != next.panel_vm_mpa.size()) return false;
    int n_tris = static_cast<int>(next.panel_cp.size());
    if (!count("n_surface_tris", n_tris) || n_tris != static_cast<int>(next.panel_cp.size()) ||
        !count("n_aero_panels", next.n_aero_panels) ||
        !count("n_fluid_cells", next.n_fluid_cells) ||
        !count("n_boundary_cut_cells", next.n_boundary_cut_cells) ||
        !count("n_solid_elems", next.n_solid_elems) ||
        !number("integrated_cl", next.integrated_cl) ||
        !number("integrated_cd", next.integrated_cd) ||
        !number("peak_suction_cp", next.peak_suction_cp) ||
        !number("peak_von_mises_mpa", next.peak_vm_mpa) ||
        !number("max_disp_mm", next.max_disp_mm) ||
        !number("structural_fos", next.structural_fos, true)) return false;
    if (next.peak_vm_mpa == 0.0) next.structural_fos = std::numeric_limits<double>::quiet_NaN();
    if (const auto* rev = root->find("design_rev_hash"); rev && !rev->is_null()) {
        std::int64_t value;
        if (!rev->try_i64(value) || value < 0) return false;
        next.design_rev_hash = static_cast<std::uint64_t>(value);
    }
    if (const auto* lines = root->find("streamlines_3d")) {
        if (!lines->is_array()) return false;
        for (const auto& line : *lines->as_array()) {
            if (!line.is_array()) return false;
            auto& out = next.streamlines_3d.emplace_back();
            for (const auto& pt : *line.as_array()) {
                if (!pt.is_array() || pt.as_array()->size() != 3) return false;
                std::array<float, 3> xyz{};
                for (int i = 0; i < 3; ++i) {
                    if (!(*pt.as_array())[i].try_float(xyz[i]) || !std::isfinite(xyz[i])) return false;
                }
                out.push_back(xyz);
            }
        }
    }
    next.request_sha256 = label("input_sha256");
    next.result_sha256 = label("result_sha256");
    next.analysis_mesh_sha256 = label("analysis_mesh_sha256");
    next.computational_mesh_sha256 = label("computational_mesh_sha256");
    next.boundary_conditions_sha256 = label("boundary_conditions_sha256");
    if (const auto* available = root->find("field_available"); available && !available->get_bool()) return false;
    if (root->find("execution_status") && label("execution_status") != "COMPLETED") return false;
    next.aero_solver_label = "3D VLM + BL/Wave (" + std::to_string(next.n_aero_panels) + " panels; " +
                             std::to_string(next.n_fluid_cells) + " viz cells)";
    next.structural_solver_label = "C3D8I FEM (" + std::to_string(next.n_solid_elems) + " hex)";
    next.status_summary = "Python VLM screening: " + next.aero_solver_label + " + " + next.structural_solver_label +
                          " screening complete. Direct solves, iterative convergence N/A. Unvalidated.";
    next.has_field = true;
    cache = std::move(next);
    return true;
}

void draw_freeform_sketcher_window(FreeformSketchUiState &ui, AircraftDesignParams &params,
                                   const FreeformBrepCache &brep,
                                   const std::function<void()> &on_push_undo,
                                   const std::function<void()> &on_rebuild_local,
                                   const std::function<void()> &on_build_occt) {
    if (!ui.open_window) return;
    auto &part = params.active_part;
    auto &sk = part.freeform_sketch;

    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + 18.0f, vp->WorkPos.y + 74.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(545.0f, 600.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Freeform Constraint Sketcher & OCCT CAD Studio", &ui.open_window)) {
        ImGui::End();
        return;
    }

    // 1. Workplane & 3D Face Picker Bar
    ImGui::Text("Sketch Workplane: %s", part.active_workplane.preset.c_str());
    if (part.active_workplane.picked_face_id >= 0) {
        ImGui::SameLine();
        if (!part.active_workplane.face_topo_id.empty()) {
            ImGui::TextColored(ImVec4(0.10f, 0.45f, 0.85f, 1.0f), "(Face #%d | %s)",
                               part.active_workplane.picked_face_id, part.active_workplane.face_topo_id.c_str());
        } else {
            ImGui::TextColored(ImVec4(0.10f, 0.45f, 0.85f, 1.0f), "(Face #%d)", part.active_workplane.picked_face_id);
        }
    }
    if (ImGui::SmallButton("XY Plane")) {
        on_push_undo();
        part.active_workplane = make_workplane_from_normal(-1, {0, 0, 0}, {0, 0, 1});
        part.active_workplane.preset = "XY";
        part.picked_face_id = -1;
        sk.workplane = part.active_workplane;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("XZ Plane")) {
        on_push_undo();
        part.active_workplane = make_workplane_from_normal(-1, {0, 0, 0}, {0, -1, 0});
        part.active_workplane.preset = "XZ";
        part.active_workplane.u_axis = {1, 0, 0};
        part.active_workplane.v_axis = {0, 0, 1};
        part.picked_face_id = -1;
        sk.workplane = part.active_workplane;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("YZ Plane")) {
        on_push_undo();
        part.active_workplane = make_workplane_from_normal(-1, {0, 0, 0}, {1, 0, 0});
        part.active_workplane.preset = "YZ";
        part.active_workplane.u_axis = {0, 1, 0};
        part.active_workplane.v_axis = {0, 0, 1};
        part.picked_face_id = -1;
        sk.workplane = part.active_workplane;
    }
    ImGui::SameLine();
    if (ImGui::Button(ui.pick_face_mode ? "Picking 3D Face..." : "Pick 3D Face")) {
        ui.pick_face_mode = !ui.pick_face_mode;
    }

    ImGui::Separator();
    // 2. Draw Tool Strip
    auto tool_btn = [&](const char *lbl, SketchTool t) {
        const bool active = (ui.active_tool == t);
        if (active) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.45f, 0.90f, 1.0f));
        if (active) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 1, 1, 1));
        if (ImGui::SmallButton(lbl)) { ui.active_tool = t; ui.pending_pts.clear(); }
        if (active) ImGui::PopStyleColor(2);
        ImGui::SameLine();
    };
    tool_btn("Drag", SketchTool::SelectDrag);
    tool_btn("Line", SketchTool::DrawLine);
    tool_btn("Rect", SketchTool::DrawRect);
    tool_btn("Circle", SketchTool::DrawCircle);
    tool_btn("3Pt Arc", SketchTool::DrawArc);
    tool_btn("Spline", SketchTool::DrawSpline);
    tool_btn("Slot", SketchTool::DrawSlot);
    tool_btn("Poly", SketchTool::DrawPolygon);
    if (ImGui::SmallButton("Clear")) {
        on_push_undo();
        sk = FreeformSketchState{};
        sk.workplane = part.active_workplane;
        ui.drag_entity_idx = -1;
        ui.selected_entity_idx = -1;
        ui.second_entity_idx = -1;
        ui.pending_pts.clear();
    }

    // 3. Interactive 2D CAD Canvas
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(240.0f, avail.x), 240.0f);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, IM_COL32(249, 251, 255, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(190, 202, 220, 255), 4.0f);

    const ImVec2 origin_px(p0.x + size.x * 0.5f, p0.y + size.y * 0.5f);
    const float px_per_m = (size.x * 0.45f) / 0.12f; // +-120 mm visible span
    auto to_px = [&](float xm, float ym) -> ImVec2 {
        return ImVec2(origin_px.x + xm * px_per_m, origin_px.y - ym * px_per_m);
    };
    auto to_m = [&](ImVec2 mp) -> std::array<float, 2> {
        float x = (mp.x - origin_px.x) / px_per_m;
        float y = (origin_px.y - mp.y) / px_per_m;
        if (ui.snap_grid) {
            x = std::round(x / ui.grid_step_m) * ui.grid_step_m;
            y = std::round(y / ui.grid_step_m) * ui.grid_step_m;
        }
        return {x, y};
    };

    // Grid lines every 20 mm
    for (int mm = -120; mm <= 120; mm += 20) {
        const float d = static_cast<float>(mm) * 0.001f;
        const ImU32 gcol = (mm == 0) ? IM_COL32(170, 185, 205, 255) : IM_COL32(228, 234, 244, 255);
        dl->AddLine(ImVec2(origin_px.x + d * px_per_m, p0.y + 4), ImVec2(origin_px.x + d * px_per_m, p1.y - 4), gcol);
        dl->AddLine(ImVec2(p0.x + 4, origin_px.y - d * px_per_m), ImVec2(p1.x - 4, origin_px.y - d * px_per_m), gcol);
    }

    // Render all entities
    for (int ei = 0; ei < static_cast<int>(sk.entities.size()); ++ei) {
        const auto &e = sk.entities[ei];
        const bool sel1 = (ei == ui.selected_entity_idx);
        const bool sel2 = (ei == ui.second_entity_idx);
        const ImU32 col = sel1 ? IM_COL32(220, 38, 38, 255)
                               : (sel2 ? IM_COL32(234, 88, 12, 255)
                                       : (e.construction ? IM_COL32(148, 163, 184, 255) : IM_COL32(29, 78, 216, 255)));
        const float thick = (sel1 || sel2) ? 2.6f : 1.8f;
        if (e.kind == FreeformEntityKind::Line) {
            const ImVec2 a = to_px(e.x0, e.y0), b = to_px(e.x1, e.y1);
            dl->AddLine(a, b, col, thick);
            dl->AddCircleFilled(a, 4.0f, col);
            dl->AddCircleFilled(b, 4.0f, col);
        } else if (e.kind == FreeformEntityKind::Circle) {
            const ImVec2 c = to_px(e.x0, e.y0);
            dl->AddCircle(c, std::max(3.0f, e.radius * px_per_m), col, 32, thick);
            dl->AddCircleFilled(c, 4.0f, col);
        } else if (e.kind == FreeformEntityKind::Arc) {
            const ImVec2 c = to_px(e.x0, e.y0);
            const float rad_px = std::max(3.0f, e.radius * px_per_m);
            const int segs = 20;
            for (int k = 0; k < segs; ++k) {
                const float a0 = (e.start_deg + (e.end_deg - e.start_deg) * k / segs) * kPiF / 180.0f;
                const float a1 = (e.start_deg + (e.end_deg - e.start_deg) * (k + 1) / segs) * kPiF / 180.0f;
                dl->AddLine(ImVec2(c.x + rad_px * std::cos(a0), c.y - rad_px * std::sin(a0)),
                            ImVec2(c.x + rad_px * std::cos(a1), c.y - rad_px * std::sin(a1)), col, thick);
            }
            dl->AddCircleFilled(c, 4.0f, col);
        } else if (e.kind == FreeformEntityKind::Slot) {
            const float half_c = std::max(0.0f, 0.5f * e.x1 - 0.5f * e.width_m);
            const float ang = e.start_deg * kPiF / 180.0f;
            const float tx = std::cos(ang), ty = std::sin(ang), nx = -ty, ny = tx, r = 0.5f * e.width_m;
            const ImVec2 a0 = to_px(e.x0 - half_c * tx + r * nx, e.y0 - half_c * ty + r * ny);
            const ImVec2 a1 = to_px(e.x0 + half_c * tx + r * nx, e.y0 + half_c * ty + r * ny);
            const ImVec2 b0 = to_px(e.x0 - half_c * tx - r * nx, e.y0 - half_c * ty - r * ny);
            const ImVec2 b1 = to_px(e.x0 + half_c * tx - r * nx, e.y0 + half_c * ty - r * ny);
            dl->AddLine(a0, a1, col, thick);
            dl->AddLine(b0, b1, col, thick);
            dl->AddLine(a0, b0, col, thick);
            dl->AddLine(a1, b1, col, thick);
            dl->AddCircleFilled(to_px(e.x0, e.y0), 4.0f, col);
        } else if (e.kind == FreeformEntityKind::Polygon) {
            const int n = std::max(3, e.sides);
            const float rot = e.start_deg * kPiF / 180.0f;
            for (int k = 0; k < n; ++k) {
                const float th0 = rot + 2.0f * kPiF * k / n;
                const float th1 = rot + 2.0f * kPiF * ((k + 1) % n) / n;
                dl->AddLine(to_px(e.x0 + e.radius * std::cos(th0), e.y0 + e.radius * std::sin(th0)),
                            to_px(e.x0 + e.radius * std::cos(th1), e.y0 + e.radius * std::sin(th1)), col, thick);
            }
            dl->AddCircleFilled(to_px(e.x0, e.y0), 4.0f, col);
        } else if (e.kind == FreeformEntityKind::Spline && e.spline_pts.size() >= 2) {
            for (std::size_t k = 0; k + 1 < e.spline_pts.size(); ++k) {
                dl->AddLine(to_px(e.spline_pts[k][0], e.spline_pts[k][1]),
                            to_px(e.spline_pts[k + 1][0], e.spline_pts[k + 1][1]), col, thick);
            }
            if (e.closed && e.spline_pts.size() >= 3) {
                dl->AddLine(to_px(e.spline_pts.back()[0], e.spline_pts.back()[1]),
                            to_px(e.spline_pts.front()[0], e.spline_pts.front()[1]), col, thick);
            }
            for (const auto &sp : e.spline_pts) dl->AddCircleFilled(to_px(sp[0], sp[1]), 4.0f, col);
        }
    }

    if (ui.active_tool == SketchTool::DrawSpline) {
        constexpr ImU32 preview = IM_COL32(37, 99, 235, 255);
        ImVec2 previous{};
        dl->PushClipRect(p0, p1, true);
        for (std::size_t i = 0; i < ui.pending_pts.size(); ++i) {
            const auto &pt = ui.pending_pts[i];
            const ImVec2 pos = to_px(pt[0], pt[1]);
            if (i) dl->AddLine(previous, pos, preview, 1.5f);
            dl->AddCircleFilled(pos, 3.5f, preview);
            previous = pos;
        }
        dl->PopClipRect();
    }

    // Mouse interaction inside sketch canvas
    ImGui::InvisibleButton("##freeform_sketch_canvas", size);
    if (ImGui::IsItemHovered()) {
        const ImVec2 mp = ImGui::GetIO().MousePos;
        const auto mpt = to_m(mp);
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            if (ui.active_tool == SketchTool::SelectDrag) {
                int hit_e = -1, hit_pt = 0;
                float best_d = 12.0f;
                for (int ei = 0; ei < static_cast<int>(sk.entities.size()); ++ei) {
                    const auto &e = sk.entities[ei];
                    auto check_pt = [&](float pxm, float pym, int pt_id) {
                        const ImVec2 sp = to_px(pxm, pym);
                        const float d = std::hypot(mp.x - sp.x, mp.y - sp.y);
                        if (d < best_d) { best_d = d; hit_e = ei; hit_pt = pt_id; }
                    };
                    if (e.kind == FreeformEntityKind::Line) { check_pt(e.x0, e.y0, 0); check_pt(e.x1, e.y1, 1); }
                    else if (e.kind == FreeformEntityKind::Circle || e.kind == FreeformEntityKind::Arc ||
                             e.kind == FreeformEntityKind::Slot || e.kind == FreeformEntityKind::Polygon) { check_pt(e.x0, e.y0, 0); }
                    else { for (int k = 0; k < static_cast<int>(e.spline_pts.size()); ++k) check_pt(e.spline_pts[k][0], e.spline_pts[k][1], k); }
                }
                if (hit_e >= 0) {
                    if (ImGui::GetIO().KeyShift) ui.second_entity_idx = hit_e;
                    else {
                        ui.selected_entity_idx = ui.drag_entity_idx = hit_e;
                        ui.drag_pt_idx = hit_pt;
                        ui.drag_snapshot_saved = false;
                    }
                }
            } else if (ui.active_tool == SketchTool::DrawLine) {
                ui.pending_pts.push_back(mpt);
                if (ui.pending_pts.size() == 2) {
                    on_push_undo();
                    FreeformSketchEntity le;
                    le.id = make_next_id(sk, 'l'); le.kind = FreeformEntityKind::Line;
                    le.x0 = ui.pending_pts[0][0]; le.y0 = ui.pending_pts[0][1];
                    le.x1 = ui.pending_pts[1][0]; le.y1 = ui.pending_pts[1][1];
                    sk.entities.push_back(le);
                    ui.pending_pts.clear();
                    solve_sketch_constraints_cpp(sk);
                }
            } else if (ui.active_tool == SketchTool::DrawRect) {
                ui.pending_pts.push_back(mpt);
                if (ui.pending_pts.size() == 2) {
                    on_push_undo();
                    const float ax = ui.pending_pts[0][0], ay = ui.pending_pts[0][1], bx = mpt[0], by = mpt[1];
                    const std::string ids[4] = {make_next_id(sk, 'r'), make_next_id(sk, 's'), make_next_id(sk, 't'), make_next_id(sk, 'u')};
                    sk.entities.push_back({ids[0], FreeformEntityKind::Line, false, true, ax, ay, bx, ay});
                    sk.entities.push_back({ids[1], FreeformEntityKind::Line, false, true, bx, ay, bx, by});
                    sk.entities.push_back({ids[2], FreeformEntityKind::Line, false, true, bx, by, ax, by});
                    sk.entities.push_back({ids[3], FreeformEntityKind::Line, false, true, ax, by, ax, ay});
                    sk.constraints.push_back({FreeformConstraintKind::Horizontal, ids[0], "", 0, 0});
                    sk.constraints.push_back({FreeformConstraintKind::Perpendicular, ids[0], ids[1], 0, 0});
                    sk.constraints.push_back({FreeformConstraintKind::Coincident, ids[0], ids[1], 1, 0});
                    sk.constraints.push_back({FreeformConstraintKind::Coincident, ids[1], ids[2], 1, 0});
                    sk.constraints.push_back({FreeformConstraintKind::Coincident, ids[2], ids[3], 1, 0});
                    sk.constraints.push_back({FreeformConstraintKind::Coincident, ids[3], ids[0], 1, 0});
                    ui.pending_pts.clear();
                    solve_sketch_constraints_cpp(sk);
                }
            } else if (ui.active_tool == SketchTool::DrawCircle) {
                ui.pending_pts.push_back(mpt);
                if (ui.pending_pts.size() == 2) {
                    on_push_undo();
                    FreeformSketchEntity ce;
                    ce.id = make_next_id(sk, 'c'); ce.kind = FreeformEntityKind::Circle;
                    ce.x0 = ui.pending_pts[0][0]; ce.y0 = ui.pending_pts[0][1];
                    ce.radius = std::max(0.003f, std::hypot(mpt[0] - ce.x0, mpt[1] - ce.y0));
                    sk.entities.push_back(ce);
                    ui.pending_pts.clear();
                    solve_sketch_constraints_cpp(sk);
                }
            } else if (ui.active_tool == SketchTool::DrawArc) {
                ui.pending_pts.push_back(mpt);
                if (ui.pending_pts.size() == 3) {
                    on_push_undo();
                    FreeformSketchEntity ae;
                    ae.id = make_next_id(sk, 'a'); ae.kind = FreeformEntityKind::Arc;
                    ae.x0 = ui.pending_pts[0][0]; ae.y0 = ui.pending_pts[0][1];
                    ae.radius = std::max(0.005f, std::hypot(ui.pending_pts[1][0] - ae.x0, ui.pending_pts[1][1] - ae.y0));
                    ae.start_deg = std::atan2(ui.pending_pts[1][1] - ae.y0, ui.pending_pts[1][0] - ae.x0) * 180.0f / kPiF;
                    ae.end_deg = std::atan2(mpt[1] - ae.y0, mpt[0] - ae.x0) * 180.0f / kPiF;
                    sk.entities.push_back(ae);
                    ui.pending_pts.clear();
                    solve_sketch_constraints_cpp(sk);
                }
            } else if (ui.active_tool == SketchTool::DrawSlot) {
                ui.pending_pts.push_back(mpt);
                if (ui.pending_pts.size() == 2) {
                    on_push_undo();
                    FreeformSketchEntity se;
                    se.id = make_next_id(sk, 's'); se.kind = FreeformEntityKind::Slot;
                    se.x0 = ui.pending_pts[0][0]; se.y0 = ui.pending_pts[0][1];
                    const float dx = mpt[0] - se.x0, dy = mpt[1] - se.y0;
                    se.x1 = std::max(0.015f, 2.0f * std::hypot(dx, dy));
                    se.width_m = std::max(0.004f, ui.slot_width_mm * 0.001f);
                    se.start_deg = std::atan2(dy, dx) * 180.0f / kPiF;
                    sk.entities.push_back(se);
                    ui.pending_pts.clear();
                    solve_sketch_constraints_cpp(sk);
                }
            } else if (ui.active_tool == SketchTool::DrawPolygon) {
                ui.pending_pts.push_back(mpt);
                if (ui.pending_pts.size() == 2) {
                    on_push_undo();
                    FreeformSketchEntity pe;
                    pe.id = make_next_id(sk, 'g'); pe.kind = FreeformEntityKind::Polygon;
                    pe.x0 = ui.pending_pts[0][0]; pe.y0 = ui.pending_pts[0][1];
                    pe.radius = std::max(0.004f, std::hypot(mpt[0] - pe.x0, mpt[1] - pe.y0));
                    pe.sides = std::clamp(ui.poly_sides, 3, 16);
                    pe.start_deg = std::atan2(mpt[1] - pe.y0, mpt[0] - pe.x0) * 180.0f / kPiF;
                    sk.entities.push_back(pe);
                    ui.pending_pts.clear();
                    solve_sketch_constraints_cpp(sk);
                }
            } else if (ui.active_tool == SketchTool::DrawSpline) {
                ui.pending_pts.push_back(mpt);
            }
        }
        if (item_dragging_left() && ui.active_tool == SketchTool::SelectDrag && ui.drag_entity_idx >= 0 &&
            ui.drag_entity_idx < static_cast<int>(sk.entities.size())) {
            if (!ui.drag_snapshot_saved) {
                on_push_undo();
                ui.drag_snapshot_saved = true;
            }
            auto &e = sk.entities[ui.drag_entity_idx];
            if (e.kind == FreeformEntityKind::Line) {
                if (ui.drag_pt_idx == 1) { e.x1 = mpt[0]; e.y1 = mpt[1]; } else { e.x0 = mpt[0]; e.y0 = mpt[1]; }
            } else if (e.kind == FreeformEntityKind::Circle || e.kind == FreeformEntityKind::Arc ||
                       e.kind == FreeformEntityKind::Slot || e.kind == FreeformEntityKind::Polygon) {
                e.x0 = mpt[0]; e.y0 = mpt[1];
            } else if (ui.drag_pt_idx >= 0 && ui.drag_pt_idx < static_cast<int>(e.spline_pts.size())) {
                e.spline_pts[ui.drag_pt_idx] = mpt;
            }
            solve_sketch_constraints_cpp(sk);
        }
    }
    if (ImGui::IsMouseReleased(ImGuiMouseButton_Left)) ui.drag_entity_idx = -1;
    if (ui.active_tool == SketchTool::DrawSpline && ui.pending_pts.size() >= 3 && ImGui::SmallButton("Finish Closed Spline")) {
        on_push_undo();
        FreeformSketchEntity se;
        se.id = make_next_id(sk, 'p'); se.kind = FreeformEntityKind::Spline; se.closed = true;
        se.spline_pts = ui.pending_pts;
        sk.entities.push_back(se);
        ui.pending_pts.clear();
        solve_sketch_constraints_cpp(sk);
    }

    // 4. Live DOF Status & Constraint Application Toolbar
    ImGui::TextColored(sk.dof == 0 && sk.converged ? ImVec4(0.10f, 0.58f, 0.25f, 1.0f) : ImVec4(0.80f, 0.45f, 0.08f, 1.0f),
                       "Constraints: %s | DOF: %d | Res: %.2e",
                       !sk.converged ? "Over/Failed" : (sk.dof == 0 ? "Fully Constrained" : "Under-Constrained"),
                       sk.dof, sk.max_residual);
    ImGui::SetNextItemWidth(90.0f);
    ImGui::InputFloat("Dim (mm)", &ui.dim_input_mm, 1.0f, 5.0f, "%.1f");
    ImGui::SameLine();
    auto add_c = [&](const char *lbl, FreeformConstraintKind ck, bool needs_two) {
        const bool length = ck == FreeformConstraintKind::Length || ck == FreeformConstraintKind::Distance ||
                            ck == FreeformConstraintKind::Radius;
        const bool invalid = (length && !(ui.dim_input_mm >= 0.5f)) ||
                             ((length || ck == FreeformConstraintKind::Angle) && !std::isfinite(ui.dim_input_mm));
        ImGui::BeginDisabled(invalid);
        if (ImGui::SmallButton(lbl) && ui.selected_entity_idx >= 0 && ui.selected_entity_idx < static_cast<int>(sk.entities.size())) {
            if (!needs_two || (ui.second_entity_idx >= 0 && ui.second_entity_idx < static_cast<int>(sk.entities.size()))) {
                on_push_undo();
                FreeformSketchConstraint c;
                c.kind = ck;
                c.a = sk.entities[ui.selected_entity_idx].id;
                if (needs_two) c.b = sk.entities[ui.second_entity_idx].id;
                c.value = (ck == FreeformConstraintKind::Angle)
                              ? ui.dim_input_mm
                              : length ? ui.dim_input_mm * 0.001f : 0.0f;
                c.target_x = sk.entities[ui.selected_entity_idx].x0;
                c.target_y = sk.entities[ui.selected_entity_idx].y0;
                sk.constraints.push_back(c);
                solve_sketch_constraints_cpp(sk);
            }
        }
        ImGui::EndDisabled();
        if (invalid && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", length ? "Enter a finite dimension of at least 0.5 mm." : "Enter a finite angle.");
    };
    add_c("H", FreeformConstraintKind::Horizontal, false); ImGui::SameLine();
    add_c("V", FreeformConstraintKind::Vertical, false); ImGui::SameLine();
    add_c("Len", FreeformConstraintKind::Length, false); ImGui::SameLine();
    add_c("Rad", FreeformConstraintKind::Radius, false); ImGui::SameLine();
    add_c("Fix", FreeformConstraintKind::Fixed, false); ImGui::SameLine();
    if (ImGui::SmallButton("Const") && ui.selected_entity_idx >= 0 && ui.selected_entity_idx < static_cast<int>(sk.entities.size())) {
        on_push_undo();
        sk.entities[ui.selected_entity_idx].construction = !sk.entities[ui.selected_entity_idx].construction;
    }
    add_c("Coinc", FreeformConstraintKind::Coincident, true); ImGui::SameLine();
    add_c("Perp", FreeformConstraintKind::Perpendicular, true); ImGui::SameLine();
    add_c("Par", FreeformConstraintKind::Parallel, true); ImGui::SameLine();
    add_c("Tan", FreeformConstraintKind::Tangent, true); ImGui::SameLine();
    add_c("Eq", FreeformConstraintKind::Equal, true); ImGui::SameLine();
    add_c("Dist", FreeformConstraintKind::Distance, true);
    add_c("Colin", FreeformConstraintKind::Collinear, true); ImGui::SameLine();
    add_c("Conc", FreeformConstraintKind::Concentric, true); ImGui::SameLine();
    add_c("Mid", FreeformConstraintKind::Midpoint, true); ImGui::SameLine();
    add_c("Ang", FreeformConstraintKind::Angle, true); ImGui::SameLine();
    add_c("G3", FreeformConstraintKind::CurvatureG3, true);

    ImGui::Separator();
    // 5. True B-Rep 3D Operations (Extrude Boss / Cut / Revolve / Loft / Fillet / Chamfer / Shell)
    ImGui::SetNextItemWidth(134.0f);
    ImGui::InputFloat("Depth(mm)", &ui.op_depth_mm, 2.0f, 10.0f, "%.1f");
    ImGui::SameLine();
    ImGui::Checkbox("Sym", &ui.op_symmetric);
    ImGui::SetNextItemWidth(134.0f);
    ImGui::InputFloat("Radius / thickness / offset (mm)", &ui.op_radius_mm, 0.5f, 2.0f, "%.1f");

    auto push_op = [&](FreeformOpKind op) {
        on_push_undo();
        part.freeform_mode = true;
        part.sketch_kind = SketchShapeKind::FreeformBrep;
        FreeformCadFeature f;
        f.op = op;
        f.depth_m = std::max(0.001f, ui.op_depth_mm * 0.001f);
        f.radius_m = std::max(0.0005f, ui.op_radius_mm * 0.001f);
        f.angle_deg = std::clamp(ui.op_angle_deg, 5.0f, 360.0f);
        f.loft_offset_m = std::max(0.005f, ui.op_loft_offset_mm * 0.001f);
        f.loft_scale = std::clamp(ui.op_loft_scale, 0.1f, 3.0f);
        f.symmetric = ui.op_symmetric;
        f.k_factor = std::clamp(ui.k_factor, 0.25f, 0.50f);
        f.flange_length_m = std::max(0.005f, ui.op_loft_offset_mm * 0.001f);
        f.sketch = sk;
        f.sketch.workplane = part.active_workplane;
        if ((op == FreeformOpKind::Shell || op == FreeformOpKind::DirectPushPull) && part.picked_face_id >= 0) {
            f.target_indices.push_back(part.picked_face_id);
        }
        part.freeform_features.push_back(std::move(f));
        detach_picked_face(part);
        on_rebuild_local();
        on_build_occt();
    };
    const bool empty_profile = std::none_of(sk.entities.begin(), sk.entities.end(),
        [](const auto &e) { return !e.construction; });
    if (empty_profile) ImGui::TextDisabled("Draw a profile to extrude, revolve, loft or sweep.");
    ImGui::BeginDisabled(empty_profile);
    if (ImGui::Button("+ Extrude Boss")) push_op(FreeformOpKind::ExtrudeBoss); ImGui::SameLine();
    if (ImGui::Button("- Extrude Cut")) push_op(FreeformOpKind::ExtrudeCut); ImGui::SameLine();
    if (ImGui::Button("Revolve")) push_op(FreeformOpKind::Revolve); ImGui::SameLine();
    if (ImGui::Button("Loft")) push_op(FreeformOpKind::Loft);
    if (ImGui::Button("Sweep")) push_op(FreeformOpKind::Sweep); ImGui::SameLine();
    if (ImGui::Button("Aero Loft")) push_op(FreeformOpKind::AeroLoft); ImGui::SameLine();
    ImGui::EndDisabled();
    if (ImGui::Button("Subdiv Cage")) push_op(FreeformOpKind::SubdivShell); ImGui::SameLine();
    const bool needs_face = part.active_workplane.picked_face_id < 0 &&
                            part.active_workplane.face_topo_id.empty();
    ImGui::BeginDisabled(needs_face);
    if (ImGui::Button("Push/Pull")) push_op(FreeformOpKind::DirectPushPull);
    ImGui::EndDisabled();
    if (needs_face && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Pick a solid face as the active sketch plane before Push/Pull.");
    if (ImGui::Button("Sheet Flange")) push_op(FreeformOpKind::SheetMetalFlange); ImGui::SameLine();
    if (ImGui::Button("Weld Frame")) push_op(FreeformOpKind::WeldmentFrame); ImGui::SameLine();
    if (ImGui::Button("Mirror Body")) push_op(FreeformOpKind::MirrorSolid); ImGui::SameLine();
    if (ImGui::Button("Pattern 3D")) push_op(FreeformOpKind::LinearPattern3d);
    if (ImGui::Button("Fillet Edges")) push_op(FreeformOpKind::Fillet); ImGui::SameLine();
    if (ImGui::Button("Chamfer Edges")) push_op(FreeformOpKind::Chamfer); ImGui::SameLine();
    if (ImGui::Button("Shell Hollow")) push_op(FreeformOpKind::Shell); ImGui::SameLine();
    if (ImGui::Button("Rebuild OCCT B-Rep")) {
        part.freeform_mode = true;
        part.sketch_kind = SketchShapeKind::FreeformBrep;
        on_build_occt();
    }

    // 6. Ordered Feature Tree with Suppress / Delete
    ImGui::Separator();
    ImGui::Text("OCCT Feature History (%zu ops) - %s", part.freeform_features.size(), brep.status_summary.c_str());
    for (int fi = 0; fi < static_cast<int>(part.freeform_features.size()); ++fi) {
        auto &ft = part.freeform_features[fi];
        ImGui::PushID(fi);
        bool enabled = !ft.suppressed;
        if (ImGui::Checkbox("##act", &enabled)) {
            on_push_undo();
            ft.suppressed = !enabled;
            detach_picked_face(part);
            on_build_occt();
        }
        ImGui::SameLine();
        if (ft.op == FreeformOpKind::TwistedLoft) {
            ImGui::Text("%d. %s (%.1f mm, %+.1f deg)", fi + 1, op_label_str(ft.op),
                        ft.loft_offset_m * 1000.0f, ft.angle_deg);
        } else if (ft.op == FreeformOpKind::Revolve) {
            ImGui::Text("%d. Revolve (%.1f deg)", fi + 1, ft.angle_deg);
        } else if (ft.op == FreeformOpKind::ExtrudeBoss || ft.op == FreeformOpKind::ExtrudeCut) {
            ImGui::Text("%d. %s (%.1f mm)", fi + 1, op_label_str(ft.op), ft.depth_m * 1000.0f);
        } else if (ft.op == FreeformOpKind::Fillet || ft.op == FreeformOpKind::Chamfer ||
                   ft.op == FreeformOpKind::Shell || ft.op == FreeformOpKind::DirectPushPull) {
            ImGui::Text("%d. %s (%.1f mm)", fi + 1, op_label_str(ft.op), ft.radius_m * 1000.0f);
        } else {
            ImGui::Text("%d. %s", fi + 1, op_label_str(ft.op));
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Del") && part.freeform_features.size() > 1) {
            on_push_undo();
            part.freeform_features.erase(part.freeform_features.begin() + fi);
            detach_picked_face(part);
            on_build_occt();
            ImGui::PopID();
            break;
        }
        ImGui::PopID();
    }

    ImGui::End();
}

} // namespace aerolab
