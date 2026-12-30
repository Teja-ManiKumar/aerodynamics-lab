#include "cad_mesh_builder.hpp"
#include "freeform_sketch_cad.hpp"

#include "lab/bioinspired.hpp"
#include "lab/flight_rk4.hpp"
#include "lab/mass_properties.hpp"
#include "lab/standard_library.hpp"
#include "lab/whole_aircraft.hpp"
#include "lab/multiphysics_and_rockets.hpp"
#include "lab/human_scale.hpp"
#include "lab/flight_sciences_ext.hpp"
#include "lab/controls_and_systems.hpp"
#include "lab/engineering_document.hpp"
#include "lab/peer_bundle.hpp"
#include "lab/scientific_digest.hpp"
#include "lab/subsystems_and_survivability.hpp"
#include "lab/industrial_extensions.hpp"
#include "lab/thermal_physics.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <numbers>
#include <set>
#include <tuple>
#include <unordered_map>

namespace aerolab {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// The single-precision libm results can differ across platforms. Evaluate
// these geometry angles in double and round once to the mesh precision.
float mesh_sin(float angle) {
    return static_cast<float>(std::sin(static_cast<double>(angle)));
}

float mesh_cos(float angle) {
    return static_cast<float>(std::cos(static_cast<double>(angle)));
}

std::string flight_battery_name(int cells) {
    return "flight_battery_" + std::to_string(cells) + "s";
}

float wing_propeller_diameter_m(const AircraftDesignParams &p) {
    const float scale = p.family == VehicleFamily::MorphingWing ? 0.68f :
                        p.family == VehicleFamily::FlyingWing ? 0.78f : 0.9f;
    return p.prop_diameter_m * scale;
}

struct Vec3 {
    float x, y, z;
};

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }

Vec3 cross_v(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec3 normalize_v(Vec3 v) {
    const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (len <= 1e-7f) return {0.0f, 0.0f, 1.0f};
    return {v.x / len, v.y / len, v.z / len};
}

Vec3 rotate_z(Vec3 v, float rad) {
    const float c = mesh_cos(rad);
    const float s = mesh_sin(rad);
    return {v.x * c - v.y * s, v.x * s + v.y * c, v.z};
}

Vec3 rotate_y(Vec3 v, float rad) {
    const float c = std::cos(rad);
    const float s = std::sin(rad);
    return {v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

Vec3 rotate_x(Vec3 v, float rad) {
    const float c = std::cos(rad);
    const float s = std::sin(rad);
    return {v.x, v.y * c - v.z * s, v.y * s + v.z * c};
}

Vec3 rotate_quat_wxyz(const std::array<double, 4> &q_in, Vec3 v) {
    const double n = std::sqrt(q_in[0] * q_in[0] + q_in[1] * q_in[1] + q_in[2] * q_in[2] + q_in[3] * q_in[3]);
    if (n < 1e-12) return v;
    const double w = q_in[0] / n;
    const double qx = q_in[1] / n;
    const double qy = q_in[2] / n;
    const double qz = q_in[3] / n;
    const double tx = 2.0 * (qy * v.z - qz * v.y);
    const double ty = 2.0 * (qz * v.x - qx * v.z);
    const double tz = 2.0 * (qx * v.y - qy * v.x);
    return {
        static_cast<float>(v.x + w * tx + (qy * tz - qz * ty)),
        static_cast<float>(v.y + w * ty + (qz * tx - qx * tz)),
        static_cast<float>(v.z + w * tz + (qx * ty - qy * tx)),
    };
}

void transform_scene_range_se3(GeneratedCADScene &out, std::size_t v_start, std::size_t e_start,
                               const std::array<double, 4> &q_wxyz, Vec3 t_world) {
    for (std::size_t i = v_start; i < out.vertices.size(); ++i) {
        auto &vx = out.vertices[i];
        const Vec3 pw = t_world + rotate_quat_wxyz(q_wxyz, {vx.px, vx.py, vx.pz});
        const Vec3 nw = normalize_v(rotate_quat_wxyz(q_wxyz, {vx.nx, vx.ny, vx.nz}));
        vx.px = pw.x; vx.py = pw.y; vx.pz = pw.z;
        vx.nx = nw.x; vx.ny = nw.y; vx.nz = nw.z;
    }
    for (std::size_t i = e_start; i < out.cad_edges.size(); ++i) {
        auto &ed = out.cad_edges[i];
        const Vec3 pw = t_world + rotate_quat_wxyz(q_wxyz, {ed.px, ed.py, ed.pz});
        ed.px = pw.x; ed.py = pw.y; ed.pz = pw.z;
    }
}

void push_edge(GeneratedCADScene &out, Vec3 a, Vec3 b, float r = 0.12f, float g = 0.16f, float bl = 0.22f) {
    out.cad_edges.push_back({a.x, a.y, a.z, r, g, bl});
    out.cad_edges.push_back({b.x, b.y, b.z, r, g, bl});
}

void add_explode_guide(GeneratedCADScene &out, Vec3 a, Vec3 b) {
    for (int s = 0; s < 5; ++s) {
        const float t0 = static_cast<float>(s) / 5.0f;
        const float t1 = t0 + 0.12f;
        const Vec3 p0{a.x + (b.x - a.x) * t0, a.y + (b.y - a.y) * t0, a.z + (b.z - a.z) * t0};
        const Vec3 p1{a.x + (b.x - a.x) * t1, a.y + (b.y - a.y) * t1, a.z + (b.z - a.z) * t1};
        out.wake_lines.push_back({p0.x, p0.y, p0.z, 0.92f, 0.55f, 0.16f});
        out.wake_lines.push_back({p1.x, p1.y, p1.z, 0.92f, 0.55f, 0.16f});
    }
}

inline void push_tri_idx(GeneratedCADScene &out, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    out.indices.push_back(a);
    out.indices.push_back(b);
    out.indices.push_back(c);
    out.tri_solid_ids.push_back(out.active_solid_id);
}

void push_quad(GeneratedCADScene &out, Vec3 a, Vec3 b, Vec3 c, Vec3 d,
               float r, float g, float bl, float cp = 0.0f, bool outline = true) {
    const Vec3 n = normalize_v(cross_v(b - a, c - a));
    const auto base = static_cast<std::uint32_t>(out.vertices.size());
    out.vertices.push_back({a.x, a.y, a.z, n.x, n.y, n.z, r, g, bl, cp});
    out.vertices.push_back({b.x, b.y, b.z, n.x, n.y, n.z, r, g, bl, cp});
    out.vertices.push_back({c.x, c.y, c.z, n.x, n.y, n.z, r, g, bl, cp});
    out.vertices.push_back({d.x, d.y, d.z, n.x, n.y, n.z, r, g, bl, cp});
    push_tri_idx(out, base + 0, base + 1, base + 2);
    push_tri_idx(out, base + 0, base + 2, base + 3);
    if (outline) {
        push_edge(out, a, b);
        push_edge(out, b, c);
        push_edge(out, c, d);
        push_edge(out, d, a);
    }
}

void add_oriented_box(GeneratedCADScene &out, Vec3 center, Vec3 size, float yaw_rad,
                      float r, float g, float bl, float cp = 0.0f) {
    out.begin_solid();
    const float hx = size.x * 0.5f;
    const float hy = size.y * 0.5f;
    const float hz = size.z * 0.5f;
    std::array<Vec3, 8> p = {{
        {-hx, -hy, -hz}, {hx, -hy, -hz}, {hx, hy, -hz}, {-hx, hy, -hz},
        {-hx, -hy, hz},  {hx, -hy, hz},  {hx, hy, hz},  {-hx, hy, hz},
    }};
    for (auto &pt : p) {
        pt = rotate_z(pt, yaw_rad) + center;
    }
    push_quad(out, p[3], p[2], p[1], p[0], r, g, bl, cp);
    push_quad(out, p[4], p[5], p[6], p[7], r, g, bl, cp);
    push_quad(out, p[0], p[1], p[5], p[4], r, g, bl, cp);
    push_quad(out, p[1], p[2], p[6], p[5], r, g, bl, cp);
    push_quad(out, p[2], p[3], p[7], p[6], r, g, bl, cp);
    push_quad(out, p[3], p[0], p[4], p[7], r, g, bl, cp);
}

void add_cylinder_z(GeneratedCADScene &out, Vec3 center, float radius, float height, int segs,
                    float r, float g, float bl, float cp = 0.0f, Vec3 tilt_euler_y = {0, 0, 0}) {
    out.begin_solid();
    const float hz = height * 0.5f;
    std::vector<Vec3> top_pts(segs), bot_pts(segs);
    for (int i = 0; i < segs; ++i) {
        const float a = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(segs);
        Vec3 pt_t{radius * std::cos(a), radius * std::sin(a), hz};
        Vec3 pt_b{radius * std::cos(a), radius * std::sin(a), -hz};
        if (std::abs(tilt_euler_y.y) > 1e-5f) {
            pt_t = rotate_y(pt_t, tilt_euler_y.y);
            pt_b = rotate_y(pt_b, tilt_euler_y.y);
        }
        top_pts[i] = pt_t + center;
        bot_pts[i] = pt_b + center;
    }
    const auto top_c_idx = static_cast<std::uint32_t>(out.vertices.size());
    Vec3 top_c = center + rotate_y({0.0f, 0.0f, hz}, tilt_euler_y.y);
    Vec3 bot_c = center + rotate_y({0.0f, 0.0f, -hz}, tilt_euler_y.y);
    Vec3 up_n = normalize_v(rotate_y({0.0f, 0.0f, 1.0f}, tilt_euler_y.y));
    out.vertices.push_back({top_c.x, top_c.y, top_c.z, up_n.x, up_n.y, up_n.z, r, g, bl, cp});
    out.vertices.push_back({bot_c.x, bot_c.y, bot_c.z, -up_n.x, -up_n.y, -up_n.z, r, g, bl, cp});

    for (int i = 0; i < segs; ++i) {
        const int next = (i + 1) % segs;
        push_quad(out, bot_pts[i], bot_pts[next], top_pts[next], top_pts[i], r, g, bl, cp, false);
        push_edge(out, top_pts[i], top_pts[next]);
        push_edge(out, bot_pts[i], bot_pts[next]);

        const auto v_base = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({top_pts[i].x, top_pts[i].y, top_pts[i].z, up_n.x, up_n.y, up_n.z, r, g, bl, cp});
        out.vertices.push_back({top_pts[next].x, top_pts[next].y, top_pts[next].z, up_n.x, up_n.y, up_n.z, r, g, bl, cp});
        push_tri_idx(out, top_c_idx, v_base, v_base + 1);

        const auto vb_base = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({bot_pts[next].x, bot_pts[next].y, bot_pts[next].z, -up_n.x, -up_n.y, -up_n.z, r, g, bl, cp});
        out.vertices.push_back({bot_pts[i].x, bot_pts[i].y, bot_pts[i].z, -up_n.x, -up_n.y, -up_n.z, r, g, bl, cp});
        push_tri_idx(out, top_c_idx + 1, vb_base, vb_base + 1);
    }
}

void add_hollow_duct(GeneratedCADScene &out, Vec3 center, float inner_r, float outer_r, float length_m,
                     int segs, float r, float g, float bl, Vec3 tilt_euler_y = {0.0f, 0.0f, 0.0f}) {
    out.begin_solid();
    const float hx = length_m * 0.5f;
    std::vector<Vec3> f_out(segs), b_out(segs), f_in(segs), b_in(segs);
    for (int i = 0; i < segs; ++i) {
        const float a = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(segs);
        const float ca = std::cos(a), sa = std::sin(a);
        f_out[i] = center + rotate_y({outer_r * ca, outer_r * sa, hx}, tilt_euler_y.y);
        b_out[i] = center + rotate_y({outer_r * ca, outer_r * sa, -hx}, tilt_euler_y.y);
        f_in[i] = center + rotate_y({inner_r * ca, inner_r * sa, hx}, tilt_euler_y.y);
        b_in[i] = center + rotate_y({inner_r * ca, inner_r * sa, -hx}, tilt_euler_y.y);
    }
    for (int i = 0; i < segs; ++i) {
        const int n = (i + 1) % segs;
        push_quad(out, b_out[i], b_out[n], f_out[n], f_out[i], r, g, bl, -0.3f, false);
        push_quad(out, f_in[i], f_in[n], b_in[n], b_in[i], r * 0.78f, g * 0.82f, bl * 0.88f, -0.5f, false);
        push_quad(out, f_in[n], f_in[i], f_out[i], f_out[n], r, g, bl, 0.0f, false);
        push_quad(out, b_out[n], b_out[i], b_in[i], b_in[n], r, g, bl, 0.0f, false);
        push_edge(out, f_out[i], f_out[n]);
        push_edge(out, b_out[i], b_out[n]);
        push_edge(out, f_in[i], f_in[n]);
    }
}

void add_twisted_propeller(GeneratedCADScene &out, Vec3 hub, float diameter_m, float pitch_deg,
                           int blades, float tilt_y_rad, bool highlight, float tilt_x_rad = 0.0f, float spin_rad = 0.0f,
                           const CustomPartParams *custom = nullptr) {
    const float r_base = highlight ? 0.19f : 0.24f;
    const float g_base = highlight ? 0.45f : 0.52f;
    const float b_base = highlight ? 0.88f : 0.86f;
    PropellerLoftProfile loft{};
    if (custom) {
        if (const char *error = pitched_propeller_input_error(*custom, pitch_deg)) {
            out.custom_part_validity = GeometryValidityStatus::Failed;
            out.custom_part_validity_reason = error;
            out.has_authoritative_custom_mass = false;
            out.has_approximate_preview_geometry = true;
            return;
        }
        loft = propeller_loft_profile(*custom, pitch_deg, 0.0f);
    }
    if (custom && custom->hole_radius_m > 0.0f) {
        add_hollow_duct(out, hub, custom->hole_radius_m, loft.hub_radius_m, custom->thickness_m,
                        32, 0.30f, 0.35f, 0.42f);
    } else {
        add_cylinder_z(out, hub, custom ? loft.hub_radius_m : diameter_m * 0.055f,
                       custom ? custom->thickness_m : 0.024f, 16, 0.30f, 0.35f, 0.42f, 0.0f, {0.0f, tilt_y_rad, 0.0f});
    }

    const float radius = diameter_m * 0.5f;
    const int n_radial = custom ? 1 : 9;
    const auto airfoil = custom ? std::vector<AirfoilSectionPoint>{} : sample_naca4_airfoil("4412", 8);
    const int n_prof = static_cast<int>(custom ? loft.section.size() : airfoil.size());

    for (int b = 0; b < blades; ++b) {
        out.begin_solid();
        const float az0 = spin_rad + 2.0f * kPi * static_cast<float>(b) / static_cast<float>(blades);
        std::vector<std::vector<Vec3>> rings(n_radial + 1, std::vector<Vec3>(n_prof));
        std::vector<float> radial_cp(n_radial + 1, 0.0f);

        for (int i = 0; i <= n_radial; ++i) {
            if (custom) {
                const float station = i == 0 ? loft.root_radius_m : loft.tip_station_m;
                const float scale = i == 0 ? 1.0f : loft.tip_scale;
                for (int j = 0; j < n_prof; ++j) {
                    const auto &pt = loft.section[j];
                    rings[i][j] = hub + rotate_z({station, pt[0] * scale, pt[1] * scale}, az0);
                }
                continue;
            }
            const float u = 0.14f + 0.86f * (static_cast<float>(i) / static_cast<float>(n_radial));
            const float r_pos = u * radius;
            const float chord = radius * (0.14f + 0.11f * mesh_sin(u * kPi)) * (1.0f - 0.35f * u * u);
            const float local_twist_rad = (pitch_deg * kPi / 180.0f) * (1.35f - 0.72f * u);
            const float twist_cos = mesh_cos(local_twist_rad);
            const float twist_sin = mesh_sin(local_twist_rad);
            radial_cp[i] = -1.2f * std::sin(u * kPi * 0.9f);

            for (int j = 0; j < n_prof; ++j) {
                const float xc = (airfoil[j].x - 0.32f) * chord;
                const float zc = airfoil[j].z * chord * 0.85f;
                const float cx_t = xc * twist_cos - zc * twist_sin;
                const float cz_t = xc * twist_sin + zc * twist_cos;
                Vec3 local{r_pos, cx_t, cz_t};
                local = rotate_z(local, az0);
                if (std::abs(tilt_y_rad) > 1e-5f) {
                    local = rotate_y(local, tilt_y_rad);
                }
                if (std::abs(tilt_x_rad) > 1e-5f) {
                    local = rotate_x(local, tilt_x_rad);
                }
                rings[i][j] = hub + local;
            }
        }
        for (int i = 0; i < n_radial; ++i) {
            const float cp_mid = 0.5f * (radial_cp[i] + radial_cp[i + 1]);
            for (int j = 0; j < n_prof; ++j) {
                const int jn = (j + 1) % n_prof;
                push_quad(out, rings[i][j], rings[i][jn], rings[i + 1][jn], rings[i + 1][j],
                          r_base, g_base, b_base, cp_mid, false);
            }
            push_edge(out, rings[i][0], rings[i + 1][0]);
            push_edge(out, rings[i][n_prof / 2], rings[i + 1][n_prof / 2]);
        }
        // Watertight root and tip caps matching outward edge orientation
        auto add_ring_cap = [&](const std::vector<Vec3> &ring, bool flip_winding, float cp_cap) {
            Vec3 ctr{0.0f, 0.0f, 0.0f};
            for (const auto &pt : ring) ctr = ctr + pt;
            ctr = ctr * (1.0f / static_cast<float>(ring.size()));
            const Vec3 cap_n = normalize_v(cross_v(ring[0] - ctr, ring[1] - ctr)) * (flip_winding ? 1.0f : -1.0f);
            const auto c_idx = static_cast<std::uint32_t>(out.vertices.size());
            out.vertices.push_back({ctr.x, ctr.y, ctr.z, cap_n.x, cap_n.y, cap_n.z, r_base, g_base, b_base, cp_cap});
            for (int j = 0; j < n_prof; ++j) {
                const int jn = (j + 1) % n_prof;
                const Vec3 &p0 = ring[flip_winding ? jn : j];
                const Vec3 &p1 = ring[flip_winding ? j : jn];
                const auto v0 = static_cast<std::uint32_t>(out.vertices.size());
                out.vertices.push_back({p0.x, p0.y, p0.z, cap_n.x, cap_n.y, cap_n.z, r_base, g_base, b_base, cp_cap});
                out.vertices.push_back({p1.x, p1.y, p1.z, cap_n.x, cap_n.y, cap_n.z, r_base, g_base, b_base, cp_cap});
                push_tri_idx(out, c_idx, v0, v0 + 1);
            }
        };
        add_ring_cap(rings.front(), true, radial_cp.front());
        add_ring_cap(rings.back(), false, radial_cp.back());
        for (int j = 0; j < n_prof; ++j) {
            push_edge(out, rings.back()[j], rings.back()[(j + 1) % n_prof]);
        }
    }
}

void add_lofted_wing(GeneratedCADScene &out, Vec3 root_le_center, float span_m, float cr, float ct,
                     float sweep_deg, float dihedral_deg, float twist_tip_deg,
                     const std::string &airfoil_code, float r, float g, float b, bool emit_wake,
                     float wing_tip_flex_m = 0.0f, float elevon_deflect_deg = 0.0f) {
    out.begin_solid();
    const auto sec = sample_naca4_airfoil(airfoil_code, 16);
    const int n_sec = static_cast<int>(sec.size());
    const int n_half = 8;
    const float sweep_tan = std::tan(sweep_deg * kPi / 180.0f);
    const float dih_tan = std::tan(dihedral_deg * kPi / 180.0f);
    const float elevon_rad = elevon_deflect_deg * kPi / 180.0f;

    for (int side : {-1, 1}) {
        std::vector<std::vector<Vec3>> ribs(n_half + 1, std::vector<Vec3>(n_sec));
        std::vector<float> cp_span(n_half + 1, 0.0f);
        for (int s_i = 0; s_i <= n_half; ++s_i) {
            const float eta = static_cast<float>(s_i) / static_cast<float>(n_half);
            const float y = static_cast<float>(side) * eta * (span_m * 0.5f);
            const float chord = cr + (ct - cr) * eta;
            const float dx_le = std::abs(y) * sweep_tan;
            const float dz_dihedral = std::abs(y) * dih_tan + wing_tip_flex_m * (eta * eta);
            const float twist_rad = (twist_tip_deg * kPi / 180.0f) * eta;
            cp_span[s_i] = -1.15f * std::sqrt(std::max(0.0f, 1.0f - eta * eta));

            for (int j = 0; j < n_sec; ++j) {
                const float lx = sec[j].x * chord;
                float lz = sec[j].z * chord;
                if (eta > 0.35f && sec[j].x > 0.72f) {
                    lz -= (sec[j].x - 0.72f) * chord * std::tan(elevon_rad) * (side > 0 ? 1.0f : -1.0f);
                }
                const float rx = (lx - 0.25f * chord) * std::cos(twist_rad) + lz * std::sin(twist_rad) + 0.25f * chord;
                const float rz = -(lx - 0.25f * chord) * std::sin(twist_rad) + lz * std::cos(twist_rad);
                ribs[s_i][j] = {
                    root_le_center.x - dx_le - rx, // aircraft nose faces +X, trailing edge -X
                    root_le_center.y + y,
                    root_le_center.z + dz_dihedral + rz,
                };
            }
        }
        for (int s_i = 0; s_i < n_half; ++s_i) {
            for (int j = 0; j < n_sec; ++j) {
                const int jn = (j + 1) % n_sec;
                const float cp_local = cp_span[s_i] * (sec[j].z >= 0.0f ? 1.0f : -0.35f);
                if (side > 0) {
                    push_quad(out, ribs[s_i][j], ribs[s_i][jn], ribs[s_i + 1][jn], ribs[s_i + 1][j],
                              r, g, b, cp_local, false);
                } else {
                    push_quad(out, ribs[s_i][jn], ribs[s_i][j], ribs[s_i + 1][j], ribs[s_i + 1][jn],
                              r, g, b, cp_local, false);
                }
            }
            push_edge(out, ribs[s_i][0], ribs[s_i + 1][0]);
            push_edge(out, ribs[s_i][n_sec / 2], ribs[s_i + 1][n_sec / 2]);
            if (s_i % 2 == 0) {
                for (int j = 0; j < n_sec; ++j) {
                    push_edge(out, ribs[s_i][j], ribs[s_i][(j + 1) % n_sec], 0.36f, 0.42f, 0.50f);
                }
            }
        }
        for (int j = 0; j < n_sec; ++j) {
            push_edge(out, ribs.back()[j], ribs.back()[(j + 1) % n_sec]);
        }
        // Watertight wingtip cap (excluding degenerate TE wrap if any)
        {
            const auto &tip_r = ribs.back();
            Vec3 tip_ctr{0.0f, 0.0f, 0.0f};
            for (const auto &pt : tip_r) tip_ctr = tip_ctr + pt;
            tip_ctr = tip_ctr * (1.0f / static_cast<float>(n_sec));
            const Vec3 tip_n{0.0f, static_cast<float>(side), 0.0f};
            const auto c_idx = static_cast<std::uint32_t>(out.vertices.size());
            out.vertices.push_back({tip_ctr.x, tip_ctr.y, tip_ctr.z, tip_n.x, tip_n.y, tip_n.z, r, g, b, cp_span.back()});
            for (int j = 0; j < n_sec; ++j) {
                const int jn = (j + 1) % n_sec;
                const Vec3 &p0 = (side > 0) ? tip_r[j] : tip_r[jn];
                const Vec3 &p1 = (side > 0) ? tip_r[jn] : tip_r[j];
                if (std::hypot(p1.x - p0.x, p1.z - p0.z) < 1e-6f && std::abs(p1.y - p0.y) < 1e-6f) continue;
                const auto v0 = static_cast<std::uint32_t>(out.vertices.size());
                out.vertices.push_back({p0.x, p0.y, p0.z, tip_n.x, tip_n.y, tip_n.z, r, g, b, cp_span.back()});
                out.vertices.push_back({p1.x, p1.y, p1.z, tip_n.x, tip_n.y, tip_n.z, r, g, b, cp_span.back()});
                push_tri_idx(out, c_idx, v0, v0 + 1);
            }
        }
        if (emit_wake) {
            for (int s_i = 1; s_i <= n_half; s_i += 2) {
                const Vec3 te = ribs[s_i][0];
                const Vec3 wake_end{te.x - span_m * 0.75f, te.y, te.z - 0.05f};
                out.wake_lines.push_back({te.x, te.y, te.z, 0.15f, 0.52f, 0.92f});
                out.wake_lines.push_back({wake_end.x, wake_end.y, wake_end.z, 0.55f, 0.78f, 0.98f});
            }
        }
    }
}

void add_fuselage_loft(GeneratedCADScene &out, Vec3 center, float length_m, float radius_m, float r, float g, float b) {
    out.begin_solid();
    const int n_stations = 12;
    const int n_ring = 16;
    std::vector<std::vector<Vec3>> rings(n_stations + 1, std::vector<Vec3>(n_ring));
    for (int i = 0; i <= n_stations; ++i) {
        const float u = static_cast<float>(i) / static_cast<float>(n_stations); // 0=tail (-X), 1=nose (+X)
        const float x = center.x + (u - 0.5f) * length_m;
        float scale = 0.0f;
        if (u < 0.72f) {
            scale = std::pow(u / 0.72f, 0.55f);
        } else {
            scale = std::sqrt(std::max(0.0f, 1.0f - std::pow((u - 0.72f) / 0.28f, 2.0f)));
        }
        scale = std::max(0.05f, scale);
        for (int j = 0; j < n_ring; ++j) {
            const float th = 2.0f * kPi * static_cast<float>(j) / static_cast<float>(n_ring);
            rings[i][j] = {x, center.y + radius_m * scale * std::cos(th), center.z + radius_m * scale * 1.1f * std::sin(th)};
        }
    }
    for (int i = 0; i < n_stations; ++i) {
        for (int j = 0; j < n_ring; ++j) {
            const int jn = (j + 1) % n_ring;
            push_quad(out, rings[i][j], rings[i][jn], rings[i + 1][jn], rings[i + 1][j], r, g, b, -0.2f, false);
        }
        if (i % 2 == 0) {
            for (int j = 0; j < n_ring; ++j) {
                push_edge(out, rings[i][j], rings[i][(j + 1) % n_ring], 0.32f, 0.38f, 0.46f);
            }
        }
    }
    // Watertight tail (-X) and nose (+X) caps
    auto add_fuse_cap = [&](const std::vector<Vec3> &ring, float cx, float nx_sign) {
        const Vec3 ctr{cx, center.y, center.z};
        const auto c_idx = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({ctr.x, ctr.y, ctr.z, nx_sign, 0.0f, 0.0f, r, g, b, -0.2f});
        for (int j = 0; j < n_ring; ++j) {
            const int jn = (j + 1) % n_ring;
            const Vec3 &p0 = (nx_sign > 0.0f) ? ring[j] : ring[jn];
            const Vec3 &p1 = (nx_sign > 0.0f) ? ring[jn] : ring[j];
            const auto v0 = static_cast<std::uint32_t>(out.vertices.size());
            out.vertices.push_back({p0.x, p0.y, p0.z, nx_sign, 0.0f, 0.0f, r, g, b, -0.2f});
            out.vertices.push_back({p1.x, p1.y, p1.z, nx_sign, 0.0f, 0.0f, r, g, b, -0.2f});
            push_tri_idx(out, c_idx, v0, v0 + 1);
        }
    };
    add_fuse_cap(rings.front(), center.x - 0.5f * length_m, -1.0f);
    add_fuse_cap(rings.back(), center.x + 0.5f * length_m, 1.0f);
}

void build_custom_sketch_solid(GeneratedCADScene &out, const AircraftDesignParams &params, Vec3 offset_m,
                               const FreeformBrepCache *brep = nullptr, float tess_scale = 1.0f,
                               const PbrAppearance *appearance = nullptr, bool apply_translucency = false) {
    const auto &part = params.active_part;
    out.begin_solid();
    const std::size_t v_start_all = out.vertices.size();
    const std::size_t tri_start_all = out.indices.size() / 3;
    const bool is_freeform = (part.freeform_mode || part.sketch_kind == SketchShapeKind::FreeformBrep);
    if (const char* error = part.parametric_input_error()) {
        out.custom_part_validity = GeometryValidityStatus::Failed;
        out.custom_part_validity_reason = error;
        out.has_authoritative_custom_mass = false;
        out.has_approximate_preview_geometry = true;
        return;
    }
    // Use exact OCCT B-Rep mesh and authoritative volume/mass for BOTH freeform parts AND parametric OCCT presets (N03).
    const char* unavailable_exact = part.unavailable_exact_preset();
    if (!unavailable_exact && brep && brep->has_occt_mesh && brep->occt_exact_brep &&
        brep->validity_status == GeometryValidityStatus::ValidAuthoritative &&
        !brep->vertices.empty() && !brep->indices.empty()) {
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (const auto &v : brep->vertices) {
            MeshVertex mv = v;
            mv.px += offset_m.x; mv.py += offset_m.y; mv.pz += offset_m.z;
            if (appearance) {
                mv.r = appearance->base_color[0];
                mv.g = appearance->base_color[1];
                mv.b = appearance->base_color[2];
            }
            out.vertices.push_back(mv);
        }
        const std::size_t n_tris = brep->indices.size() / 3;
        for (std::size_t ti = 0; ti < n_tris; ++ti) {
            const std::uint32_t i0 = base + brep->indices[3 * ti + 0];
            const std::uint32_t i1 = base + brep->indices[3 * ti + 1];
            const std::uint32_t i2 = base + brep->indices[3 * ti + 2];
            push_tri_idx(out, i0, i1, i2);
            const int fid = (ti < brep->tri_face_ids.size()) ? brep->tri_face_ids[ti] : -1;
            out.tri_face_ids.push_back(fid);
            if (part.picked_face_id >= 0 && fid == part.picked_face_id) {
                for (std::uint32_t vi : {i0, i1, i2}) {
                    out.vertices[vi].r = 0.96f; out.vertices[vi].g = 0.72f; out.vertices[vi].b = 0.14f;
                }
            }
        }
        if (appearance && apply_translucency && appearance->opacity < 0.98f) {
            const std::size_t total_tris = out.indices.size() / 3;
            out.tri_translucent_flags.resize(total_tris, 0);
            for (std::size_t ti = tri_start_all; ti < total_tris; ++ti) {
                out.tri_translucent_flags[ti] = 1;
            }
            out.custom_translucent_alpha = std::clamp(appearance->opacity, 0.08f, 0.96f);
        }
        for (const auto &ev : brep->edges) {
            out.cad_edges.push_back({ev.px + offset_m.x, ev.py + offset_m.y, ev.pz + offset_m.z, ev.r, ev.g, ev.b});
        }
        out.custom_part_volume_m3 = brep->volume_m3;
        out.custom_part_mass_kg = (brep->mass_kg > 1e-7) ? brep->mass_kg : (brep->volume_m3 * part.density_kg_m3);
        out.custom_part_validity = GeometryValidityStatus::ValidAuthoritative;
        out.has_authoritative_custom_mass = (brep->volume_m3 > 0.0);
        out.has_approximate_preview_geometry = false;
        out.custom_part_validity_reason = brep->healing_applied
                                              ? ("Valid OCCT B-Rep (healing disclosed: " + brep->healing_disclosure + ")")
                                              : "Valid OCCT B-Rep";
        return;
    }
    if (is_freeform && !part.freeform_sketch.entities.empty()) {
        // Non-authoritative responsive viewport preview ONLY: never report preview prism as authoritative B-Rep mass/volume.
        float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
        for (const auto &e : part.freeform_sketch.entities) {
            if (e.construction) continue;
            if (e.kind == FreeformEntityKind::Line) {
                min_x = std::min({min_x, e.x0, e.x1}); max_x = std::max({max_x, e.x0, e.x1});
                min_y = std::min({min_y, e.y0, e.y1}); max_y = std::max({max_y, e.y0, e.y1});
            } else if (e.kind == FreeformEntityKind::Circle || e.kind == FreeformEntityKind::Arc ||
                       e.kind == FreeformEntityKind::Polygon) {
                min_x = std::min(min_x, e.x0 - e.radius); max_x = std::max(max_x, e.x0 + e.radius);
                min_y = std::min(min_y, e.y0 - e.radius); max_y = std::max(max_y, e.y0 + e.radius);
            } else if (e.kind == FreeformEntityKind::Slot) {
                const float hx = 0.5f * std::max(e.x1, e.width_m);
                min_x = std::min(min_x, e.x0 - hx); max_x = std::max(max_x, e.x0 + hx);
                min_y = std::min(min_y, e.y0 - hx); max_y = std::max(max_y, e.y0 + hx);
            } else {
                for (const auto &pt : e.spline_pts) {
                    min_x = std::min(min_x, pt[0]); max_x = std::max(max_x, pt[0]);
                    min_y = std::min(min_y, pt[1]); max_y = std::max(max_y, pt[1]);
                }
            }
        }
        out.custom_part_volume_m3 = 0.0;
        out.custom_part_mass_kg = 0.0;
        out.has_authoritative_custom_mass = false;
        out.has_approximate_preview_geometry = true;
        if (brep && brep->validity_status == GeometryValidityStatus::Failed) {
            out.custom_part_validity = GeometryValidityStatus::Failed;
            out.custom_part_validity_reason = brep->failure_reason.empty() ? "OCCT B-Rep build failed" : brep->failure_reason;
        } else if (brep && brep->validity_status == GeometryValidityStatus::Pending) {
            out.custom_part_validity = GeometryValidityStatus::Pending;
            out.custom_part_validity_reason = "OCCT B-Rep build pending; displaying non-authoritative sketch preview";
        } else {
            out.custom_part_validity = GeometryValidityStatus::ApproximatePreview;
            out.custom_part_validity_reason = "Non-authoritative bounding-box preview (not B-Rep mass/CFD-ready)";
        }
        if (max_x > min_x && max_y > min_y) {
            const float depth = (!part.freeform_features.empty() ? std::max(0.004f, part.freeform_features[0].depth_m) : 0.030f);
            const Vec3 ctr{offset_m.x + 0.5f * (min_x + max_x), offset_m.y + 0.5f * (min_y + max_y), offset_m.z};
            // Distinct amber tint for non-authoritative preview wireframe/prism.
            add_oriented_box(out, ctr, {max_x - min_x, max_y - min_y, depth}, 0.0f, 0.85f, 0.52f, 0.16f, -0.2f);
        }
        return;
    }
    const int n_pat = std::max(1, part.circular_pattern_count);
    if (unavailable_exact) {
        out.has_authoritative_custom_mass = false;
        out.has_approximate_preview_geometry = true;
        out.custom_part_validity = GeometryValidityStatus::ApproximatePreview;
        out.custom_part_validity_reason = unavailable_exact;
    }
    if (part.is_stadium() && n_pat > 1) {
        // These copies rotate about a common centre and necessarily overlap.
        out.has_authoritative_custom_mass = false;
        out.has_approximate_preview_geometry = true;
        out.custom_part_validity = GeometryValidityStatus::ApproximatePreview;
        out.custom_part_validity_reason = "Overlapping plate pattern, no union volume or solver mesh";
    }
    const float w = part.is_stadium() ? part.width_m : std::max(0.01f, part.width_m);
    const float l = part.is_stadium() ? part.length_m : std::max(0.02f, part.length_m);
    const float t = part.is_stadium() ? part.thickness_m : std::max(0.003f, part.thickness_m);
    double unit_vol = 0.0;

    if (part.sketch_kind == SketchShapeKind::CustomPropeller) {
        add_twisted_propeller(out, offset_m, part.length_m, params.prop_pitch_deg,
                              part.propeller_blades(), 0.0f, true, 0.0f, 0.0f, &part);
        if (out.custom_part_validity == GeometryValidityStatus::Failed) return;
        unit_vol = part.propeller_preview_volume_m3();
    } else if (part.sketch_kind == SketchShapeKind::CustomBodyShell) {
        add_fuselage_loft(out, offset_m, std::max(0.20f, l * 2.2f), std::max(0.025f, w * 1.1f), 0.24f, 0.54f, 0.86f);
        // Thin-walled hollow composite fairing shell of wall thickness t
        unit_vol = 0.45 * 2.0 * kPi * (w * 1.1) * (l * 2.2) * std::min(static_cast<double>(t), 0.006);
    } else if (part.is_revolved_preset()) {
        const float r_outer = part.revolution_outer_radius_m();
        const float r_inner = part.revolution_inner_radius_m();
        const int segs = compute_chordal_circle_segments(r_outer, 0.0001f, tess_scale, 48, 256);
        add_hollow_duct(out, offset_m + Vec3{0.0f, 0.0f, t * 0.5f},
                        r_inner, r_outer, t, segs, 0.72f, 0.78f, 0.86f);
        unit_vol = std::acos(-1.0) * (static_cast<double>(r_outer) * r_outer - static_cast<double>(r_inner) * r_inner) * t;
    } else if (part.sketch_kind == SketchShapeKind::AirfoilSection) {
        const auto profile = airfoil_rib_profile(part);
        if (profile.empty()) {
            out.has_authoritative_custom_mass = false;
            out.has_approximate_preview_geometry = true;
            out.custom_part_validity = GeometryValidityStatus::Failed;
            out.custom_part_validity_reason = "Airfoil rib bore must fit completely inside the profile";
            return;
        }
        const double pi = std::acos(-1.0);
        const double bore = part.hole_radius_m;
        std::vector<std::array<float, 2>> perimeter;
        double twice_area = 0.0;
        const double max_angle = 2.0 * pi / compute_chordal_circle_segments(
            static_cast<float>(bore), 0.0001f, tess_scale, 48, 256);
        for (std::size_t i = 0; i < profile.size(); ++i) {
            const auto &a = profile[i];
            const auto &b = profile[(i + 1) % profile.size()];
            const double cross = static_cast<double>(a[0]) * b[1] - static_cast<double>(a[1]) * b[0];
            twice_area += cross;
            const int count = bore > 0.0 ? std::max(1, static_cast<int>(std::ceil(
                std::atan2(cross, static_cast<double>(a[0]) * b[0] + static_cast<double>(a[1]) * b[1]) / max_angle))) : 1;
            for (int j = 0; j < count; ++j) {
                const float f = static_cast<float>(j) / count;
                perimeter.push_back({a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])});
            }
        }
        const auto point = [&](std::size_t i, bool inner, bool top) {
            const auto &p = perimeter[i % perimeter.size()];
            const double scale = inner ? bore / std::hypot(static_cast<double>(p[0]), static_cast<double>(p[1])) : 1.0;
            return offset_m + Vec3{static_cast<float>(p[0] * scale), static_cast<float>(p[1] * scale), top ? t : 0.0f};
        };
        const auto cap = [&](Vec3 a, Vec3 b, Vec3 c, float normal_z) {
            const auto base = static_cast<std::uint32_t>(out.vertices.size());
            for (const auto p : {a, b, c})
                out.vertices.push_back({p.x, p.y, p.z, 0.0f, 0.0f, normal_z, 0.25f, 0.55f, 0.88f, 0.0f});
            push_tri_idx(out, base, base + 1, base + 2);
        };
        for (std::size_t i = 0; i < perimeter.size(); ++i) {
            const Vec3 ob0 = point(i, false, false), ob1 = point(i + 1, false, false);
            const Vec3 ot0 = point(i, false, true), ot1 = point(i + 1, false, true);
            push_quad(out, ob0, ob1, ot1, ot0, 0.25f, 0.55f, 0.88f, 0.0f, false);
            push_edge(out, ob0, ob1);
            push_edge(out, ot0, ot1);
            if (bore > 0.0) {
                const Vec3 ib0 = point(i, true, false), ib1 = point(i + 1, true, false);
                const Vec3 it0 = point(i, true, true), it1 = point(i + 1, true, true);
                push_quad(out, ib1, ib0, it0, it1, 0.20f, 0.43f, 0.68f, 0.0f, false);
                push_quad(out, it0, ot0, ot1, it1, 0.25f, 0.55f, 0.88f, 0.0f, false);
                push_quad(out, ib0, ib1, ob1, ob0, 0.25f, 0.55f, 0.88f, 0.0f, false);
                push_edge(out, ib0, ib1);
                push_edge(out, it0, it1);
            } else {
                cap(offset_m + Vec3{0.0f, 0.0f, t}, ot0, ot1, 1.0f);
                cap(offset_m, ob1, ob0, -1.0f);
            }
        }
        unit_vol = (0.5 * twice_area - pi * bore * bore) * t;
    } else if (part.is_radial_extrusion()) {
        // Match the OCCT circle/regular-hexagon boss and circular through-bore.
        const bool hex = part.sketch_kind == SketchShapeKind::HexMount;
        const double r_out = 0.5 * static_cast<double>(w);
        const double r_in = part.radial_bore_radius_m();
        const double pi = std::acos(-1.0);
        const double sector = pi / 3.0;
        const int circle_segs = compute_chordal_circle_segments(static_cast<float>(r_out), 0.0001f, tess_scale, 48, 256);
        const int segs = hex ? 6 * ((circle_segs + 5) / 6) : circle_segs;
        const auto point = [&](int i, bool inner, bool top) {
            const double angle = 2.0 * pi * (i % segs) / segs;
            double radius = inner ? r_in : r_out;
            if (hex && !inner) {
                radius *= std::cos(sector * 0.5) / std::cos(std::fmod(angle, sector) - sector * 0.5);
            }
            return offset_m + Vec3{static_cast<float>(radius * std::cos(angle)),
                                   static_cast<float>(radius * std::sin(angle)), top ? t : 0.0f};
        };
        const auto cap = [&](Vec3 a, Vec3 b, Vec3 c, float normal_z) {
            const auto base = static_cast<std::uint32_t>(out.vertices.size());
            for (const auto p : {a, b, c})
                out.vertices.push_back({p.x, p.y, p.z, 0.0f, 0.0f, normal_z, 0.72f, 0.79f, 0.86f, 0.0f});
            push_tri_idx(out, base, base + 1, base + 2);
        };
        for (int i = 0; i < segs; ++i) {
            const Vec3 ob0 = point(i, false, false), ob1 = point(i + 1, false, false);
            const Vec3 ot0 = point(i, false, true), ot1 = point(i + 1, false, true);
            push_quad(out, ob0, ob1, ot1, ot0, 0.72f, 0.79f, 0.86f, 0.0f, false);
            push_edge(out, ob0, ob1);
            push_edge(out, ot0, ot1);
            if (r_in > 0.0) {
                const Vec3 ib0 = point(i, true, false), ib1 = point(i + 1, true, false);
                const Vec3 it0 = point(i, true, true), it1 = point(i + 1, true, true);
                push_quad(out, ib1, ib0, it0, it1, 0.56f, 0.62f, 0.70f, 0.0f, false);
                push_quad(out, it0, ot0, ot1, it1, 0.72f, 0.79f, 0.86f, 0.0f, false);
                push_quad(out, ib0, ib1, ob1, ob0, 0.72f, 0.79f, 0.86f, 0.0f, false);
                push_edge(out, ib0, ib1);
                push_edge(out, it0, it1);
            } else {
                cap(offset_m + Vec3{0.0f, 0.0f, t}, ot0, ot1, 1.0f);
                cap(offset_m, ob1, ob0, -1.0f);
            }
        }
        const double outer_area = (hex ? 1.5 * std::sqrt(3.0) : pi) * r_out * r_out;
        unit_vol = (outer_area - pi * r_in * r_in) * t;
    } else if (part.sketch_kind == SketchShapeKind::RoundedPlate && !part.revolve_360) {
        // Exact stadium / rounded-rectangle slot profile of total length l, width w, thickness t, center bore hr.
        const float r_end = 0.5f * w;
        const float flat_half = std::max(0.0f, 0.5f * l - r_end);
        const float hr = part.hole_radius_m;
        // Include both longitudinal extrema. Radial projection of the long
        // straight edges alone leaves two large, flat chords across the bore.
        const int arc_segs = 2 * ((compute_chordal_circle_segments(r_end, 0.0001f, tess_scale, 48, 256) + 3) / 4);
        // Round the wider trig results to mesh precision at the same points on
        // each platform. The float libm paths can differ by one mesh ULP.
        const auto sine = [](float angle) { return static_cast<float>(std::sin(static_cast<double>(angle))); };
        const auto cosine = [](float angle) { return static_cast<float>(std::cos(static_cast<double>(angle))); };
        const auto polar_angle = [](float y, float x) {
            return static_cast<float>(std::atan2(static_cast<double>(y), static_cast<double>(x)));
        };
        const float half_angle = polar_angle(flat_half, r_end);
        const int side_segs = hr > 0 ? std::max(1, static_cast<int>(std::ceil(2 * half_angle * arc_segs / kPi))) : 1;
        for (int k = 0; k < n_pat; ++k) {
            const float yaw = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(n_pat);
            const float c = cosine(yaw);
            const float s = sine(yaw);
            const auto xform = [&](Vec3 q) -> Vec3 {
                return offset_m + Vec3{q.x * c - q.y * s, q.x * s + q.y * c, q.z};
            };
            std::vector<Vec3> loop_2d;
            loop_2d.reserve(2 * (arc_segs + side_segs));
            for (float sign : {1.0f, -1.0f}) {
                for (int i = 0; i < arc_segs; ++i) {
                    const float a = kPi * (static_cast<float>(i) / arc_segs - 0.5f);
                    const float x = i == 0 ? flat_half : flat_half + r_end * cosine(a);
                    loop_2d.push_back({sign * x, sign * r_end * sine(a), 0.0f});
                }
                if (flat_half > 0) {
                    for (int i = 0; i < side_segs; ++i) {
                        const float a = half_angle * (1 - 2.0f * i / side_segs);
                        const float x = i == 0 ? flat_half :
                            r_end * static_cast<float>(std::tan(static_cast<double>(a)));
                        loop_2d.push_back({sign * x, sign * r_end, 0.0f});
                    }
                }
            }
            const int np = static_cast<int>(loop_2d.size());
            const float z_bot = 0.0f;
            const float z_top = t;
            const float col_r = 0.72f, col_g = 0.77f, col_b = 0.84f;
            for (int i = 0; i < np; ++i) {
                const int in = (i + 1) % np;
                const Vec3 b0 = xform({loop_2d[i].x, loop_2d[i].y, z_bot});
                const Vec3 b1 = xform({loop_2d[in].x, loop_2d[in].y, z_bot});
                const Vec3 t0 = xform({loop_2d[i].x, loop_2d[i].y, z_top});
                const Vec3 t1 = xform({loop_2d[in].x, loop_2d[in].y, z_top});
                push_quad(out, b0, b1, t1, t0, col_r, col_g, col_b, 0.0f, false);
                push_edge(out, t0, t1);
                push_edge(out, b0, b1);
            }
            if (hr > 0) {
                for (int i = 0; i < np; ++i) {
                    const int in = (i + 1) % np;
                    const float ang0 = polar_angle(loop_2d[i].y, loop_2d[i].x);
                    const float ang1 = polar_angle(loop_2d[in].y, loop_2d[in].x);
                    const float x0 = hr * cosine(ang0), y0 = hr * sine(ang0);
                    const float x1 = hr * cosine(ang1), y1 = hr * sine(ang1);
                    const Vec3 hb0 = xform({x0, y0, z_bot});
                    const Vec3 hb1 = xform({x1, y1, z_bot});
                    const Vec3 ht0 = xform({x0, y0, z_top});
                    const Vec3 ht1 = xform({x1, y1, z_top});
                    push_quad(out, hb1, hb0, ht0, ht1, 0.56f, 0.62f, 0.70f, 0.0f, false);
                    push_edge(out, ht0, ht1);
                    push_edge(out, hb0, hb1);
                    const Vec3 ot0 = xform({loop_2d[i].x, loop_2d[i].y, z_top});
                    const Vec3 ot1 = xform({loop_2d[in].x, loop_2d[in].y, z_top});
                    push_quad(out, ht0, ot0, ot1, ht1, col_r, col_g, col_b, 0.0f, false);
                    const Vec3 ob0 = xform({loop_2d[i].x, loop_2d[i].y, z_bot});
                    const Vec3 ob1 = xform({loop_2d[in].x, loop_2d[in].y, z_bot});
                    push_quad(out, hb1, ob1, ob0, hb0, col_r, col_g, col_b, 0.0f, false);
                }
            } else {
                const Vec3 ct = xform({0.0f, 0.0f, z_top});
                const Vec3 cb = xform({0.0f, 0.0f, z_bot});
                const auto vct = static_cast<std::uint32_t>(out.vertices.size());
                out.vertices.push_back({ct.x, ct.y, ct.z, 0.0f, 0.0f, 1.0f, col_r, col_g, col_b, 0.0f});
                out.vertices.push_back({cb.x, cb.y, cb.z, 0.0f, 0.0f, -1.0f, col_r, col_g, col_b, 0.0f});
                for (int i = 0; i < np; ++i) {
                    const int in = (i + 1) % np;
                    const Vec3 ot0 = xform({loop_2d[i].x, loop_2d[i].y, z_top});
                    const Vec3 ot1 = xform({loop_2d[in].x, loop_2d[in].y, z_top});
                    const auto vt = static_cast<std::uint32_t>(out.vertices.size());
                    out.vertices.push_back({ot0.x, ot0.y, ot0.z, 0.0f, 0.0f, 1.0f, col_r, col_g, col_b, 0.0f});
                    out.vertices.push_back({ot1.x, ot1.y, ot1.z, 0.0f, 0.0f, 1.0f, col_r, col_g, col_b, 0.0f});
                    push_tri_idx(out, vct, vt, vt + 1);
                    const Vec3 ob0 = xform({loop_2d[i].x, loop_2d[i].y, z_bot});
                    const Vec3 ob1 = xform({loop_2d[in].x, loop_2d[in].y, z_bot});
                    const auto vb = static_cast<std::uint32_t>(out.vertices.size());
                    out.vertices.push_back({ob1.x, ob1.y, ob1.z, 0.0f, 0.0f, -1.0f, col_r, col_g, col_b, 0.0f});
                    out.vertices.push_back({ob0.x, ob0.y, ob0.z, 0.0f, 0.0f, -1.0f, col_r, col_g, col_b, 0.0f});
                    push_tri_idx(out, vct + 1, vb, vb + 1);
                }
            }
        }
        const double area_outer = (static_cast<double>(2.0f * flat_half) * w) + (kPi * r_end * r_end);
        const double area_hole = kPi * static_cast<double>(hr) * static_cast<double>(hr);
        unit_vol = (area_outer - area_hole) * static_cast<double>(t);
    } else {
        for (int k = 0; k < n_pat; ++k) {
            const float yaw = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(n_pat);
            const Vec3 arm_c = offset_m + rotate_z({l * 0.5f, 0.0f, 0.0f}, yaw);
            add_oriented_box(out, arm_c, {l, w, t}, yaw, 0.28f, 0.56f, 0.88f, -0.25f);
            if (part.hole_radius_m > 0.001f) {
                const Vec3 mount_c = offset_m + rotate_z({l, 0.0f, 0.0f}, yaw);
                add_cylinder_z(out, mount_c, w * 0.58f, t * 1.1f, 18, 0.34f, 0.62f, 0.90f, -0.1f);
            }
        }
        unit_vol = std::max(1e-6, static_cast<double>(l * w * t) - kPi * part.hole_radius_m * part.hole_radius_m * t);
    }

    const int pat_mult = (part.sketch_kind == SketchShapeKind::CustomBodyShell ||
                          part.sketch_kind == SketchShapeKind::CustomPropeller)
                             ? 1
                             : n_pat;
    out.custom_part_volume_m3 = unit_vol * static_cast<double>(pat_mult);
    out.custom_part_mass_kg = out.custom_part_volume_m3 * static_cast<double>(part.density_kg_m3);
    if (appearance) {
        for (std::size_t vi = v_start_all; vi < out.vertices.size(); ++vi) {
            out.vertices[vi].r = appearance->base_color[0];
            out.vertices[vi].g = appearance->base_color[1];
            out.vertices[vi].b = appearance->base_color[2];
        }
        if (apply_translucency && appearance->opacity < 0.98f) {
            const std::size_t total_tris = out.indices.size() / 3;
            out.tri_translucent_flags.resize(total_tris, 0);
            for (std::size_t ti = tri_start_all; ti < total_tris; ++ti) {
                out.tri_translucent_flags[ti] = 1;
            }
            out.custom_translucent_alpha = std::clamp(appearance->opacity, 0.08f, 0.96f);
        }
    }
}

lab::RocketSpaceflightParams rocket_inputs(const AircraftDesignParams &params) {
    lab::RocketSpaceflightParams rp;
    if (params.rocket_saturn_v_preset) {
        rp.dry_mass_stage1_kg = 131000.0;
        rp.prop_mass_stage1_kg = 2169000.0;
        rp.isp_stage1_s = 283.5;
        rp.dry_mass_stage2_kg = 36500.0;
        rp.prop_mass_stage2_kg = 443000.0;
        rp.isp_stage2_s = 421.0;
        rp.dry_mass_stage3_kg = 13500.0;
        rp.prop_mass_stage3_kg = 109000.0;
        rp.isp_stage3_s = 421.0;
        rp.payload_mass_kg = 46000.0;
        rp.liftoff_thrust_n = 34500000.0;
        rp.nose_radius_m = 1.20;
    } else {
        rp.prop_mass_stage1_kg = std::max(500.0, static_cast<double>(params.rocket_stage1_prop_kg));
        rp.prop_mass_stage2_kg = std::max(200.0, static_cast<double>(params.rocket_stage2_prop_kg));
        rp.isp_stage1_s = std::max(120.0, static_cast<double>(params.rocket_isp1_s));
        rp.payload_mass_kg = std::max(10.0, static_cast<double>(params.payload_mass_kg));
        rp.liftoff_thrust_n = std::max(10000.0, static_cast<double>(params.rocket_thrust_kn) * 1000.0);
        rp.nose_radius_m = std::max(0.05, static_cast<double>(params.rocket_nose_radius_m));
    }
    rp.reentry_speed_m_s = std::max(500.0, static_cast<double>(params.reentry_speed_km_s) * 1000.0);
    rp.reentry_altitude_m = std::max(25000.0, static_cast<double>(params.reentry_alt_km) * 1000.0);
    return rp;
}

} // namespace

std::vector<AirfoilSectionPoint> sample_naca4_airfoil(const std::string &code, int n_per_surface) {
    float m = 0.02f, p = 0.4f, t = 0.12f;
    if (code.size() == 4 && std::isdigit(static_cast<unsigned char>(code[0])) &&
        std::isdigit(static_cast<unsigned char>(code[1])) &&
        std::isdigit(static_cast<unsigned char>(code[2])) &&
        std::isdigit(static_cast<unsigned char>(code[3]))) {
        m = static_cast<float>(code[0] - '0') / 100.0f;
        p = static_cast<float>(code[1] - '0') / 10.0f;
        t = std::max(0.04f, static_cast<float>((code[2] - '0') * 10 + (code[3] - '0')) / 100.0f);
    }
    const int n = std::max(6, n_per_surface);
    std::vector<AirfoilSectionPoint> upper(n), lower(n);
    for (int i = 0; i < n; ++i) {
        const float beta = kPi * static_cast<float>(i) / static_cast<float>(n - 1);
        const float x = 0.5f * (1.0f - std::cos(beta));
        const float yt = 5.0f * t * (0.2969f * std::sqrt(std::max(0.0f, x)) - 0.1260f * x -
                                     0.3516f * x * x + 0.2843f * x * x * x - 0.1036f * x * x * x * x);
        float yc = 0.0f, dyc = 0.0f;
        if (m > 0.0f && p > 0.05f && p < 0.95f) {
            if (x < p) {
                yc = (m / (p * p)) * (2.0f * p * x - x * x);
                dyc = (2.0f * m / (p * p)) * (p - x);
            } else {
                yc = (m / ((1.0f - p) * (1.0f - p))) * ((1.0f - 2.0f * p) + 2.0f * p * x - x * x);
                dyc = (2.0f * m / ((1.0f - p) * (1.0f - p))) * (p - x);
            }
        }
        const float th = std::atan(dyc);
        upper[i] = {x - yt * std::sin(th), yc + yt * std::cos(th)};
        lower[i] = {x + yt * std::sin(th), yc - yt * std::cos(th)};
    }
    std::vector<AirfoilSectionPoint> closed;
    closed.reserve(2 * n - 1);
    for (int i = n - 1; i >= 0; --i) closed.push_back(upper[i]);
    const bool closed_te = std::hypot(upper.back().x - lower.back().x, upper.back().z - lower.back().z) < 1e-5f;
    const int lower_end = closed_te ? (n - 1) : n;
    for (int i = 1; i < lower_end; ++i) closed.push_back(lower[i]);
    return closed;
}

std::vector<std::array<float, 2>> airfoil_rib_profile(const CustomPartParams &part) {
    if (part.sketch_kind != SketchShapeKind::AirfoilSection || part.revolve_360 || part.parametric_input_error()) return {};
    const auto section = sample_naca4_airfoil("2412", 32);
    float xmin = section.front().x, xmax = xmin, zmin = section.front().z, zmax = zmin;
    for (const auto &q : section) {
        xmin = std::min(xmin, q.x); xmax = std::max(xmax, q.x);
        zmin = std::min(zmin, q.z); zmax = std::max(zmax, q.z);
    }
    const float sx = std::max(0.02f, part.length_m) / (xmax - xmin);
    const float sy = std::max(0.01f, part.width_m) / (zmax - zmin);
    std::vector<std::array<float, 2>> profile;
    profile.reserve(section.size());
    for (const auto &q : section) {
        profile.push_back({(q.x - 0.5f * (xmin + xmax)) * sx, (q.z - 0.5f * (zmin + zmax)) * sy});
    }
    for (std::size_t i = 0; i < profile.size(); ++i) {
        const auto &a = profile[i];
        const auto &b = profile[(i + 1) % profile.size()];
        const double cross = static_cast<double>(a[0]) * b[1] - static_cast<double>(a[1]) * b[0];
        const double length = std::hypot(static_cast<double>(b[0]) - a[0], static_cast<double>(b[1]) - a[1]);
        if (!(length > 0.0) || cross <= length * part.hole_radius_m) return {};
    }
    return profile;
}

std::string compute_scene_mesh_sha256(const GeneratedCADScene &scene) {
    std::string raw;
    raw.reserve(scene.vertices.size() * 12 + scene.indices.size() * 4 + 32);
    auto append_pod = [&](const auto &v) {
        raw.append(reinterpret_cast<const char *>(&v), sizeof(v));
    };
    const std::uint64_t nv = scene.vertices.size();
    const std::uint64_t ni = scene.indices.size();
    append_pod(nv);
    append_pod(ni);
    for (const auto &v : scene.vertices) {
        append_pod(v.px);
        append_pod(v.py);
        append_pod(v.pz);
    }
    for (const auto &idx : scene.indices) {
        append_pod(idx);
    }
    const auto ordered_mesh = lab::sha256_hex(raw.data(), raw.size());
    if (scene.surface_to_analysis_triangle.empty()) return ordered_mesh;
    lab::ScientificDigest digest("native.analysis.standalone_occt.v1");
    digest.field("ordered_mesh", ordered_mesh);
    digest.field("face_ids", scene.tri_face_ids);
    digest.field("solid_ids", scene.tri_solid_ids);
    return digest.finish();
}

// Worker triangles can arrive in a different sequence or cyclic vertex order
// on a different OCCT build. Retain the winding and the owning face of each.
static bool has_exact_part_triangles(const GeneratedCADScene &scene) {
    return scene.assembly_parts.size() == 1 &&
        scene.assembly_parts.front().validity == ComponentValidityKind::ExactBrep &&
        !scene.indices.empty() && scene.tri_face_ids.size() == scene.indices.size() / 3;
}

static bool order_exact_part_triangles(GeneratedCADScene &scene) {
    if (!has_exact_part_triangles(scene)) return false;
    using Position = std::array<float, 3>;
    struct Triangle {
        std::array<Position, 3> positions;
        std::array<std::uint32_t, 3> indices;
        int face;
    };
    std::vector<Triangle> triangles;
    triangles.reserve(scene.tri_face_ids.size());
    for (std::size_t i = 0; i < scene.tri_face_ids.size(); ++i) {
        Triangle triangle{};
        triangle.face = scene.tri_face_ids[i];
        for (std::size_t corner = 0; corner < 3; ++corner) {
            const auto index = scene.indices[3*i + corner];
            const auto &v = scene.vertices[index];
            const Position position{v.px, v.py, v.pz};
            if (!std::all_of(position.begin(), position.end(), [](float value) { return std::isfinite(value); }))
                return false;
            triangle.positions[corner] = position;
            triangle.indices[corner] = index;
        }
        const auto first = std::min_element(triangle.positions.begin(), triangle.positions.end());
        std::rotate(triangle.indices.begin(), triangle.indices.begin() + (first - triangle.positions.begin()),
                    triangle.indices.end());
        std::rotate(triangle.positions.begin(), first, triangle.positions.end());
        triangles.push_back(triangle);
    }
    std::sort(triangles.begin(), triangles.end(), [](const Triangle &a, const Triangle &b) {
        return std::tie(a.face, a.positions) < std::tie(b.face, b.positions);
    });
    for (std::size_t i = 0; i < triangles.size(); ++i) {
        std::copy(triangles[i].indices.begin(), triangles[i].indices.end(), scene.indices.begin() + 3*i);
        scene.tri_face_ids[i] = triangles[i].face;
    }
    for (auto &v : scene.vertices) {
        if (v.px == 0.0f) v.px = 0.0f;
        if (v.py == 0.0f) v.py = 0.0f;
        if (v.pz == 0.0f) v.pz = 0.0f;
    }
    return true;
}

static void weld_scene_vertices_for_analysis(GeneratedCADScene &scene, bool map_surface_triangles = false) {
    if (scene.vertices.empty() || scene.indices.size() < 3) return;
    constexpr double kQ = 100000.0; // 0.01 mm spatial quantization
    std::map<std::tuple<long long, long long, long long, std::uint32_t>, std::uint32_t> pos_map;
    std::vector<MeshVertex> welded_v;
    welded_v.reserve(scene.vertices.size());
    std::vector<std::uint32_t> welded_i;
    std::vector<int> welded_f;
    std::vector<std::uint32_t> welded_s;
    welded_i.reserve(scene.indices.size());
    welded_f.reserve(scene.indices.size() / 3);
    welded_s.reserve(scene.indices.size() / 3);
    std::set<std::tuple<std::uint32_t, std::uint32_t, std::uint32_t>> seen_tri;
    const std::size_t nt = scene.indices.size() / 3;
    if (map_surface_triangles)
        scene.surface_to_analysis_triangle.assign(nt, std::numeric_limits<std::uint32_t>::max());
    auto intern_vertex = [&](std::uint32_t orig_vi, std::uint32_t solid_id) -> std::uint32_t {
        const auto &v = scene.vertices[orig_vi];
        const std::tuple<long long, long long, long long, std::uint32_t> key{
            static_cast<long long>(std::llround(static_cast<double>(v.px) * kQ)),
            static_cast<long long>(std::llround(static_cast<double>(v.py) * kQ)),
            static_cast<long long>(std::llround(static_cast<double>(v.pz) * kQ)),
            solid_id,
        };
        auto [it, ins] = pos_map.emplace(key, static_cast<std::uint32_t>(welded_v.size()));
        if (ins) welded_v.push_back(v);
        return it->second;
    };
    for (std::size_t t = 0; t < nt; ++t) {
        const std::uint32_t sid = (t < scene.tri_solid_ids.size()) ? scene.tri_solid_ids[t] : 0u;
        const auto i0 = intern_vertex(scene.indices[3 * t + 0], sid);
        const auto i1 = intern_vertex(scene.indices[3 * t + 1], sid);
        const auto i2 = intern_vertex(scene.indices[3 * t + 2], sid);
        if (i0 == i1 || i1 == i2 || i2 == i0) continue;
        const auto &a = welded_v[i0], &b = welded_v[i1], &c = welded_v[i2];
        const double ux = b.px - a.px, uy = b.py - a.py, uz = b.pz - a.pz;
        const double vx = c.px - a.px, vy = c.py - a.py, vz = c.pz - a.pz;
        const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
        if (std::sqrt(cx * cx + cy * cy + cz * cz) < 1e-11) continue;
        std::array<std::uint32_t, 3> sk{i0, i1, i2};
        std::sort(sk.begin(), sk.end());
        if (!seen_tri.insert({sk[0], sk[1], sk[2]}).second) continue;
        if (map_surface_triangles)
            scene.surface_to_analysis_triangle[t] = static_cast<std::uint32_t>(welded_i.size() / 3);
        welded_i.push_back(i0);
        welded_i.push_back(i1);
        welded_i.push_back(i2);
        welded_f.push_back(t < scene.tri_face_ids.size() ? scene.tri_face_ids[t] : -1);
        welded_s.push_back(sid);
    }
    // Check per connected vertex-shell orientation and flip inward shells if needed
    const std::size_t nv_w = welded_v.size();
    const std::size_t nt_w = welded_i.size() / 3;
    std::vector<std::vector<std::size_t>> v2t(nv_w);
    for (std::size_t t = 0; t < nt_w; ++t) {
        v2t[welded_i[3 * t]].push_back(t);
        v2t[welded_i[3 * t + 1]].push_back(t);
        v2t[welded_i[3 * t + 2]].push_back(t);
    }
    std::vector<bool> t_vis(nt_w, false);
    for (std::size_t t0 = 0; t0 < nt_w; ++t0) {
        if (t_vis[t0]) continue;
        std::vector<std::size_t> comp;
        std::vector<std::size_t> q{t0};
        t_vis[t0] = true;
        while (!q.empty()) {
            const std::size_t cur = q.back();
            q.pop_back();
            comp.push_back(cur);
            for (int k = 0; k < 3; ++k) {
                for (std::size_t nb : v2t[welded_i[3 * cur + k]]) {
                    if (!t_vis[nb]) {
                        t_vis[nb] = true;
                        q.push_back(nb);
                    }
                }
            }
        }
        double vol6 = 0.0;
        for (std::size_t t : comp) {
            const auto &a = welded_v[welded_i[3 * t]];
            const auto &b = welded_v[welded_i[3 * t + 1]];
            const auto &c = welded_v[welded_i[3 * t + 2]];
            vol6 += static_cast<double>(a.px) * (b.py * c.pz - b.pz * c.py) -
                    static_cast<double>(a.py) * (b.px * c.pz - b.pz * c.px) +
                    static_cast<double>(a.pz) * (b.px * c.py - b.py * c.px);
        }
        if (vol6 < 0.0) {
            for (std::size_t t : comp) {
                std::swap(welded_i[3 * t + 1], welded_i[3 * t + 2]);
            }
        }
    }
    scene.vertices = std::move(welded_v);
    scene.indices = std::move(welded_i);
    scene.tri_face_ids = std::move(welded_f);
    scene.tri_solid_ids = std::move(welded_s);
    scene.analysis_mesh_sha256 = compute_scene_mesh_sha256(scene);
}

static std::atomic<std::uint64_t> g_scene_geometry_version{1};

int compute_chordal_circle_segments(float radius_m, float max_sag_m, float quality_scale,
                                    int min_segs, int max_segs) {
    const float r = std::max(1e-4f, radius_m);
    const float s = std::clamp(max_sag_m / std::clamp(quality_scale, 0.4f, 2.5f), 1e-5f, 0.4f * r);
    const float cos_half = std::clamp(1.0f - s / r, -0.9999f, 0.9999f);
    const float theta = 2.0f * std::acos(cos_half);
    const int n = (theta > 1e-4f) ? static_cast<int>(std::ceil((2.0f * kPi) / theta)) : min_segs;
    return std::clamp(n, min_segs, max_segs);
}

std::vector<VtolDuctMount> compute_vtol_duct_mounts(const AircraftDesignParams &params) {
    std::vector<VtolDuctMount> mounts;
    const float tilt_rad = params.vtol_tilt_deg * kPi / 180.0f;
    const float y_off = params.wingspan_m * 0.42f;
    const float rot_d = params.prop_diameter_m;
    const std::array<float, 3> front_dir{std::sin(tilt_rad), 0.0f, std::cos(tilt_rad)};
    mounts.push_back({{0.26f, -y_off, 0.05f}, rot_d, params.vtol_tilt_deg, front_dir, true});
    mounts.push_back({{0.26f, +y_off, 0.05f}, rot_d, params.vtol_tilt_deg, front_dir, true});
    mounts.push_back({{-0.18f, -y_off, 0.05f}, rot_d, 0.0f, {0.0f, 0.0f, 1.0f}, false});
    mounts.push_back({{-0.18f, +y_off, 0.05f}, rot_d, 0.0f, {0.0f, 0.0f, 1.0f}, false});
    return mounts;
}

ScalarTransferFunction compute_scalar_transfer_function(
    ShadingMode shading, const AircraftDesignParams &params, const EmbeddedCfdFeaCache *cfd_fea,
    const GraphicsSettings *gfx) {
    ScalarTransferFunction tf;
    tf.unlit_scientific = gfx ? gfx->unlit_scientific : true;
    tf.preset = gfx ? gfx->colormap : ColormapPreset::ParaViewCoolWarm;
    if (shading == ShadingMode::StressVonMises) {
        tf.field = ScalarFieldId::StressVonMises;
        tf.field_label = "Von Mises";
        tf.units_label = "MPa";
        tf.data_min = 0.0f;
        tf.data_max = 1.0f;
        if (cfd_fea && cfd_fea->has_field && !cfd_fea->panel_vm_mpa.empty()) {
            float mn = std::numeric_limits<float>::infinity();
            float mx = -std::numeric_limits<float>::infinity();
            for (float v : cfd_fea->panel_vm_mpa) {
                if (std::isfinite(v)) { ++tf.valid_count; mn = std::min(mn, v); mx = std::max(mx, v); }
                else ++tf.nan_count;
            }
            if (tf.valid_count > 0) { tf.data_min = mn; tf.data_max = mx; tf.available = true; }
        } else {
            tf.available = false;
            tf.status_note = "Stress field not solved yet";
        }
    } else if (shading == ShadingMode::ViscousYPlusThermal) {
        tf.field = ScalarFieldId::WallYPlus;
        tf.field_label = "Wall y+";
        tf.units_label = "-";
        tf.data_min = 0.0f;
        tf.data_max = 120.0f;
        if (cfd_fea && cfd_fea->has_viscous_3d && !cfd_fea->panel_y_plus.empty()) {
            float mn = std::numeric_limits<float>::infinity();
            float mx = -std::numeric_limits<float>::infinity();
            for (float v : cfd_fea->panel_y_plus) {
                if (std::isfinite(v)) { ++tf.valid_count; mn = std::min(mn, v); mx = std::max(mx, v); }
                else ++tf.nan_count;
            }
            if (tf.valid_count > 0) {
                tf.data_min = mn;
                tf.data_max = std::max(mn + 1e-4f, mx);
                tf.available = true;
            }
        } else {
            tf.available = false;
            tf.status_note = "Run Viscous 3D CFD for y+";
        }
    } else if (shading == ShadingMode::PlasticCompositeDamage) {
        tf.field = ScalarFieldId::PlasticStrain;
        tf.field_label = "Damage FI / EqP";
        tf.units_label = "-";
        tf.data_min = 0.0f;
        tf.data_max = 1.0f;
        if (cfd_fea && cfd_fea->has_nonlinear_fea && !cfd_fea->panel_damage_fi.empty()) {
            float mn = std::numeric_limits<float>::infinity();
            float mx = -std::numeric_limits<float>::infinity();
            for (float v : cfd_fea->panel_damage_fi) {
                if (std::isfinite(v)) { ++tf.valid_count; mn = std::min(mn, v); mx = std::max(mx, v); }
                else ++tf.nan_count;
            }
            if (tf.valid_count > 0) {
                if (std::abs(mx - mn) <= 1e-9f * std::max(1.0f, std::abs(mx))) {
                    tf.field = ScalarFieldId::DamageGlobalSummary;
                    tf.is_global_only = true;
                    tf.available = false;
                    tf.data_min = mn;
                    tf.data_max = mx;
                    tf.status_note = "Global ply summary only (uniform across surface; not local field)";
                } else {
                    tf.data_min = mn;
                    tf.data_max = mx;
                    tf.available = true;
                }
            }
        } else if (cfd_fea && cfd_fea->has_nonlinear_fea && !cfd_fea->nonlinear_res.spatial_damage_field_available &&
                   cfd_fea->global_damage_fi > 0.0) {
            tf.field = ScalarFieldId::DamageGlobalSummary;
            tf.is_global_only = true;
            tf.available = false;
            tf.data_min = static_cast<float>(cfd_fea->global_damage_fi);
            tf.data_max = static_cast<float>(cfd_fea->global_damage_fi);
            tf.status_note = "Global worst-ply Hashin summary only (spatial local damage unavailable)";
        } else {
            tf.available = false;
            tf.status_note = "Run Nonlinear FEA for Damage/PEEQ";
        }
    } else if (shading == ShadingMode::SurfaceCurvature) {
        tf.field = ScalarFieldId::CurvatureH;
        tf.field_label = "Mean Curv H";
        tf.units_label = "1/m";
        tf.data_min = -1.5f;
        tf.data_max = 1.5f;
        tf.available = true;
    } else if (shading == ShadingMode::SurfaceCp || params.show_isosurface) {
        tf.field = ScalarFieldId::Cp;
        tf.field_label = "Pressure Cp";
        tf.units_label = "-";
        tf.data_min = -1.2f;
        tf.data_max = 1.0f;
        if (cfd_fea && cfd_fea->has_field && !cfd_fea->display_pressure_cp().empty()) {
            float mn = std::numeric_limits<float>::infinity();
            float mx = -std::numeric_limits<float>::infinity();
            for (float v : cfd_fea->display_pressure_cp()) {
                if (std::isfinite(v)) { ++tf.valid_count; mn = std::min(mn, v); mx = std::max(mx, v); }
                else ++tf.nan_count;
            }
            if (tf.valid_count > 0) { tf.data_min = mn; tf.data_max = mx; tf.available = true; }
        }
    }
    if (params.lock_scalar_range) {
        tf.disp_min = params.scalar_range_min;
        tf.disp_max = std::max(params.scalar_range_min + 1e-6f, params.scalar_range_max);
    } else {
        tf.disp_min = tf.data_min;
        tf.disp_max = (std::abs(tf.data_max - tf.data_min) < 1e-9f) ? (tf.data_min + 1.0f) : tf.data_max;
    }
    if (cfd_fea && cfd_fea->has_field) {
        const std::vector<float> *arr = nullptr;
        if (tf.field == ScalarFieldId::Cp) arr = &cfd_fea->display_pressure_cp();
        else if (tf.field == ScalarFieldId::StressVonMises) arr = &cfd_fea->panel_vm_mpa;
        else if (tf.field == ScalarFieldId::WallYPlus) arr = &cfd_fea->panel_y_plus;
        else if (tf.field == ScalarFieldId::PlasticStrain) arr = &cfd_fea->panel_damage_fi;
        if (arr) {
            for (float v : *arr) {
                if (!std::isfinite(v)) continue;
                if (v < tf.disp_min) ++tf.below_min_count;
                if (v > tf.disp_max) ++tf.above_max_count;
            }
        }
    }
    return tf;
}

GeneratedCADScene build_cad_analysis_scene(const AircraftDesignParams &params, const FreeformBrepCache *brep) {
    GeneratedCADScene s = build_cad_scene(
        params, -1, brep, nullptr, ShadingMode::ShadedEdges, SceneBuildPurpose::Analysis, nullptr);
    if (params.family == VehicleFamily::CustomPart && has_exact_part_triangles(s)) {
        GeneratedCADScene legacy;
        legacy.vertices = s.vertices;
        legacy.indices = s.indices;
        legacy.tri_face_ids = s.tri_face_ids;
        legacy.tri_solid_ids = s.tri_solid_ids;
        if (order_exact_part_triangles(s)) {
            weld_scene_vertices_for_analysis(legacy);
            s.legacy_analysis_mesh_sha256 = std::move(legacy.analysis_mesh_sha256);
            weld_scene_vertices_for_analysis(s, true);
            return s;
        }
    }
    weld_scene_vertices_for_analysis(s);
    return s;
}

GeneratedCADScene build_cad_scene(const AircraftDesignParams &params, int selected_part_idx, const FreeformBrepCache *brep,
                                  const EmbeddedCfdFeaCache *cfd_fea, ShadingMode shading, SceneBuildPurpose purpose,
                                  const GraphicsSettings *gfx, const PbrAppearance *custom_appearance) {
    const float tess_scale = gfx ? std::clamp(gfx->visual_tessellation_scale, 0.5f, 2.0f) : 1.0f;
    const bool allow_decorative = gfx ? gfx->enable_decorative_overlays : true;
    const bool is_analysis = (purpose == SceneBuildPurpose::Analysis);
    if (is_analysis) {
        selected_part_idx = -1;
        cfd_fea = nullptr;
        shading = ShadingMode::ShadedEdges;
    }
    if (params.family == VehicleFamily::Benchmark200) {
        return build_200part_benchmark_scene(selected_part_idx);
    }
    if (params.family == VehicleFamily::Benchmark2000) {
        return build_2000part_benchmark_scene(selected_part_idx);
    }
    GeneratedCADScene out;
    out.geometry_version = g_scene_geometry_version.fetch_add(1, std::memory_order_relaxed);
    const auto is_sel = [&](int idx) { return idx == selected_part_idx; };
    const bool apply_trans = !is_analysis && (shading == ShadingMode::ShadedEdges || shading == ShadingMode::ShadedOnly);
    if (!is_analysis && custom_appearance) {
        out.has_custom_pbr = true;
        out.custom_pbr_metallic = std::clamp(custom_appearance->metalness, 0.0f, 1.0f);
        out.custom_pbr_roughness = std::clamp(custom_appearance->roughness, 0.04f, 0.98f);
    }

    if (params.family == VehicleFamily::CustomPart) {
        build_custom_sketch_solid(out, params, {0.0f, 0.0f, 0.02f}, brep, tess_scale, custom_appearance, apply_trans);
        const std::uint32_t custom_sid = out.active_solid_id;
        {
            lab::StructuralMaterialSpec custom_mat{};
            const std::string req_mat_id = params.structural_material_id.empty() ? "cfrp_quasi_iso" : params.structural_material_id;
            if (custom_sid != 0 && lab::lookup_structural_material(req_mat_id, custom_mat)) {
                const bool custom_rho = params.active_part.custom_density_override ||
                    !params.active_part.density_provenance.starts_with("material_catalog:");
                SolidRegionMeta csm;
                csm.solid_id = custom_sid;
                csm.role_name = params.active_part.part_name;
                csm.material_id = custom_mat.id;
                csm.material_provenance = custom_rho
                                              ? (params.active_part.density_source() + ":" + custom_mat.id)
                                              : ("EXPLICIT_AUTHORED_MATERIAL:" + custom_mat.id);
                csm.density_kg_m3 = custom_rho ? static_cast<double>(params.active_part.density_kg_m3)
                                               : custom_mat.density_kg_m3;
                csm.youngs_modulus_pa = custom_mat.youngs_modulus_pa;
                csm.poisson_ratio = custom_mat.poisson_ratio;
                csm.thermal_expansion_per_k = custom_mat.thermal_expansion_per_k;
                csm.participate_structural = true;
                csm.material_resolved = true;
                out.solid_regions.push_back(std::move(csm));
            }
        }
        if (out.has_authoritative_custom_mass && out.custom_part_mass_kg > 0.0) {
            AssemblyPartSummary cps{params.active_part.part_name, params.active_part.material_name,
                                    out.custom_part_mass_kg, {0.0, 0.0, 0.02}, true};
            cps.solid_id = 1;
            cps.solid_count = out.active_solid_id;
            cps.validity = (brep && brep->has_occt_mesh && brep->occt_exact_brep &&
                            brep->validity_status == GeometryValidityStatus::ValidAuthoritative &&
                            !brep->vertices.empty() && !brep->indices.empty())
                               ? ComponentValidityKind::ExactBrep
                               : ComponentValidityKind::ProceduralParametric;
            cps.provenance = (cps.validity == ComponentValidityKind::ExactBrep) ? "OCCT_BREP_EXACT" : "PARAMETRIC_PREVIEW";
            cps.half_extents_m = {params.active_part.length_m * 0.5f, params.active_part.width_m * 0.5f, params.active_part.thickness_m * 0.5f};
            if (cps.validity == ComponentValidityKind::ExactBrep) {
                cps.position_m = brep->cog_m;
                cps.position_m[2] += 0.02;
                auto lo = std::array{brep->vertices.front().px, brep->vertices.front().py, brep->vertices.front().pz};
                auto hi = lo;
                for (const auto &vertex : brep->vertices) {
                    const std::array point{vertex.px, vertex.py, vertex.pz};
                    for (int axis = 0; axis < 3; ++axis) {
                        lo[axis] = std::min(lo[axis], point[axis]);
                        hi[axis] = std::max(hi[axis], point[axis]);
                    }
                }
                for (int axis = 0; axis < 3; ++axis) cps.half_extents_m[axis] = (hi[axis] - lo[axis]) * 0.5f;
            }
            out.assembly_parts.push_back(std::move(cps));
        }
        out.reference_area_m2 = static_cast<double>(params.active_part.width_m * params.active_part.length_m);
        out.aspect_ratio = static_cast<double>(params.active_part.length_m / std::max(0.01f, params.active_part.width_m));
    }

    const float spin = is_analysis ? 0.0f : params.spin_phase_rad;
    const float explode = is_analysis ? 0.0f : std::clamp(params.explode_factor, 0.0f, 1.5f);
    const float wing_flex_m = is_analysis ? 0.0f : std::clamp(0.008f * (params.airspeed_m_s / 25.0f) * (params.wingspan_m / 1.5f) *
                                             (1.0f + 0.04f * std::abs(params.alpha_deg)),
                                         0.0f, 0.065f);
    const float elevon_deg = is_analysis ? 0.0f : (params.rc_roll * 18.0f + params.rc_pitch * 12.0f);

    if (params.family == VehicleFamily::CustomPart) {
        // Keep CustomPart assembly clean while running mate transforms & scientific scalar transfer below.
    } else if (params.family == VehicleFamily::Multirotor) {
        const float fw = params.frame_width_m;
        const float hh = params.hub_height_m;
        lab::StructuralMaterialSpec frame_material, standoff_material;
        lab::lookup_structural_material(params.structural_material_id, frame_material);
        lab::lookup_structural_material("alu_6061_t6", standoff_material);
        const auto frame_region = [&](std::string role, const lab::StructuralMaterialSpec &material) {
            const bool resolved = !material.id.empty();
            out.solid_regions.push_back({out.active_solid_id, std::move(role), material.id,
                                         material.density_kg_m3, material.youngs_modulus_pa, material.poisson_ratio,
                                         material.thermal_expansion_per_k, true,
                                         resolved ? material.provenance_status : "UNRESOLVED_UNKNOWN_MATERIAL_ID",
                                         resolved});
        };
        const auto excluded_region = [&](std::string role) {
            out.solid_regions.push_back({out.active_solid_id, std::move(role), "", 0.0, 0.0, 0.0, 0.0,
                                         false, "OUTSIDE_FRAME_SCREENING", false});
        };
        // Upper & lower carbon fiber plates with 4 corner Aluminum standoffs + ISO 4762 bolts
        const float z_lo = -hh * 0.30f;
        const float z_hi = hh * 0.30f + 0.04f * explode;
        add_oriented_box(out, {0.0f, 0.0f, z_lo}, {fw, fw * 1.15f, 0.008f}, 0.0f,
                         is_sel(0) ? 0.25f : 0.22f, is_sel(0) ? 0.55f : 0.25f, is_sel(0) ? 0.90f : 0.30f);
        frame_region("lower_frame_plate", frame_material);
        add_oriented_box(out, {0.0f, 0.0f, z_hi}, {fw * 0.94f, fw * 1.08f, 0.008f}, 0.0f,
                         is_sel(0) ? 0.25f : 0.62f, is_sel(0) ? 0.55f : 0.66f, is_sel(0) ? 0.90f : 0.72f);
        frame_region("upper_frame_plate", frame_material);
        for (float sx : {-fw * 0.36f, fw * 0.36f}) {
            for (float sy : {-fw * 0.42f, fw * 0.42f}) {
                add_cylinder_z(out, {sx, sy, 0.0f}, 0.0045f, hh * 0.58f, 10, 0.78f, 0.82f, 0.88f);
                frame_region("frame_standoff", standoff_material);
                add_cylinder_z(out, {sx, sy, z_hi + 0.006f}, 0.0055f, 0.005f, 8, 0.42f, 0.46f, 0.52f);
                excluded_region("fastener_head");
            }
        }
        const float z_bat = z_hi + hh * 0.42f + 0.16f * explode;
        const float z_dome = -hh * 0.62f - 0.14f * explode;
        add_oriented_box(out, {0.0f, 0.0f, z_bat}, {fw * 0.78f, fw * 0.52f, hh * 0.65f}, 0.0f,
                         0.94f, 0.78f, 0.16f); // Top high-visibility LiPo pack
        excluded_region("battery_lipo_pack");
        add_oriented_box(out, {0.0f, 0.0f, z_bat + hh * 0.06f}, {fw * 0.20f, fw * 0.56f, hh * 0.70f}, 0.0f,
                         0.16f, 0.18f, 0.22f); // Kevlar battery strap
        excluded_region("battery_strap");
        add_oriented_box(out, {0.0f, 0.0f, z_dome}, {fw * 0.42f, fw * 0.42f, hh * 0.38f}, 0.0f,
                         0.20f, 0.52f, 0.84f); // Bottom flight stack / optical pod
        excluded_region("avionics_optical_pod");
        if (explode > 0.02f) {
            add_explode_guide(out, {0.0f, 0.0f, z_hi}, {0.0f, 0.0f, z_bat});
            add_explode_guide(out, {0.0f, 0.0f, z_lo}, {0.0f, 0.0f, z_dome});
        }

        {
            AssemblyPartSummary hub_part{"center_frame_plates_m3", "Carbon CFRP + Alu Standoffs", params.frame_mass_kg * 0.45, {0.0, 0.0, 0.0}};
            hub_part.half_extents_m = {fw * 0.5f, fw * 0.575f, std::max(0.01f, hh * 0.45f)};
            out.assembly_parts.push_back(std::move(hub_part));
            AssemblyPartSummary bat_part{flight_battery_name(params.battery_cells_s),
                                         "Battery " + std::to_string(params.battery_cells_s) + "S",
                                         params.battery_mass_kg, {0.0, 0.0, z_bat}};
            bat_part.half_extents_m = {fw * 0.39f, fw * 0.26f, std::max(0.01f, hh * 0.325f)};
            out.assembly_parts.push_back(std::move(bat_part));
            AssemblyPartSummary pay_part{"avionics_and_payload", "Pixhawk FC + Optical Pod", params.payload_mass_kg, {0.0, 0.0, z_dome}};
            pay_part.half_extents_m = {fw * 0.21f, fw * 0.21f, std::max(0.01f, hh * 0.19f)};
            out.assembly_parts.push_back(std::move(pay_part));
        }

        const int nr = std::clamp(params.rotor_count, 1, 32);
        const float active_prop_d = params.installed_prop_diameter_m();
        const int active_blades = params.installed_prop_blades();
        const double arm_mass_each = (params.frame_mass_kg * 0.55) / static_cast<double>(nr);
        for (int i = 0; i < nr; ++i) {
            const float angle = (nr == 2) ? (static_cast<float>(i) * kPi)
                                          : ((kPi / static_cast<float>(nr)) + 2.0f * kPi * static_cast<float>(i) / static_cast<float>(nr));
            const Vec3 tip = (nr == 1)
                                 ? Vec3{0.0f, 0.0f, z_hi + 0.025f}
                                 : Vec3{params.arm_length_m * mesh_cos(angle),
                                        params.arm_length_m * mesh_sin(angle), 0.015f};
            const Vec3 arm_c{tip.x * (0.5f + 0.14f * explode), tip.y * (0.5f + 0.14f * explode), 0.0f};
            const Vec3 m_pod = (nr == 1)
                                   ? Vec3{0.0f, 0.0f, z_hi + 0.032f + 0.10f * explode}
                                   : Vec3{tip.x * (1.0f + 0.25f * explode), tip.y * (1.0f + 0.25f * explode), tip.z + 0.10f * explode};
            const Vec3 prop_c{m_pod.x, m_pod.y, m_pod.z + 0.025f + 0.12f * explode};
            if (nr > 1) {
                // Dual-spar slotted truss arm + mid-boom green BLHeli ESC
                add_oriented_box(out, {arm_c.x, arm_c.y, arm_c.z + 0.008f}, {params.arm_length_m, 0.024f, 0.005f}, angle, 0.34f, 0.38f, 0.44f);
                frame_region("upper_arm_spar", frame_material);
                add_oriented_box(out, {arm_c.x, arm_c.y, arm_c.z - 0.008f}, {params.arm_length_m, 0.024f, 0.005f}, angle, 0.34f, 0.38f, 0.44f);
                frame_region("lower_arm_spar", frame_material);
                for (float u : {0.28f, 0.52f, 0.76f}) {
                    add_oriented_box(out, {tip.x * u, tip.y * u, arm_c.z}, {0.012f, 0.020f, 0.018f}, angle, 0.62f, 0.66f, 0.72f);
                    frame_region("arm_web", frame_material);
                }
                add_oriented_box(out, {arm_c.x * 1.15f, arm_c.y * 1.15f, arm_c.z + 0.014f}, {0.052f, 0.026f, 0.010f}, angle, 0.14f, 0.56f, 0.28f); // Green arm ESC
                excluded_region("arm_speed_controller");
            } else {
                // Single-rotor coax/monocopter mast
                add_cylinder_z(out, {0.0f, 0.0f, z_hi + 0.014f}, 0.014f, 0.036f, 14, 0.34f, 0.38f, 0.44f);
                frame_region("rotor_mast", frame_material);
            }
            // Visible copper stator core + anodized blue motor bell + silver spinner nut
            add_cylinder_z(out, {m_pod.x, m_pod.y, m_pod.z - 0.004f}, 0.021f, 0.014f, 16, 0.82f, 0.44f, 0.14f);
            excluded_region("motor_stator");
            add_cylinder_z(out, {m_pod.x, m_pod.y, m_pod.z + 0.009f}, 0.024f, 0.013f, 18, 0.16f, 0.44f, 0.78f);
            excluded_region("motor_bell");
            const auto first_propeller_solid = out.active_solid_id + 1;
            add_twisted_propeller(out, prop_c, active_prop_d,
                                  params.prop_pitch_deg, active_blades, 0.0f,
                                  is_sel(3 + i) || params.has_custom_rotors(), 0.0f, (i % 2 == 0 ? spin : -spin),
                                  params.has_custom_rotors() ? &params.active_part : nullptr);
            for (auto sid = first_propeller_solid; sid <= out.active_solid_id; ++sid) {
                out.solid_regions.push_back({sid, sid == first_propeller_solid ? "propeller_hub" : "propeller_blade",
                                             "", 0.0, 0.0, 0.0, 0.0, false, "OUTSIDE_FRAME_SCREENING", false});
            }
            out.installed_rotors.push_back({
                "rotor_" + std::to_string(i + 1),
                {static_cast<double>(prop_c.x), static_cast<double>(prop_c.y), static_cast<double>(prop_c.z)},
                {0.0, 0.0, 1.0},
                (i % 2 == 0) ? 1 : -1,
                static_cast<double>(active_prop_d),
                active_blades,
                0.015,
            });
            if (explode > 0.02f) {
                add_explode_guide(out, tip, prop_c);
            }
            {
                AssemblyPartSummary mp{"motor_esc_rotor_" + std::to_string(i + 1),
                                       params.has_custom_rotors() ? "BLDC Copper + ESC" : "BLDC Copper + ESC + Prop",
                                       params.motor_mass_kg + arm_mass_each, {tip.x, tip.y, tip.z}};
                mp.half_extents_m = {0.028f, 0.028f, 0.018f};
                out.assembly_parts.push_back(std::move(mp));
            }
        }
        out.reference_area_m2 = nr * kPi * std::pow(active_prop_d * 0.5, 2.0);
    } else if (params.family == VehicleFamily::FixedWing) {
        add_fuselage_loft(out, {0.0f, 0.0f, 0.0f}, params.fuselage_length_m, params.fuselage_radius_m, 0.84f, 0.87f, 0.90f);
        add_lofted_wing(out, {params.root_chord_m * 0.42f, 0.0f, params.fuselage_radius_m * 0.45f + 0.20f * explode},
                        params.wingspan_m, params.root_chord_m, params.tip_chord_m,
                        params.sweep_deg, params.dihedral_deg, params.twist_tip_deg,
                        params.airfoil_code, 0.24f, 0.55f, 0.88f, true, wing_flex_m, elevon_deg);
        // Horizontal tailplane + vertical fin
        add_lofted_wing(out, {-params.fuselage_length_m * 0.42f - 0.24f * explode, 0.0f, params.fuselage_radius_m * 0.2f},
                        params.wingspan_m * 0.36f, params.root_chord_m * 0.55f, params.tip_chord_m * 0.55f,
                        8.0f, 0.0f, 0.0f, "0012", 0.72f, 0.77f, 0.83f, false, 0.0f, is_analysis ? 0.0f : (params.rc_pitch * 15.0f));
        add_oriented_box(out, {-params.fuselage_length_m * 0.44f - 0.24f * explode, 0.0f, params.fuselage_radius_m * 1.45f + 0.14f * explode},
                         {params.root_chord_m * 0.65f, 0.016f, params.wingspan_m * 0.16f}, 0.0f, 0.72f, 0.77f, 0.83f);
        const auto layout = wing_propeller_layout(params);
        const auto &[hx, hy, hz] = layout.hub_m;
        add_twisted_propeller(out, {hx + 0.22f * explode, hy, hz},
                              wing_propeller_diameter_m(params), params.prop_pitch_deg, params.prop_blades, kPi * 0.5f, false, 0.0f, spin);
        // Chin EO/IR gimbal ball turret + Tricycle wheeled landing gear (Predator / Recon style)
        const float eo_x = params.fuselage_length_m * 0.34f;
        const float eo_z = -params.fuselage_radius_m * 1.08f;
        add_cylinder_z(out, {eo_x, 0.0f, eo_z}, 0.042f, 0.068f, 16, 0.26f, 0.30f, 0.36f);
        add_cylinder_z(out, {eo_x + 0.036f, 0.0f, eo_z}, 0.022f, 0.018f, 14, 0.10f, 0.38f, 0.76f, 0.0f, {0.0f, kPi * 0.5f, 0.0f});
        // Nose + twin main wheeled struts
        add_oriented_box(out, {params.fuselage_length_m * 0.22f, 0.0f, -0.095f}, {0.016f, 0.016f, 0.14f}, 0.0f, 0.52f, 0.56f, 0.62f);
        add_cylinder_z(out, {params.fuselage_length_m * 0.22f, 0.0f, -0.165f}, 0.032f, 0.020f, 16, 0.14f, 0.16f, 0.19f, 0.0f, {kPi * 0.5f, 0.0f, 0.0f});
        for (float wy : {-0.14f, 0.14f}) {
            add_oriented_box(out, {-0.08f, wy * 0.65f, -0.095f}, {0.018f, 0.018f, 0.14f}, 0.0f, 0.52f, 0.56f, 0.62f);
            add_cylinder_z(out, {-0.08f, wy, -0.160f}, 0.036f, 0.024f, 16, 0.14f, 0.16f, 0.19f, 0.0f, {kPi * 0.5f, 0.0f, 0.0f});
        }
        if (explode > 0.02f) {
            add_explode_guide(out, {params.fuselage_length_m * 0.51f, 0.0f, 0.0f}, {params.fuselage_length_m * 0.51f + 0.22f * explode, 0.0f, 0.0f});
            add_explode_guide(out, {0.0f, 0.0f, 0.04f}, {0.0f, 0.0f, 0.04f + 0.20f * explode});
            add_explode_guide(out, {-params.fuselage_length_m * 0.42f, 0.0f, 0.0f}, {-params.fuselage_length_m * 0.42f - 0.24f * explode, 0.0f, 0.0f});
        }
        const double area = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.reference_area_m2 = area;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, area);
        out.assembly_parts.push_back({"main_wing_loft", "NACA " + params.airfoil_code, layout.wing_mass_kg, {0.0, 0.0, 0.04}});
        out.assembly_parts.push_back({"fuselage_pod", "Composite Shell", params.frame_mass_kg * 0.45, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"propulsion_pack", "Motor + LiPo", params.battery_mass_kg + params.motor_mass_kg, {0.15, 0.0, 0.0}});
        out.assembly_parts.push_back({"payload_avionics", "IMU + GNSS", params.payload_mass_kg, {-0.05, 0.0, 0.0}});
    } else if (params.family == VehicleFamily::Helicopter) {
        add_fuselage_loft(out, {0.18f, 0.0f, 0.0f}, params.fuselage_length_m * 0.75f, params.fuselage_radius_m * 1.25f, 0.82f, 0.85f, 0.89f);
        add_oriented_box(out, {-params.tail_boom_length_m * 0.45f, 0.0f, 0.03f}, {params.tail_boom_length_m, 0.032f, 0.032f},
                         0.0f, 0.74f, 0.78f, 0.83f);
        add_cylinder_z(out, {0.05f, 0.0f, params.fuselage_radius_m * 1.4f}, 0.025f, 0.16f, 14, 0.30f, 0.35f, 0.42f);
        add_twisted_propeller(out, {0.05f, 0.0f, params.fuselage_radius_m * 2.15f},
                              params.main_rotor_diameter_m, 10.0f, std::max(2, params.prop_blades), 0.0f, true, 0.0f, spin);
        add_oriented_box(out, {-params.tail_boom_length_m * 0.90f, 0.0f, 0.08f}, {0.11f, 0.014f, 0.16f}, 0.0f, 0.72f, 0.77f, 0.83f);
        add_twisted_propeller(out, {-params.tail_boom_length_m * 0.90f, 0.045f, 0.08f},
                              params.main_rotor_diameter_m * 0.22f, 12.0f, 2, 0.0f, false, kPi * 0.5f, spin * 3.5f);
        // Landing skids + structural cross-tubes to fuselage
        for (float side : {-0.14f, 0.14f}) {
            add_oriented_box(out, {0.08f, side, -0.18f}, {0.65f, 0.018f, 0.018f}, 0.0f, 0.32f, 0.36f, 0.42f);
        }
        for (float fx : {-0.08f, 0.24f}) {
            add_oriented_box(out, {fx, 0.0f, -0.12f}, {0.018f, 0.28f, 0.12f}, 0.0f, 0.36f, 0.40f, 0.46f);
        }
        out.reference_area_m2 = kPi * std::pow(params.main_rotor_diameter_m * 0.5, 2.0);
        out.assembly_parts.push_back({"helicopter_fuselage_skids", "Alloy + Composite", params.frame_mass_kg, {0.05, 0.0, 0.0}});
        out.assembly_parts.push_back({"main_rotor_head", "Swashplate + Blades", params.motor_mass_kg * 3.0, {0.05, 0.0, 0.22}});
        out.assembly_parts.push_back({"battery_pack", "High-Rate LiPo", params.battery_mass_kg, {0.12, 0.0, -0.04}});
        out.assembly_parts.push_back({"payload_flight_ctrl", "FBL Controller", params.payload_mass_kg, {0.22, 0.0, 0.02}});
    } else if (params.family == VehicleFamily::Seaplane) {
        add_fuselage_loft(out, {0.0f, 0.0f, 0.14f}, params.fuselage_length_m, params.fuselage_radius_m, 0.84f, 0.87f, 0.90f);
        add_lofted_wing(out, {params.root_chord_m * 0.42f, 0.0f, 0.24f},
                        params.wingspan_m, params.root_chord_m, params.tip_chord_m,
                        params.sweep_deg, params.dihedral_deg, params.twist_tip_deg,
                        params.airfoil_code, 0.20f, 0.56f, 0.88f, true);
        add_lofted_wing(out, {-params.fuselage_length_m * 0.42f, 0.0f, 0.20f},
                        params.wingspan_m * 0.36f, params.root_chord_m * 0.55f, params.tip_chord_m * 0.55f,
                        6.0f, 0.0f, 0.0f, "0012", 0.72f, 0.77f, 0.83f, false);
        add_oriented_box(out, {-params.fuselage_length_m * 0.44f, 0.0f, 0.28f},
                         {params.root_chord_m * 0.65f, 0.016f, params.wingspan_m * 0.15f}, 0.0f, 0.72f, 0.77f, 0.83f);
        const auto layout = wing_propeller_layout(params);
        const auto &[hx, hy, hz] = layout.hub_m;
        add_twisted_propeller(out, {hx, hy, hz},
                              wing_propeller_diameter_m(params), params.prop_pitch_deg, params.prop_blades, kPi * 0.5f, false);
        // Twin stepped V-hull floats + tubular mounting struts + calm water surface lines
        const float f_len = std::max(0.75f, params.fuselage_length_m * 0.95f);
        const float f_bw = std::clamp(params.float_beam_m, 0.06f, 0.30f);
        for (float fy : {-0.26f, 0.26f}) {
            add_fuselage_loft(out, {0.06f, fy, -0.14f}, f_len * 0.62f, f_bw * 0.52f, 0.92f, 0.65f, 0.18f);
            add_oriented_box(out, {-0.26f, fy, -0.15f}, {f_len * 0.46f, f_bw * 0.82f, f_bw * 0.58f}, 0.0f, 0.86f, 0.58f, 0.16f);
            add_oriented_box(out, {0.16f, fy * 0.6f, 0.0f}, {0.020f, 0.020f, 0.28f}, 0.0f, 0.36f, 0.42f, 0.50f);
            add_oriented_box(out, {-0.14f, fy * 0.6f, 0.0f}, {0.020f, 0.020f, 0.28f}, 0.0f, 0.36f, 0.42f, 0.50f);
        }
        for (int wi = -3; wi <= 3; ++wi) {
            const float wy = static_cast<float>(wi) * 0.24f;
            out.wake_lines.push_back({-1.1f, wy, -0.19f, 0.12f, 0.55f, 0.88f});
            out.wake_lines.push_back({1.1f, wy, -0.19f, 0.12f, 0.55f, 0.88f});
        }
        const double area = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.reference_area_m2 = area;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, area);
        out.assembly_parts.push_back({"main_wing_loft", "NACA " + params.airfoil_code, layout.wing_mass_kg, {0.0, 0.0, 0.24}});
        out.assembly_parts.push_back({"twin_stepped_floats", "Hydro Hull + Struts", params.frame_mass_kg * 0.55, {0.0, 0.0, -0.14}});
        out.assembly_parts.push_back({"propulsion_pack", "Catalog Motor + LiPo", params.battery_mass_kg + params.motor_mass_kg, {0.18, 0.0, 0.12}});
        out.assembly_parts.push_back({"payload_avionics", "IMU + GNSS", params.payload_mass_kg, {-0.05, 0.0, 0.14}});
    } else if (params.family == VehicleFamily::Jet) {
        add_fuselage_loft(out, {0.05f, 0.0f, 0.0f}, params.fuselage_length_m * 1.18f, params.fuselage_radius_m * 0.92f, 0.78f, 0.82f, 0.87f);
        // Bifurcated side intakes + convergent-divergent tail nozzle
        for (float sy : {-params.fuselage_radius_m * 0.88f, params.fuselage_radius_m * 0.88f}) {
            add_oriented_box(out, {0.16f, sy, 0.0f}, {0.38f, 0.055f, 0.062f}, 0.0f, 0.34f, 0.40f, 0.48f);
        }
        add_cylinder_z(out, {-params.fuselage_length_m * 0.62f, 0.0f, 0.0f},
                       params.fuselage_radius_m * 0.62f, 0.14f, 18, 0.22f, 0.24f, 0.28f, 0.4f, {0.0f, kPi * 0.5f, 0.0f});
        add_lofted_wing(out, {params.root_chord_m * 0.48f, 0.0f, 0.01f},
                        params.wingspan_m, params.root_chord_m, params.tip_chord_m,
                        params.sweep_deg, params.dihedral_deg, params.twist_tip_deg,
                        "0012", 0.20f, 0.48f, 0.86f, true);
        add_lofted_wing(out, {-params.fuselage_length_m * 0.46f, 0.0f, 0.02f},
                        params.wingspan_m * 0.42f, params.root_chord_m * 0.50f, params.tip_chord_m * 0.50f,
                        24.0f, 0.0f, 0.0f, "0012", 0.68f, 0.74f, 0.82f, false);
        add_oriented_box(out, {-params.fuselage_length_m * 0.48f, 0.0f, 0.15f},
                         {params.root_chord_m * 0.58f, 0.014f, params.wingspan_m * 0.20f}, 0.0f, 0.68f, 0.74f, 0.82f);
        // Hot exhaust plume + supersonic shock diamonds + Mach shock cone (when M >= 0.95)
        const double t_jet_k = std::max(216.65, 273.15 + params.oat_c - 0.0065 * std::clamp(params.altitude_asl_m, 0.0f, 15000.0f));
        const double a_jet = std::sqrt(1.4 * 287.058 * t_jet_k);
        const float mach_vis = static_cast<float>(params.airspeed_m_s / a_jet);
        const float nose_x = 0.05f + params.fuselage_length_m * 0.59f;
        const float nozzle_x = -params.fuselage_length_m * 0.70f;
        const float plume_len = (params.jet_afterburner || params.jet_ramjet) ? 1.45f : 0.85f;
        out.wake_lines.push_back({nozzle_x, 0.0f, 0.0f, 0.98f, params.jet_afterburner ? 0.58f : 0.46f, 0.14f});
        out.wake_lines.push_back({nozzle_x - plume_len, 0.0f, 0.0f, 0.99f, 0.86f, 0.28f});
        if (mach_vis >= 0.95f || params.jet_afterburner || params.jet_ramjet) {
            // 1. Shock diamonds along exhaust plume
            const int n_dia = (params.jet_afterburner || params.jet_ramjet) ? 7 : 5;
            for (int d = 0; d < n_dia; ++d) {
                const float x0 = nozzle_x - 0.10f - static_cast<float>(d) * 0.16f;
                const float x1 = x0 - 0.14f;
                const float r_d = (params.jet_afterburner ? 0.062f : 0.045f) * (1.0f - 0.09f * static_cast<float>(d));
                out.wake_lines.push_back({x0, 0.0f, 0.0f, 0.99f, 0.72f, 0.18f});
                out.wake_lines.push_back({x0 - 0.07f, r_d, 0.0f, 0.35f, 0.85f, 1.0f});
                out.wake_lines.push_back({x0 - 0.07f, r_d, 0.0f, 0.35f, 0.85f, 1.0f});
                out.wake_lines.push_back({x1, 0.0f, 0.0f, 0.99f, 0.72f, 0.18f});
                out.wake_lines.push_back({x0, 0.0f, 0.0f, 0.99f, 0.72f, 0.18f});
                out.wake_lines.push_back({x0 - 0.07f, -r_d, 0.0f, 0.35f, 0.85f, 1.0f});
                out.wake_lines.push_back({x0 - 0.07f, -r_d, 0.0f, 0.35f, 0.85f, 1.0f});
                out.wake_lines.push_back({x1, 0.0f, 0.0f, 0.99f, 0.72f, 0.18f});
            }
            // 2. Transonic Prandtl-Glauert vapor collar (M 0.95 .. 1.12)
            if (mach_vis <= 1.12f) {
                const float pg_r = params.wingspan_m * 0.42f;
                const int pg_segs = 28;
                for (int k = 0; k < pg_segs; ++k) {
                    const float a0 = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(pg_segs);
                    const float a1 = 2.0f * kPi * static_cast<float>(k + 1) / static_cast<float>(pg_segs);
                    out.wake_lines.push_back({0.0f, pg_r * std::cos(a0), pg_r * std::sin(a0), 0.75f, 0.92f, 1.0f});
                    out.wake_lines.push_back({0.0f, pg_r * std::cos(a1), pg_r * std::sin(a1), 0.75f, 0.92f, 1.0f});
                }
            }
            // 3. Exact Mach cone mu = asin(1/M) for supersonic flight (M > 1.0)
            if (mach_vis > 1.005f) {
                const float mu_rad = std::asin(1.0f / mach_vis);
                const float cone_len = params.fuselage_length_m * 1.45f;
                const float cone_r = cone_len * std::tan(mu_rad);
                const int rays = 16;
                for (int k = 0; k < rays; ++k) {
                    const float a0 = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(rays);
                    const float a1 = 2.0f * kPi * static_cast<float>(k + 1) / static_cast<float>(rays);
                    const Vec3 rim0{nose_x - cone_len, cone_r * std::cos(a0), cone_r * std::sin(a0)};
                    const Vec3 rim1{nose_x - cone_len, cone_r * std::cos(a1), cone_r * std::sin(a1)};
                    if (k % 2 == 0) {
                        out.wake_lines.push_back({nose_x, 0.0f, 0.0f, 0.15f, 0.78f, 0.98f});
                        out.wake_lines.push_back({rim0.x, rim0.y, rim0.z, 0.65f, 0.92f, 1.0f});
                    }
                    out.wake_lines.push_back({rim0.x, rim0.y, rim0.z, 0.45f, 0.85f, 1.0f});
                    out.wake_lines.push_back({rim1.x, rim1.y, rim1.z, 0.45f, 0.85f, 1.0f});
                }
            }
        }
        const double area = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.reference_area_m2 = area;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, area);
        const bool turbine = params.hardware_catalog_idx == 4 || params.hardware_catalog_idx == 5;
        out.assembly_parts.push_back({"swept_transonic_airframe", "CFRP + Kevlar Duct", params.frame_mass_kg, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"catalog_jet_propulsor", "Propulsor", params.motor_mass_kg, {-0.25, 0.0, 0.0}});
        if (turbine) {
            // The template's installed support mass excludes usable fuel. Both
            // loads share the estimated tank station, including in the inertia sum.
            out.assembly_parts.push_back({"tank_and_ecu", "Dry tank and ECU (estimate)", params.battery_mass_kg, {0.10, 0.0, 0.0}});
            if (params.fuel_mass_kg > 0.0f)
                out.assembly_parts.push_back({"usable_fuel", "Jet-A1", params.fuel_mass_kg, {0.10, 0.0, 0.0}});
        } else {
            out.assembly_parts.push_back({"electric_pack", "Battery", params.battery_mass_kg, {0.10, 0.0, 0.0}});
        }
        out.assembly_parts.push_back({"avionics_payload", "Airspeed + Flight Ctrl", params.payload_mass_kg, {0.22, 0.0, 0.02}});
    } else if (params.family == VehicleFamily::InsectFlapper) {
        const float morph_scale = std::clamp(1.0f - 0.38f * (params.morph_tuck_pct / 100.0f), 0.55f, 1.0f);
        const float span = std::clamp(params.wingspan_m, 0.08f, 0.45f) * morph_scale;
        add_fuselage_loft(out, {0.0f, 0.0f, 0.0f}, std::max(0.06f, span * 0.65f), std::max(0.008f, span * 0.07f), 0.24f, 0.28f, 0.34f);
        // Articulated flapping/morphing membrane wings (live sinusoidal stroke when animate_flapping is active)
        const float stroke_deg = std::clamp(params.stroke_amp_deg, 15.0f, 90.0f);
        const float flap_dih = params.animate_flapping
                                   ? (stroke_deg * 0.42f * std::sin(params.flap_anim_phase_rad))
                                   : std::clamp(stroke_deg * 0.32f, 5.0f, 38.0f);
        add_lofted_wing(out, {0.015f, 0.0f, 0.008f}, span, std::max(0.014f, params.root_chord_m),
                        std::max(0.008f, params.tip_chord_m), 14.0f, flap_dih, -6.0f, "2412", 0.16f, 0.62f, 0.90f, true);
        add_lofted_wing(out, {-span * 0.28f, 0.0f, 0.004f}, span * 0.42f, std::max(0.010f, params.root_chord_m * 0.55f),
                        std::max(0.006f, params.tip_chord_m * 0.55f), 10.0f, 4.0f, 0.0f, "0012", 0.65f, 0.72f, 0.80f, false);
        const double area = 0.5 * (std::max(0.014f, params.root_chord_m) + std::max(0.008f, params.tip_chord_m)) * span;
        out.reference_area_m2 = area;
        out.aspect_ratio = (span * span) / std::max(0.0005, area);
        out.assembly_parts.push_back({"compliant_flapping_frame", "CF Unibody", params.frame_mass_kg, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"micro_coreless_actuator", "Catalog Coreless/Gear", params.motor_mass_kg, {0.01, 0.0, 0.0}});
        out.assembly_parts.push_back({"micro_1s_lipo", "Catalog 1S Cell", params.battery_mass_kg, {-0.01, 0.0, -0.005}});
        out.assembly_parts.push_back({"micro_sensor_rx", "Micro IMU + RX", params.payload_mass_kg, {0.02, 0.0, 0.005}});
    } else if (params.family == VehicleFamily::MorphingWing) {
        const float tuck = std::clamp(params.morph_tuck_pct / 100.0f, 0.0f, 0.85f);
        const float span_eff = std::max(0.45f, params.wingspan_m * (1.0f - 0.38f * tuck));
        const float sweep_eff = params.sweep_deg + 24.0f * tuck;
        const float asym_dih = params.dihedral_deg + params.wing_asymmetry_diff * 16.0f;
        add_fuselage_loft(out, {0.04f, 0.0f, 0.0f}, params.fuselage_length_m * 0.82f, params.fuselage_radius_m * 0.80f,
                          0.80f, 0.84f, 0.89f);
        add_lofted_wing(out, {params.root_chord_m * 0.36f, 0.0f, 0.03f},
                        span_eff, params.root_chord_m, params.tip_chord_m * (1.0f - 0.15f * tuck),
                        sweep_eff, asym_dih, params.twist_tip_deg, params.airfoil_code, 0.22f, 0.60f, 0.86f, true);
        // Rudderless fan tail with spread + tilt
        const float t_span = span_eff * (0.26f + 0.18f * std::clamp(params.tail_spread_pct / 100.0f, 0.0f, 1.0f));
        add_lofted_wing(out, {-params.fuselage_length_m * 0.36f, 0.0f, 0.02f},
                        t_span, params.root_chord_m * 0.58f, params.tip_chord_m * 0.45f,
                        18.0f, params.tail_tilt_deg, 0.0f, "0012", 0.52f, 0.64f, 0.78f, false);
        const auto layout = wing_propeller_layout(params);
        const auto &[hx, hy, hz] = layout.hub_m;
        add_twisted_propeller(out, {hx, hy, hz},
                              wing_propeller_diameter_m(params), params.prop_pitch_deg, 2, kPi * 0.5f, false);
        const double area_eff = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m * (1.0 - 0.30 * tuck);
        out.reference_area_m2 = area_eff;
        out.aspect_ratio = (span_eff * span_eff) / std::max(0.01, area_eff);
        out.assembly_parts.push_back({"morphing_wing_feathers", "CFRP + PA12 Flexures", layout.wing_mass_kg, {0.0, 0.0, 0.03}});
        // Preserve the existing 1.4 * motor_mass budget, placing the declared
        // motor at the propeller hub. The residual servo mass is an estimate.
        out.assembly_parts.push_back({"morph_propulsion", "Motor", params.motor_mass_kg,
                                      {params.fuselage_length_m * 0.45f, 0.0, 0.0}});
        out.assembly_parts.push_back({"tail_spread_servo", "Servo + Fan Tail (UNVERIFIED_ESTIMATE)", params.motor_mass_kg * 0.4, {-0.32, 0.0, 0.02}});
        out.assembly_parts.push_back({"catalog_4s_pack", "Catalog 4S LiPo", params.battery_mass_kg, {0.10, 0.0, 0.0}});
        out.assembly_parts.push_back({"imu_airdata_pod", "IMU + Pitot Probe", params.payload_mass_kg, {0.20, 0.0, 0.0}});
    } else if (params.family == VehicleFamily::CargoUAV) {
        const int nr = 6;
        const float fw = std::max(0.18f, params.frame_width_m);
        add_oriented_box(out, {0.0f, 0.0f, 0.0f}, {fw * 1.3f, fw * 1.15f, 0.055f}, 0.0f, 0.26f, 0.30f, 0.36f);
        add_oriented_box(out, {0.0f, 0.0f, 0.045f}, {fw * 0.75f, fw * 0.60f, 0.04f}, 0.0f, 0.20f, 0.56f, 0.86f);
        add_oriented_box(out, {0.0f, 0.0f, -0.045f}, {fw * 0.85f, fw * 0.55f, 0.045f}, 0.0f, 0.22f, 0.28f, 0.36f);
        out.assembly_parts.push_back({"cargo_hex_frame", "Carbon Tube + Plate", params.frame_mass_kg, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"heavy_6s_pack", "LiPo 6S High-Rate", params.battery_mass_kg, {0.0, 0.0, -0.045}});
        out.assembly_parts.push_back({"winch_avionics", "Winch + FC + GNSS", params.payload_mass_kg, {0.0, 0.0, 0.045}});
        const double motor_m = params.motor_mass_kg;
        for (int i = 0; i < nr; ++i) {
            const float angle = (kPi / 6.0f) + 2.0f * kPi * static_cast<float>(i) / 6.0f;
            const Vec3 tip{params.arm_length_m * std::cos(angle), params.arm_length_m * std::sin(angle), 0.015f};
            add_oriented_box(out, {tip.x * 0.5f, tip.y * 0.5f, 0.0f}, {params.arm_length_m, 0.030f, 0.020f}, angle, 0.76f, 0.80f, 0.85f);
            add_cylinder_z(out, tip, 0.026f, 0.028f, 16, 0.28f, 0.34f, 0.42f);
            add_twisted_propeller(out, {tip.x, tip.y, tip.z + 0.024f}, params.prop_diameter_m,
                                  params.prop_pitch_deg, params.prop_blades, 0.0f, is_sel(3 + i), 0.0f,
                                  (i % 2 == 0 ? spin : -spin));
            out.installed_rotors.push_back({
                "cargo_rotor_" + std::to_string(i + 1),
                {static_cast<double>(tip.x), static_cast<double>(tip.y), static_cast<double>(tip.z + 0.024f)},
                {0.0, 0.0, 1.0},
                (i % 2 == 0) ? 1 : -1,
                static_cast<double>(params.prop_diameter_m),
                std::max(2, params.prop_blades),
                0.015,
            });
            out.assembly_parts.push_back({"cargo_motor_" + std::to_string(i + 1), "BLDC + Prop", motor_m, {tip.x, tip.y, tip.z}});
        }
        // Under-slung pendulum cable + parcel box (trail angle proportional to speed^2; detaches cleanly if payload_released)
        const float l_cab = std::clamp(params.cable_length_m, 0.30f, 2.50f);
        const float blow = std::min(0.62f, 0.0018f * params.airspeed_m_s * params.airspeed_m_s / std::max(0.4f, params.cargo_mass_kg));
        const float dx_trail = params.payload_released ? 0.0f : (-l_cab * std::sin(blow));
        const float dz_drop = params.payload_released ? (-l_cab - 0.55f) : (-l_cab * std::cos(blow));
        if (!params.payload_released) {
            out.cad_edges.push_back({0.0f, 0.0f, -0.05f, 0.92f, 0.58f, 0.14f});
            out.cad_edges.push_back({dx_trail, 0.0f, dz_drop + 0.10f, 0.92f, 0.58f, 0.14f});
            out.assembly_parts.push_back({"slung_cargo_parcel", "Tethered Package", params.cargo_mass_kg, {dx_trail, 0.0, dz_drop}});
        }
        add_oriented_box(out, {dx_trail, 0.0f, dz_drop}, {0.26f, 0.22f, 0.18f}, 0.0f,
                         params.payload_released ? 0.52f : 0.88f, params.payload_released ? 0.55f : 0.64f, params.payload_released ? 0.58f : 0.24f);
        out.reference_area_m2 = nr * kPi * std::pow(params.prop_diameter_m * 0.5, 2.0);
    } else if (params.family == VehicleFamily::Tailsitter) {
        const float pitch_rad = (90.0f - std::clamp(params.transition_pitch_deg, 0.0f, 90.0f)) * kPi / 180.0f;
        add_fuselage_loft(out, {0.0f, 0.0f, 0.0f}, 0.68f, 0.072f, 0.84f, 0.87f, 0.90f);
        add_lofted_wing(out, {params.root_chord_m * 0.35f, 0.0f, 0.0f},
                        params.wingspan_m, params.root_chord_m, params.tip_chord_m,
                        params.sweep_deg, params.dihedral_deg, -2.0f, params.airfoil_code,
                        0.18f, 0.56f, 0.88f, true, wing_flex_m, elevon_deg);
        for (float sy : {-params.wingspan_m * 0.28f, params.wingspan_m * 0.28f}) {
            add_oriented_box(out, {0.06f, sy, 0.0f}, {0.24f, 0.036f, 0.036f}, 0.0f, 0.32f, 0.38f, 0.45f);
            if (params.duct_area_ratio > 1.02f) {
                const float r_in = params.prop_diameter_m * 0.52f;
                add_hollow_duct(out, {0.19f, sy, 0.0f}, r_in, r_in + 0.014f, 0.095f, 22,
                                0.25f, 0.55f, 0.86f, {0.0f, kPi * 0.5f - pitch_rad * 0.12f, 0.0f});
            }
            add_twisted_propeller(out, {0.20f, sy, 0.0f}, params.prop_diameter_m, params.prop_pitch_deg,
                                  params.prop_blades, kPi * 0.5f, true, 0.0f, (sy > 0 ? spin : -spin));
            add_oriented_box(out, {-params.root_chord_m * 0.68f, sy, -0.02f}, {0.16f, 0.014f, 0.14f}, 0.0f, 0.72f, 0.76f, 0.82f);
        }
        const double area = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.reference_area_m2 = area;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, area);
        out.assembly_parts.push_back({"tailsitter_wing", "EPP + Carbon Spar", params.frame_mass_kg, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"twin_nacelles", "Catalog Motors + Ducts", params.motor_mass_kg * 2.0, {0.18, 0.0, 0.0}});
        out.assembly_parts.push_back({"battery_4s", "Catalog 4S LiPo", params.battery_mass_kg, {0.05, 0.0, 0.0}});
        out.assembly_parts.push_back({"flight_controller", "dRehmFlight Teensy IMU", params.payload_mass_kg, {-0.05, 0.0, 0.02}});
    } else if (params.family == VehicleFamily::FlyingWing) {
        add_fuselage_loft(out, {0.06f, 0.0f, 0.0f}, 0.54f, 0.058f, 0.22f, 0.26f, 0.34f);
        add_lofted_wing(out, {params.root_chord_m * 0.45f, 0.0f, 0.0f},
                        params.wingspan_m, params.root_chord_m, params.tip_chord_m,
                        params.sweep_deg, params.dihedral_deg, params.twist_tip_deg,
                        params.airfoil_code, 0.16f, 0.52f, 0.86f, true, wing_flex_m, elevon_deg);
        for (float sy : {-params.wingspan_m * 0.49f, params.wingspan_m * 0.49f}) {
            const float wx = params.root_chord_m * 0.45f - std::abs(sy) * std::tan(params.sweep_deg * kPi / 180.0f) - params.tip_chord_m * 0.5f;
            add_oriented_box(out, {wx, sy, 0.055f}, {params.tip_chord_m * 1.15f, 0.014f, 0.13f}, 0.0f, 0.86f, 0.45f, 0.16f);
        }
        const auto layout = wing_propeller_layout(params);
        const auto &[hx, hy, hz] = layout.hub_m;
        add_twisted_propeller(out, {hx, hy, hz},
                              wing_propeller_diameter_m(params), params.prop_pitch_deg, params.prop_blades, kPi * 0.5f, false, 0.0f, spin);
        const double area = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.reference_area_m2 = area;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, area);
        out.assembly_parts.push_back({"swept_flying_wing", "Reflex Airfoil Core", layout.wing_mass_kg, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"pusher_propulsion", "Catalog Motor + Esc", params.motor_mass_kg, {-0.20, 0.0, 0.0}});
        out.assembly_parts.push_back({"battery_pack", "4S Flight Pack", params.battery_mass_kg, {0.10, 0.0, 0.0}});
        out.assembly_parts.push_back({"fpv_avionics", "FC + GPS + Servo", params.payload_mass_kg, {0.02, 0.0, 0.02}});
    } else if (params.family == VehicleFamily::VTOL) { // RealView Blended-Body Ducted Quad-VTOL + Canopy + V-Tail + Pusher
        // Satin Titanium/Carbon Sculpted Main Body + Glossy Smoked Cockpit Canopy Glass
        add_fuselage_loft(out, {0.0f, 0.0f, 0.0f}, params.fuselage_length_m, params.fuselage_radius_m * 1.12f, 0.66f, 0.70f, 0.76f);
        add_fuselage_loft(out, {0.06f, 0.0f, params.fuselage_radius_m * 0.56f}, params.fuselage_length_m * 0.52f,
                          params.fuselage_radius_m * 0.62f, 0.08f, 0.12f, 0.24f); // Smoked canopy glass highlight
        // Nose EO/IR gimbal turret & pitot probe
        add_cylinder_z(out, {params.fuselage_length_m * 0.50f, 0.0f, -0.014f}, 0.034f, 0.048f, 18, 0.24f, 0.28f, 0.34f, 0.0f, {0.0f, kPi * 0.5f, 0.0f});
        // Blended titanium swept main wing + V-tail stabilizers
        add_lofted_wing(out, {params.root_chord_m * 0.35f, 0.0f, 0.015f},
                        params.wingspan_m, params.root_chord_m * 1.15f, params.tip_chord_m * 0.95f,
                        16.0f, 2.0f, -1.5f, params.airfoil_code, 0.62f, 0.67f, 0.74f, true);
        add_lofted_wing(out, {-params.fuselage_length_m * 0.45f, 0.0f, 0.03f},
                        params.wingspan_m * 0.36f, params.root_chord_m * 0.48f, params.tip_chord_m * 0.38f,
                        18.0f, 32.0f, 0.0f, "0012", 0.58f, 0.63f, 0.70f, false);
        const float tilt_rad = params.vtol_tilt_deg * kPi / 180.0f;
        const float duct_r_in = params.prop_diameter_m * 0.52f;
        const float duct_r_out = duct_r_in + 0.018f;
        for (float sy : {-params.wingspan_m * 0.42f, params.wingspan_m * 0.42f}) {
            add_oriented_box(out, {0.06f, sy, 0.018f}, {0.42f, 0.036f, 0.028f}, 0.0f, 0.30f, 0.35f, 0.42f);
            // Contoured Front Tilt-Duct + Cyan LED Inner Shroud Liner + Rotor
            add_hollow_duct(out, {0.26f, sy, 0.05f}, duct_r_in, duct_r_out, 0.072f, 28, 0.64f, 0.68f, 0.74f, {0.0f, tilt_rad, 0.0f});
            add_hollow_duct(out, {0.26f, sy, 0.054f}, duct_r_in - 0.004f, duct_r_in + 0.001f, 0.012f, 28, 0.16f, 0.88f, 0.98f, {0.0f, tilt_rad, 0.0f});
            add_twisted_propeller(out, {0.26f, sy, 0.05f}, params.prop_diameter_m, params.prop_pitch_deg, std::max(3, params.prop_blades), tilt_rad, true, 0.0f, (sy > 0 ? spin : -spin));
            out.installed_rotors.push_back({
                std::string("vtol_front_") + (sy > 0 ? "L" : "R"),
                {0.26, static_cast<double>(sy), 0.05},
                {std::sin(static_cast<double>(tilt_rad)), 0.0, std::cos(static_cast<double>(tilt_rad))},
                (sy > 0) ? 1 : -1,
                static_cast<double>(params.prop_diameter_m),
                std::max(3, params.prop_blades),
                0.015,
            });
            // Rear Contoured Duct + Cyan LED Inner Liner + Rotor
            add_hollow_duct(out, {-0.18f, sy, 0.05f}, duct_r_in, duct_r_out, 0.072f, 28, 0.64f, 0.68f, 0.74f);
            add_hollow_duct(out, {-0.18f, sy, 0.054f}, duct_r_in - 0.004f, duct_r_in + 0.001f, 0.012f, 28, 0.16f, 0.88f, 0.98f);
            add_twisted_propeller(out, {-0.18f, sy, 0.05f}, params.prop_diameter_m, params.prop_pitch_deg, std::max(3, params.prop_blades), 0.0f, false, 0.0f, (sy > 0 ? -spin : spin));
            out.installed_rotors.push_back({
                std::string("vtol_rear_") + (sy > 0 ? "L" : "R"),
                {-0.18, static_cast<double>(sy), 0.05},
                {0.0, 0.0, 1.0},
                (sy > 0) ? -1 : 1,
                static_cast<double>(params.prop_diameter_m),
                std::max(3, params.prop_blades),
                0.015,
            });
        }
        // Rear pusher prop
        add_twisted_propeller(out, {-params.fuselage_length_m * 0.54f, 0.0f, 0.0f}, params.prop_diameter_m * 0.72f, 18.0f, 3, kPi * 0.5f, false, 0.0f, spin);
        out.reference_area_m2 = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, out.reference_area_m2);
        out.assembly_parts.push_back({"vtol_wing_fuselage", "Composite", params.frame_mass_kg, {0.0, 0.0, 0.02}});
        out.assembly_parts.push_back({"tilt_propulsion_pods", "4x Vectored BLDC", params.motor_mass_kg * 4.0, {0.08, 0.0, 0.06}});
        out.assembly_parts.push_back({"battery_6s", "LiPo Pack", params.battery_mass_kg, {0.05, 0.0, -0.02}});
        out.assembly_parts.push_back({"avionics_bay", "Autopilot", params.payload_mass_kg, {0.20, 0.0, 0.0}});
    } else if (params.family == VehicleFamily::RocketSpacecraft) {
        const float stage_sep = explode * 0.42f + (params.motion_study_active ? std::max(0.0f, 0.35f * std::sin(params.motion_study_time_s)) : 0.0f);
        // Stage 1 Booster cylinder + 4 aft aero/grid fins + engine nozzle
        add_cylinder_z(out, {-0.45f - stage_sep, 0.0f, 0.0f}, 0.135f, 1.15f, 20, 0.88f, 0.90f, 0.94f, 0.0f, {0.0f, kPi * 0.5f, 0.0f});
        for (float fa : {0.0f, kPi * 0.5f, kPi, 1.5f * kPi}) {
            const float fy = 0.16f * std::cos(fa), fz = 0.16f * std::sin(fa);
            add_oriented_box(out, {-0.92f - stage_sep, fy, fz}, {0.24f, 0.018f, 0.12f}, 0.0f, 0.25f, 0.28f, 0.34f);
        }
        add_cylinder_z(out, {-1.08f - stage_sep, 0.0f, 0.0f}, 0.105f, 0.16f, 18, 0.22f, 0.24f, 0.28f, 0.2f, {0.0f, kPi * 0.5f, 0.0f});
        // Schematic only. Split the same upper envelope for the fixed three-stage study.
        const auto rocket = rocket_inputs(params);
        const bool three_stage = rocket.dry_mass_stage3_kg > 0.0;
        const float second_center = three_stage ? 0.25f : 0.36f;
        add_cylinder_z(out, {second_center, 0.0f, 0.0f}, 0.125f, three_stage ? 0.30f : 0.52f,
                       20, 0.22f, 0.28f, 0.36f, -0.1f, {0.0f, kPi * 0.5f, 0.0f});
        if (three_stage) {
            add_cylinder_z(out, {0.51f + 0.45f * stage_sep, 0.0f, 0.0f}, 0.115f, 0.22f,
                           20, 0.78f, 0.79f, 0.82f, 0.0f, {0.0f, kPi * 0.5f, 0.0f});
        }
        add_fuselage_loft(out, {0.82f + stage_sep * 0.9f, 0.0f, 0.0f}, 0.56f, 0.132f, 0.18f, 0.52f, 0.86f);
        if (stage_sep > 0.02f) {
            add_explode_guide(out, {-0.45f - stage_sep, 0.0f, 0.0f}, {0.82f + stage_sep * 0.9f, 0.0f, 0.0f});
        }
        // Exhaust flame & hypersonic bow shock arc
        for (int d = 0; d < 4; ++d) {
            const float x0 = -1.16f - stage_sep - static_cast<float>(d) * 0.18f;
            const float r_d = 0.075f * (1.0f - 0.12f * static_cast<float>(d));
            out.wake_lines.push_back({x0, 0.0f, 0.0f, 0.99f, 0.65f, 0.14f});
            out.wake_lines.push_back({x0 - 0.09f, r_d, 0.0f, 0.99f, 0.88f, 0.30f});
            out.wake_lines.push_back({x0 - 0.09f, r_d, 0.0f, 0.99f, 0.88f, 0.30f});
            out.wake_lines.push_back({x0 - 0.18f, 0.0f, 0.0f, 0.99f, 0.55f, 0.14f});
        }
        out.reference_area_m2 = kPi * 0.135 * 0.135;
        out.aspect_ratio = 8.5;
        out.assembly_parts.push_back({"stage1_booster", "Booster", rocket.dry_mass_stage1_kg + rocket.prop_mass_stage1_kg, {-0.45, 0.0, 0.0}});
        out.assembly_parts.push_back({"stage2_upper", "Second stage", rocket.dry_mass_stage2_kg + rocket.prop_mass_stage2_kg, {second_center, 0.0, 0.0}});
        if (three_stage) {
            out.assembly_parts.push_back({"stage3_upper", "Third stage", rocket.dry_mass_stage3_kg + rocket.prop_mass_stage3_kg, {0.51, 0.0, 0.0}});
        }
        out.assembly_parts.push_back({"reentry_payload", "Payload", rocket.payload_mass_kg, {0.82, 0.0, 0.0}});
    } else if (params.family == VehicleFamily::Airliner) {
        add_fuselage_loft(out, {0.0f, 0.0f, 0.0f}, params.fuselage_length_m, params.fuselage_radius_m, 0.89f, 0.92f, 0.95f);
        add_lofted_wing(out, {params.root_chord_m * 0.34f, 0.0f, -params.fuselage_radius_m * 0.35f + 0.16f * explode},
                        params.wingspan_m, params.root_chord_m, params.tip_chord_m,
                        params.sweep_deg, params.dihedral_deg, params.twist_tip_deg,
                        params.airfoil_code, 0.24f, 0.56f, 0.90f, true, wing_flex_m, elevon_deg);
        // Swept tailplane + vertical fin
        add_lofted_wing(out, {-params.fuselage_length_m * 0.44f - 0.20f * explode, 0.0f, params.fuselage_radius_m * 0.22f},
                        params.wingspan_m * 0.34f, params.root_chord_m * 0.48f, params.tip_chord_m * 0.55f,
                        32.0f, 3.0f, 0.0f, "0012", 0.74f, 0.78f, 0.84f, false, 0.0f, is_analysis ? 0.0f : (params.rc_pitch * 12.0f));
        add_oriented_box(out, {-params.fuselage_length_m * 0.45f - 0.20f * explode, 0.0f, params.fuselage_radius_m * 1.45f + 0.12f * explode},
                         {params.root_chord_m * 0.62f, 0.018f, params.wingspan_m * 0.15f}, 0.0f, 0.18f, 0.44f, 0.78f);
        // Twin underwing high-bypass turbofan nacelles + pylons attached cleanly to swept wing
        for (float sy : {-params.wingspan_m * 0.20f, params.wingspan_m * 0.20f}) {
            const float sweep_back = std::abs(sy) * std::tan(std::clamp(params.sweep_deg, 0.0f, 45.0f) * kPi / 180.0f);
            const float dih_up = std::abs(sy) * std::tan(params.dihedral_deg * kPi / 180.0f);
            const float wing_z = -params.fuselage_radius_m * 0.35f + dih_up;
            const float nac_x = params.root_chord_m * 0.34f - sweep_back + 0.06f + 0.08f * explode;
            const Vec3 nac_p{nac_x, sy, wing_z - 0.105f - 0.12f * explode};
            add_oriented_box(out, {nac_x - 0.02f, sy, wing_z - 0.052f - 0.06f * explode}, {0.22f, 0.018f, 0.11f},
                             0.0f, 0.68f, 0.72f, 0.78f);
            add_cylinder_z(out, nac_p, 0.078f, 0.32f, 20, 0.32f, 0.38f, 0.46f, 0.0f, {0.0f, kPi * 0.5f, 0.0f});
            add_twisted_propeller(out, {nac_p.x + 0.15f, nac_p.y, nac_p.z}, 0.135f, 28.0f, 6, kPi * 0.5f, false, 0.0f, spin);
            if (explode > 0.02f) {
                add_explode_guide(out, {nac_x, sy, wing_z}, nac_p);
            }
        }
        const double area = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        out.reference_area_m2 = area;
        out.aspect_ratio = (params.wingspan_m * params.wingspan_m) / std::max(0.01, area);
        out.assembly_parts.push_back({"pressurized_fuselage_tube", "Al-Cu 2024 Skin", params.frame_mass_kg * 0.48, {0.0, 0.0, 0.0}});
        out.assembly_parts.push_back({"supercritical_swept_wing", "NASA CRM NACA " + params.airfoil_code, params.frame_mass_kg * 0.52, {0.1, 0.0, -0.06}});
        out.assembly_parts.push_back({"twin_high_bypass_turbofans", "Turbofan Pod Pair", params.battery_mass_kg, {0.24, 0.0, -0.10}});
        out.assembly_parts.push_back({"avionics_flight_deck", "FMC + Cabin Press", params.payload_mass_kg, {0.85, 0.0, 0.02}});
    } else if (params.family == VehicleFamily::HumanScale) {
        // Aerospace-grade Carbon Monocoque Cockpit, 60kg Pilot Silhouette + Seat Attenuator, Landing Skids & Orange BRS Pack
        add_oriented_box(out, {0.0f, 0.0f, -0.18f}, {1.60f, 0.72f, 0.08f}, 0.0f, 0.22f, 0.25f, 0.30f); // Floor deck
        add_oriented_box(out, {0.0f, 0.42f, -0.44f}, {1.85f, 0.055f, 0.045f}, 0.0f, 0.62f, 0.66f, 0.72f); // Skid L
        add_oriented_box(out, {0.0f, -0.42f, -0.44f}, {1.85f, 0.055f, 0.045f}, 0.0f, 0.62f, 0.66f, 0.72f); // Skid R
        for (float sx : {-0.45f, 0.45f}) {
            add_oriented_box(out, {sx, 0.36f, -0.31f}, {0.045f, 0.045f, 0.26f}, 0.0f, 0.54f, 0.58f, 0.64f);
            add_oriented_box(out, {sx, -0.36f, -0.31f}, {0.045f, 0.045f, 0.26f}, 0.0f, 0.54f, 0.58f, 0.64f);
        }
        // Energy-absorbing seat + 60kg pilot figure (torso + shoulder harness + white helmet dome)
        add_oriented_box(out, {0.05f, 0.0f, -0.02f}, {0.42f, 0.46f, 0.26f}, 0.0f, 0.28f, 0.32f, 0.38f);
        add_oriented_box(out, {-0.14f, 0.0f, 0.34f}, {0.10f, 0.42f, 0.62f}, 0.0f, 0.24f, 0.28f, 0.34f);
        add_cylinder_z(out, {0.05f, 0.0f, 0.32f}, 0.16f, 0.48f, 14, 0.18f, 0.42f, 0.72f); // Pilot flightsuit torso
        add_cylinder_z(out, {0.06f, 0.0f, 0.68f}, 0.125f, 0.22f, 16, 0.94f, 0.95f, 0.97f); // Pilot helmet
        // Top Roll-Cage Arch & Orange Ballistic Parachute Recovery (BRS) Canister
        add_oriented_box(out, {-0.26f, 0.0f, 0.88f}, {0.52f, 0.44f, 0.20f}, 0.0f, 0.92f, 0.42f, 0.12f); // Orange BRS canister
        add_cylinder_z(out, {-0.22f, 0.34f, 0.35f}, 0.024f, 1.05f, 10, 0.36f, 0.40f, 0.46f);
        add_cylinder_z(out, {-0.22f, -0.34f, 0.35f}, 0.024f, 1.05f, 10, 0.36f, 0.40f, 0.46f);
        add_oriented_box(out, {-0.22f, 0.0f, 0.86f}, {0.05f, 0.72f, 0.05f}, 0.0f, 0.36f, 0.40f, 0.46f);

        if (params.human_scale_mode == 1 || params.human_scale_mode == 2) {
            add_lofted_wing(out, {0.15f, 0.0f, 0.92f}, std::max(4.0f, params.wingspan_m * 0.25f), 0.75f, 0.38f,
                            4.0f, 3.0f, -1.5f, params.airfoil_code, 0.92f, 0.94f, 0.96f, true, wing_flex_m, 0.0f);
        } else {
            const int nr = std::clamp(params.rotor_count, 4, 32);
            const float r_arm = std::max(0.85f, params.arm_length_m);
            for (int i = 0; i < nr; ++i) {
                const float angle = (kPi / static_cast<float>(nr)) + 2.0f * kPi * static_cast<float>(i) / static_cast<float>(nr);
                const Vec3 tip{r_arm * std::cos(angle), r_arm * std::sin(angle), 0.22f};
                add_oriented_box(out, {tip.x * 0.5f, tip.y * 0.5f, 0.18f}, {r_arm, 0.065f, 0.055f}, angle, 0.34f, 0.38f, 0.44f);
                add_cylinder_z(out, {tip.x, tip.y, tip.z + 0.04f}, 0.09f, 0.11f, 16, 0.16f, 0.44f, 0.78f);
                add_twisted_propeller(out, {tip.x, tip.y, tip.z + 0.12f}, std::max(0.45f, params.prop_diameter_m),
                                      params.prop_pitch_deg, std::max(2, params.prop_blades), 0.0f, is_sel(3 + i), 0.0f, (i % 2 == 0 ? spin : -spin));
            }
        }
        out.reference_area_m2 = std::max(2.0, static_cast<double>(params.rotor_count) * kPi * std::pow(params.prop_diameter_m * 0.5, 2.0));
        out.assembly_parts.push_back({"cockpit_cage_attenuator", "Carbon Monocoque + Skids", params.frame_mass_kg, {0.0, 0.0, -0.10}});
        out.assembly_parts.push_back({"pilot_occupant", "Pilot + 4-Pt Harness (Assumed)", params.pilot_mass_kg, {0.05, 0.0, 0.28}});
        out.assembly_parts.push_back({"hv_battery_motors_pack", "400V HV Pack + Redundant Bus", params.battery_mass_kg + params.motor_mass_kg * std::max(4, params.rotor_count), {-0.15, 0.0, -0.15}});
        out.assembly_parts.push_back({"brs_ballistic_parachute", "Knacke BRS Recovery Canister", params.payload_mass_kg, {-0.26, 0.0, 0.88}});
    }

    if (params.attach_custom_part && params.family != VehicleFamily::CustomPart) {
        if (params.active_part.sketch_kind == SketchShapeKind::CustomBodyShell) {
            build_custom_sketch_solid(out, params, {0.0f, 0.0f, 0.01f});
            out.assembly_parts.push_back({params.active_part.part_name + " (Redesigned Body)", params.active_part.material_name,
                                          out.custom_part_mass_kg, {0.0, 0.0, 0.01}, true});
        } else if (params.active_part.sketch_kind == SketchShapeKind::CustomPropeller) {
            out.has_authoritative_custom_mass = false;
            out.has_approximate_preview_geometry = true;
            if (out.custom_part_validity != GeometryValidityStatus::Failed) {
                out.custom_part_validity = GeometryValidityStatus::ApproximatePreview;
                out.custom_part_validity_reason = params.active_part.unavailable_exact_preset();
                out.custom_part_volume_m3 = params.active_part.propeller_preview_volume_m3();
                out.custom_part_mass_kg = out.custom_part_volume_m3 * params.active_part.density_kg_m3;
                if (params.has_custom_rotors()) {
                    const float radius = params.installed_prop_diameter_m() * 0.5f;
                    for (const auto &rotor : out.installed_rotors) {
                        AssemblyPartSummary prop{"custom_prop_" + rotor.id, params.active_part.material_name,
                                                 out.custom_part_mass_kg, rotor.center_m, true};
                        prop.provenance = "UNVERIFIED_ESTIMATE";
                        prop.half_extents_m = {radius, radius, params.active_part.thickness_m * 0.5f};
                        out.assembly_parts.push_back(std::move(prop));
                    }
                }
            }
        } else {
            build_custom_sketch_solid(out, params, {0.0f, 0.0f, -0.08f}, brep);
            if (out.has_authoritative_custom_mass && out.custom_part_mass_kg > 0.0) {
                out.assembly_parts.push_back({params.active_part.part_name + " (Redesigned)", params.active_part.material_name,
                                              out.custom_part_mass_kg, {0.0, 0.0, -0.08}, true});
            }
        }
    }

    // 3D Wind velocity vector indicator when manual wind is active
    const float wind_spd = std::hypot(params.wind_x_m_s, params.wind_y_m_s);
    if (wind_spd > 0.2f) {
        const float wx = params.wind_x_m_s / wind_spd;
        const float wy = params.wind_y_m_s / wind_spd;
        const float len = std::clamp(wind_spd * 0.045f, 0.35f, 1.35f);
        const Vec3 start{-wx * (0.7f + len), -wy * (0.7f + len), 0.22f};
        const Vec3 tip{-wx * 0.7f, -wy * 0.7f, 0.22f};
        out.wake_lines.push_back({start.x, start.y, start.z, 0.92f, 0.42f, 0.12f});
        out.wake_lines.push_back({tip.x, tip.y, tip.z, 0.98f, 0.58f, 0.16f});
        const Vec3 perp{-wy * 0.08f, wx * 0.08f, 0.0f};
        const Vec3 barb1{tip.x - wx * 0.12f + perp.x, tip.y - wy * 0.12f + perp.y, tip.z};
        const Vec3 barb2{tip.x - wx * 0.12f - perp.x, tip.y - wy * 0.12f - perp.y, tip.z};
        out.wake_lines.push_back({tip.x, tip.y, tip.z, 0.98f, 0.58f, 0.16f});
        out.wake_lines.push_back({barb1.x, barb1.y, barb1.z, 0.98f, 0.58f, 0.16f});
        out.wake_lines.push_back({tip.x, tip.y, tip.z, 0.98f, 0.58f, 0.16f});
        out.wake_lines.push_back({barb2.x, barb2.y, barb2.z, 0.98f, 0.58f, 0.16f});
    }

    // 3D CFD / Potential-flow streamlines across wings & body when enabled
    if (params.show_streamlines && params.family != VehicleFamily::CustomPart) {
        const float span_half = std::max(0.28f, params.wingspan_m * 0.42f);
        const float deflection_z = -0.045f * std::sin(params.alpha_deg * kPi / 180.0f) * 3.0f;
        for (int s_i = -2; s_i <= 2; ++s_i) {
            const float sy = static_cast<float>(s_i) * (span_half * 0.42f);
            const float z0 = 0.08f + (s_i == 0 ? 0.08f : 0.0f);
            out.wake_lines.push_back({0.85f, sy, z0, 0.25f, 0.68f, 0.96f});
            out.wake_lines.push_back({0.10f, sy, z0 + 0.02f, 0.20f, 0.76f, 0.98f});
            out.wake_lines.push_back({0.10f, sy, z0 + 0.02f, 0.20f, 0.76f, 0.98f});
            out.wake_lines.push_back({-0.95f, sy, z0 + deflection_z, 0.48f, 0.86f, 0.99f});
        }
    }

    // Solve Multi-Body Mechanical Mates & Kinematic SE(3) Transforms
    if (!params.mate_bodies.empty()) {
        out.latest_mates_solution = lab::solve_mechanical_mates(
            params.mate_bodies, params.mechanical_mates,
            params.animate_mates || params.motion_study_active, params.mate_anim_time_s, 1.0);
        if (params.show_mate_gizmos) {
            for (const auto &ms : out.latest_mates_solution.mate_states) {
                const float r = ms.limit_violated ? 0.95f : 0.08f;
                const float g = ms.limit_violated ? 0.20f : 0.82f;
                const float b = ms.limit_violated ? 0.20f : 0.92f;
                const Vec3 p0{static_cast<float>(ms.joint_world_pos_m[0]),
                              static_cast<float>(ms.joint_world_pos_m[1]),
                              static_cast<float>(ms.joint_world_pos_m[2])};
                const Vec3 ax{static_cast<float>(ms.joint_world_axis[0]) * 0.14f,
                              static_cast<float>(ms.joint_world_axis[1]) * 0.14f,
                              static_cast<float>(ms.joint_world_axis[2]) * 0.14f};
                out.wake_lines.push_back({p0.x - ax.x, p0.y - ax.y, p0.z - ax.z, r, g, b});
                out.wake_lines.push_back({p0.x + ax.x, p0.y + ax.y, p0.z + ax.z, r, g, b});
                // Small joint collar crosshair
                const float c = 0.028f;
                out.wake_lines.push_back({p0.x - c, p0.y, p0.z, 0.96f, 0.62f, 0.14f});
                out.wake_lines.push_back({p0.x + c, p0.y, p0.z, 0.96f, 0.62f, 0.14f});
                out.wake_lines.push_back({p0.x, p0.y - c, p0.z, 0.96f, 0.62f, 0.14f});
                out.wake_lines.push_back({p0.x, p0.y + c, p0.z, 0.96f, 0.62f, 0.14f});
            }
        }
    }

    // Render all inserted Standard Library parts in their hierarchical SE(3) / solved body poses
    std::unordered_map<std::string, lab::RigidTransform3D> inst_world_cache;
    auto resolve_inst_world = [&](const std::string &target_id) -> lab::RigidTransform3D {
        auto find_ip = [&](const std::string &id) -> const InsertedLibraryPart * {
            for (const auto &it : params.inserted_parts) {
                if (it.instance_id == id) return &it;
            }
            return nullptr;
        };
        std::function<lab::RigidTransform3D(const std::string &, int)> eval = [&](const std::string &id, int depth) -> lab::RigidTransform3D {
            if (const auto cit = inst_world_cache.find(id); cit != inst_world_cache.end()) {
                return cit->second;
            }
            const InsertedLibraryPart *cur = find_ip(id);
            if (!cur || depth > 64) {
                return {};
            }
            lab::RigidTransform3D local;
            local.position_m = {cur->pos_m[0], cur->pos_m[1], cur->pos_m[2]};
            local.orientation_wxyz = cur->has_orientation_quat
                                         ? cur->orientation_wxyz
                                         : lab::euler_deg_to_quat_wxyz(cur->rot_deg[0], cur->rot_deg[1], cur->rot_deg[2]);
            if (cur->parent_instance_id.empty()) {
                inst_world_cache[id] = local;
                return local;
            }
            const auto pw = eval(cur->parent_instance_id, depth + 1);
            const auto w = lab::compose_transform_wxyz(pw, local);
            inst_world_cache[id] = w;
            return w;
        };
        return eval(target_id, 0);
    };
    for (const auto &ip : params.inserted_parts) {
        const auto wt = resolve_inst_world(ip.instance_id);
        Vec3 wpos{static_cast<float>(wt.position_m[0]), static_cast<float>(wt.position_m[1]), static_cast<float>(wt.position_m[2])};
        std::array<double, 4> wquat = wt.orientation_wxyz;
        for (const auto &bp : out.latest_mates_solution.body_poses) {
            if (bp.body_id == ip.instance_id && bp.visited) {
                wpos = {static_cast<float>(bp.world_pos_m[0]), static_cast<float>(bp.world_pos_m[1]),
                        static_cast<float>(bp.world_pos_m[2])};
                wquat = bp.quat_wxyz;
                break;
            }
        }
        // Preserve authoritative SI dimensions directly without visual clamping.
        const float od = ip.od_mm * 0.001f;
        const float len = ip.length_mm * 0.001f;
        const float wid = ip.width_mm * 0.001f;
        const float hgt = ip.height_mm * 0.001f;
        if (od <= 1e-6f || len <= 1e-6f || wid <= 1e-6f || hgt <= 1e-6f) {
            continue;
        }
        const std::size_t v_start = out.vertices.size();
        const std::size_t e_start = out.cad_edges.size();
        const auto first_solid = out.active_solid_id + 1;
        const Vec3 local_zero{0.0f, 0.0f, 0.0f};
        if (ip.shape == lab::StandardPartShape::FastenerBolt) {
            add_cylinder_z(out, local_zero, od * 0.55f, len * 0.35f, 10, 0.35f, 0.38f, 0.44f);
            add_cylinder_z(out, {0.0f, 0.0f, -len * 0.45f}, od * 0.32f, len * 0.70f, 10, 0.48f, 0.52f, 0.58f);
        } else if (ip.shape == lab::StandardPartShape::BallBearing) {
            const float id_r = (ip.id_mm > 1e-3f) ? (ip.id_mm * 0.0005f) : (od * 0.25f);
            add_hollow_duct(out, local_zero, id_r, od * 0.50f, len, 18, 0.72f, 0.78f, 0.85f, {0, kPi * 0.5f, 0});
        } else if (ip.shape == lab::StandardPartShape::Propeller) {
            add_twisted_propeller(out, local_zero, od, ip.pitch_deg, std::max(2, ip.blades), 0.0f, false, 0.0f, spin);
            const auto ax = lab::transform_point_wxyz({0.0, 0.0, 0.0}, wquat, {0.0, 0.0, 1.0});
            out.installed_rotors.push_back(RotorOccurrenceSpec{
                ip.instance_id.empty() ? ("inserted_prop_" + std::to_string(out.installed_rotors.size() + 1)) : ip.instance_id,
                {static_cast<double>(wpos.x), static_cast<double>(wpos.y), static_cast<double>(wpos.z)},
                ax,
                (out.installed_rotors.size() % 2 == 0) ? 1 : -1,
                static_cast<double>(od),
                std::max(2, ip.blades),
                0.015,
            });
        } else if (ip.shape == lab::StandardPartShape::MotorCan || ip.shape == lab::StandardPartShape::Turbine) {
            const float shaft_r = (ip.id_mm > 1e-3f) ? (ip.id_mm * 0.0005f) : (od * 0.12f);
            add_cylinder_z(out, local_zero, od * 0.50f, len, 16, 0.16f, 0.46f, 0.82f);
            add_cylinder_z(out, {0.0f, 0.0f, len * 0.65f}, shaft_r, len * 0.45f, 10, 0.82f, 0.85f, 0.90f);
        } else if (ip.shape == lab::StandardPartShape::StructuralTube) {
            add_cylinder_z(out, local_zero, od * 0.50f, len, 14, 0.22f, 0.26f, 0.32f, 0.0f, {0.0f, kPi * 0.5f, 0.0f});
        } else {
            add_oriented_box(out, local_zero, {len, wid, hgt}, 0.0f, 0.20f, 0.64f, 0.48f);
        }
        transform_scene_range_se3(out, v_start, e_start, wquat, wpos);
        {
            AssemblyPartSummary ip_sum{ip.name, ip.category, ip.mass_kg, {wpos.x, wpos.y, wpos.z}, true};
            ip_sum.half_extents_m = {len * 0.5f, wid * 0.5f, hgt * 0.5f};
            ip_sum.solid_id = first_solid;
            ip_sum.solid_count = out.active_solid_id - first_solid + 1;
            out.assembly_parts.push_back(std::move(ip_sum));
        }
    }

    // Track explicit vs fallback SolidRegionMeta assignments across tri_solid_ids (§12: never coerce unresolved solids silently into CFRP)
    {
        std::set<std::uint32_t> tagged_sids;
        out.all_solid_materials_resolved = true;
        out.has_unrecognized_material_fallback = false;
        for (const auto &sr : out.solid_regions) {
            tagged_sids.insert(sr.solid_id);
            if (sr.participate_structural && !sr.material_resolved) {
                out.all_solid_materials_resolved = false;
                out.has_unrecognized_material_fallback = true;
            }
        }
        std::set<std::uint32_t> all_sids(out.tri_solid_ids.begin(), out.tri_solid_ids.end());
        lab::StructuralMaterialSpec airframe_mat{};
        const std::string req_mat_id = params.structural_material_id.empty() ? "cfrp_quasi_iso" : params.structural_material_id;
        const bool mat_found = lab::lookup_structural_material(req_mat_id, airframe_mat);
        for (const std::uint32_t sid : all_sids) {
            if (tagged_sids.count(sid) == 0) {
                SolidRegionMeta srm;
                srm.solid_id = sid;
                srm.role_name = "unmapped_solid_region";
                // Fail closed (§23): never coerce unknown lookup or untagged assembly solids into CustomPart/CFRP defaults.
                srm.material_id = mat_found ? ("UNASSIGNED_SOLID:" + req_mat_id) : ("UNRESOLVED:" + req_mat_id);
                srm.material_provenance = mat_found ? "UNASSIGNED_SOLID_GLOBAL_FALLBACK" : "UNRESOLVED_UNKNOWN_MATERIAL_ID";
                srm.density_kg_m3 = 0.0;
                srm.youngs_modulus_pa = 0.0;
                srm.poisson_ratio = 0.0;
                srm.thermal_expansion_per_k = std::numeric_limits<double>::quiet_NaN();
                srm.participate_structural = true;
                srm.material_resolved = false;
                out.all_solid_materials_resolved = false;
                out.has_unrecognized_material_fallback = true;
                out.solid_regions.push_back(std::move(srm));
            }
        }
    }

    const bool ordered_exact_part = !is_analysis && params.family == VehicleFamily::CustomPart &&
        order_exact_part_triangles(out);
    // Optional Class-A G2/G3 Gordon/Coons blended dorsal fairing (presentation overlay)
    if (!is_analysis && allow_decorative && params.show_class_a_gordon) {
        const auto gordon = lab::build_class_a_gordon_patch(
            std::max(0.45, static_cast<double>(params.fuselage_length_m) * 0.72),
            std::max(0.14, static_cast<double>(params.fuselage_radius_m) * 2.2),
            std::max(0.05, static_cast<double>(params.fuselage_radius_m) * 0.95),
            0.22, 18, 14);
        if (gordon.valid) {
            const std::uint32_t base_vi = static_cast<std::uint32_t>(out.vertices.size());
            const float z_off = std::max(0.03f, params.fuselage_radius_m * 0.35f);
            for (std::size_t i = 0; i < gordon.points.size(); ++i) {
                const auto &p = gordon.points[i];
                const auto &n = gordon.normals[i];
                out.vertices.push_back({p[0], p[1], p[2] + z_off, n[0], n[1], n[2], 0.86f, 0.90f, 0.96f, 0.15f});
            }
            for (std::size_t k = 0; k + 2 < gordon.tri_indices.size(); k += 3) {
                out.indices.push_back(base_vi + gordon.tri_indices[k]);
                out.indices.push_back(base_vi + gordon.tri_indices[k + 1]);
                out.indices.push_back(base_vi + gordon.tri_indices[k + 2]);
            }
        }
    }

    // Apply embedded 3D VLM / Viscous 3D CFD & Nonlinear/C3D8I FEM contours when revision hash matches
    const std::uint64_t cur_rev = compute_design_revision_hash(params);
    if (!is_analysis) {
        out.scalar_tf = compute_scalar_transfer_function(shading, params, cfd_fea, gfx);
    }
    if (!is_analysis && cfd_fea &&
        (cfd_fea->has_field || cfd_fea->has_viscous_3d || cfd_fea->has_nonlinear_fea) &&
        cfd_fea->design_rev_hash == cur_rev) {
        const std::size_t n_tris = out.indices.size() / 3;
        if (!out.vertices.empty()) {
            const float kNaNf = std::numeric_limits<float>::quiet_NaN();
            for (auto &v : out.vertices) {
                v.cp = kNaNf;
            }
            std::vector<double> accum(out.vertices.size(), 0.0);
            std::vector<int> counts(out.vertices.size(), 0);
            for (std::size_t t = 0; t < n_tris; ++t) {
                std::size_t field_index = t;
                if (ordered_exact_part) {
                    const auto &surface_map = cfd_fea->surface_to_analysis_triangle;
                    if (t >= surface_map.size()) continue;
                    field_index = surface_map[t];
                }
                float scalar = kNaNf;
                if (shading == ShadingMode::StressVonMises) {
                    if (field_index < cfd_fea->panel_vm_mpa.size()) scalar = cfd_fea->panel_vm_mpa[field_index];
                } else if (shading == ShadingMode::PlasticCompositeDamage) {
                    if (field_index < cfd_fea->panel_damage_fi.size() && !out.scalar_tf.is_global_only) {
                        scalar = cfd_fea->panel_damage_fi[field_index];
                    }
                } else if (shading == ShadingMode::ViscousYPlusThermal) {
                    if (field_index < cfd_fea->panel_y_plus.size()) scalar = cfd_fea->panel_y_plus[field_index];
                } else {
                    const auto &cp = cfd_fea->display_pressure_cp();
                    if (field_index < cp.size()) scalar = cp[field_index];
                }
                if (!std::isfinite(scalar)) continue;
                for (int k = 0; k < 3; ++k) {
                    const std::uint32_t vi = out.indices[3 * t + k];
                    if (vi < out.vertices.size()) {
                        accum[vi] += static_cast<double>(scalar);
                        counts[vi] += 1;
                    }
                }
            }
            for (std::size_t vi = 0; vi < out.vertices.size(); ++vi) {
                if (counts[vi] > 0) {
                    out.vertices[vi].cp = static_cast<float>(accum[vi] / static_cast<double>(counts[vi]));
                }
            }
        }
        if (params.show_streamlines && cfd_fea->viewed_pressure_cp.empty() &&
            !cfd_fea->streamlines_3d.empty()) {
            for (const auto &line : cfd_fea->streamlines_3d) {
                for (std::size_t i = 0; i + 1 < line.size(); ++i) {
                    const float frac = static_cast<float>(i) / static_cast<float>(std::max<std::size_t>(1, line.size() - 1));
                    const float r = 0.14f + 0.72f * frac;
                    const float g = 0.62f + 0.25f * (1.0f - std::abs(frac - 0.5f));
                    const float b = 0.98f - 0.55f * frac;
                    out.wake_lines.push_back({line[i][0], line[i][1], line[i][2], r, g, b});
                    out.wake_lines.push_back({line[i + 1][0], line[i + 1][1], line[i + 1][2], r, g, b});
                }
            }
        }
        if (cfd_fea->has_viscous_3d) {
            // Render volumetric slice velocity vectors & Q-criterion vortex core glyphs
            for (const auto &sc : cfd_fea->viscous_res.slice_cells) {
                if (sc.solid) continue;
                const float vm = std::sqrt(sc.vel_m_s[0]*sc.vel_m_s[0] + sc.vel_m_s[1]*sc.vel_m_s[1] + sc.vel_m_s[2]*sc.vel_m_s[2]);
                if (vm < 1e-2f) continue;
                const float inv_v = 0.045f / std::max(5.0f, vm);
                const float col_t = std::clamp(sc.cp * 0.5f + 0.5f, 0.0f, 1.0f);
                out.wake_lines.push_back({sc.center_m[0], sc.center_m[1], sc.center_m[2], 0.15f + 0.75f * col_t, 0.58f, 0.92f - 0.65f * col_t});
                out.wake_lines.push_back({sc.center_m[0] + sc.vel_m_s[0] * inv_v,
                                          sc.center_m[1] + sc.vel_m_s[1] * inv_v,
                                          sc.center_m[2] + sc.vel_m_s[2] * inv_v, 0.95f, 0.45f, 0.12f});
            }
            for (const auto &vc : cfd_fea->viscous_res.q_vortex_cores) {
                const float r = 0.015f;
                out.wake_lines.push_back({vc[0] - r, vc[1], vc[2], 0.85f, 0.18f, 0.88f});
                out.wake_lines.push_back({vc[0] + r, vc[1], vc[2], 0.85f, 0.18f, 0.88f});
                out.wake_lines.push_back({vc[0], vc[1], vc[2] - r, 0.85f, 0.18f, 0.88f});
                out.wake_lines.push_back({vc[0], vc[1], vc[2] + r, 0.85f, 0.18f, 0.88f});
            }
            if (params.show_cfd_isosurface) {
                const auto iso = lab::extract_cfd_isosurface_marching_tets(
                    cfd_fea->viscous_res, params.isosurface_field_kind, params.isosurface_value);
                if (iso.valid && !iso.verts.empty()) {
                    const std::uint32_t base_vi = static_cast<std::uint32_t>(out.vertices.size());
                    const float cp_col = (params.isosurface_field_kind == 0) ? 0.65f : -0.95f;
                    for (std::size_t k = 0; k < iso.verts.size(); ++k) {
                        const auto &pv = iso.verts[k];
                        const auto &nv = iso.normals[k];
                        out.vertices.push_back({pv[0], pv[1], pv[2], nv[0], nv[1], nv[2], 0.18f, 0.78f, 0.92f, cp_col});
                    }
                    for (std::size_t k = 0; k + 2 < iso.indices.size(); k += 3) {
                        out.indices.push_back(base_vi + iso.indices[k]);
                        out.indices.push_back(base_vi + iso.indices[k + 1]);
                        out.indices.push_back(base_vi + iso.indices[k + 2]);
                    }
                }
                const auto &pp = params.probe_pos_m;
                const float pr = 0.032f;
                out.wake_lines.push_back({pp[0] - pr, pp[1], pp[2], 0.05f, 0.90f, 0.90f});
                out.wake_lines.push_back({pp[0] + pr, pp[1], pp[2], 0.05f, 0.90f, 0.90f});
                out.wake_lines.push_back({pp[0], pp[1] - pr, pp[2], 0.05f, 0.90f, 0.90f});
                out.wake_lines.push_back({pp[0], pp[1] + pr, pp[2], 0.05f, 0.90f, 0.90f});
                out.wake_lines.push_back({pp[0], pp[1], pp[2] - pr, 0.05f, 0.90f, 0.90f});
                out.wake_lines.push_back({pp[0], pp[1], pp[2] + pr, 0.05f, 0.90f, 0.90f});
            }
        }
    }

    // Visual Toroidal Tip Loop, Ion EHD Grid, or Cyclorotor Pitching Drum Overlay (Presentation-only)
    if (!is_analysis && allow_decorative) {
        if (params.toroidal_prop_enabled) {
            const int nr = std::clamp(params.rotor_count, 1, 12);
            const float r_tor = std::max(0.06f, params.prop_diameter_m * 0.48f);
            for (int i = 0; i < nr && params.family == VehicleFamily::Multirotor; ++i) {
                const float ang = (kPi / static_cast<float>(nr)) + 2.0f * kPi * static_cast<float>(i) / static_cast<float>(nr);
                add_hollow_duct(out, {params.arm_length_m * std::cos(ang), params.arm_length_m * std::sin(ang), 0.032f},
                                r_tor - 0.008f, r_tor + 0.008f, 0.012f, 20, 0.16f, 0.88f, 0.98f);
            }
        } else if (params.alt_prop_mode == 1) {
            // High-voltage EHD copper collector + emitter wire frame underneath airframe
            add_oriented_box(out, {0.0f, 0.0f, -0.055f}, {params.arm_length_m * 1.4f, params.arm_length_m * 1.4f, 0.012f},
                             0.0f, 0.82f, 0.50f, 0.22f);
        } else if (params.alt_prop_mode == 2) {
            // Horizontal pitching-blade Cyclorotor drums on left/right flanks
            for (float sy : {-params.arm_length_m * 0.65f, params.arm_length_m * 0.65f}) {
                add_hollow_duct(out, {0.0f, sy, 0.03f}, 0.09f, 0.105f, 0.18f, 18, 0.24f, 0.55f, 0.88f, {kPi * 0.5f, 0.0f, 0.0f});
            }
        }
    }

    // Smooth shared-vertex normals ONLY within matching solid & face topology (no cross-part 0.25 mm merging)
    if (!out.vertices.empty()) {
        std::vector<std::uint32_t> vert_solid(out.vertices.size(), 0u);
        std::vector<int> vert_face(out.vertices.size(), -1);
        const std::size_t nt_sm = out.indices.size() / 3;
        for (std::size_t t = 0; t < nt_sm; ++t) {
            const std::uint32_t sid = (t < out.tri_solid_ids.size()) ? out.tri_solid_ids[t] : 0u;
            const int fid = (t < out.tri_face_ids.size()) ? out.tri_face_ids[t] : -1;
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t vi = out.indices[3 * t + k];
                if (vi < out.vertices.size()) {
                    vert_solid[vi] = sid;
                    if (vert_face[vi] < 0) vert_face[vi] = fid;
                }
            }
        }
        auto hash_pos = [&](std::size_t vi) -> std::uint64_t {
            const MeshVertex &v = out.vertices[vi];
            const auto qx = static_cast<std::int64_t>(std::llround(v.px * 100000.0f));
            const auto qy = static_cast<std::int64_t>(std::llround(v.py * 100000.0f));
            const auto qz = static_cast<std::int64_t>(std::llround(v.pz * 100000.0f));
            const std::uint64_t fid_tag = static_cast<std::uint64_t>(vert_face[vi] + 1) * 911382323ULL;
            const std::uint64_t sid_tag = static_cast<std::uint64_t>(vert_solid[vi]) * 2654435761ULL;
            return (static_cast<std::uint64_t>(qx) * 73856093ULL) ^
                   (static_cast<std::uint64_t>(qy) * 19349663ULL) ^
                   (static_cast<std::uint64_t>(qz) * 83492791ULL) ^
                   sid_tag ^ fid_tag;
        };
        std::unordered_map<std::uint64_t, std::vector<std::size_t>> buckets;
        buckets.reserve(out.vertices.size());
        for (std::size_t i = 0; i < out.vertices.size(); ++i) {
            buckets[hash_pos(i)].push_back(i);
        }
        std::vector<Vec3> orig_n(out.vertices.size());
        for (std::size_t i = 0; i < out.vertices.size(); ++i) {
            orig_n[i] = {out.vertices[i].nx, out.vertices[i].ny, out.vertices[i].nz};
        }
        for (const auto &[key, idxs] : buckets) {
            if (idxs.size() < 2) continue;
            for (std::size_t a : idxs) {
                Vec3 acc = orig_n[a];
                for (std::size_t b : idxs) {
                    if (a == b || vert_solid[a] != vert_solid[b]) continue;
                    const float d = orig_n[a].x * orig_n[b].x + orig_n[a].y * orig_n[b].y + orig_n[a].z * orig_n[b].z;
                    if (d > 0.72f) {
                        acc.x += orig_n[b].x;
                        acc.y += orig_n[b].y;
                        acc.z += orig_n[b].z;
                    }
                }
                const Vec3 sn = normalize_v(acc);
                out.vertices[a].nx = sn.x;
                out.vertices[a].ny = sn.y;
                out.vertices[a].nz = sn.z;
            }
        }
    }

    if (!is_analysis && shading == ShadingMode::SurfaceCurvature && !out.vertices.empty() && !out.indices.empty()) {
        std::vector<std::array<float, 3>> vpos;
        vpos.reserve(out.vertices.size());
        for (const auto &v : out.vertices) vpos.push_back({v.px, v.py, v.pz});
        const auto h_vals = lab::compute_mesh_mean_curvature(vpos, out.indices);
        float cmin = std::numeric_limits<float>::infinity();
        float cmax = -std::numeric_limits<float>::infinity();
        for (std::size_t vi = 0; vi < out.vertices.size(); ++vi) {
            const float hv = 0.14f * h_vals[vi];
            out.vertices[vi].cp = hv;
            if (std::isfinite(hv)) {
                cmin = std::min(cmin, hv);
                cmax = std::max(cmax, hv);
            }
        }
        if (std::isfinite(cmin) && std::isfinite(cmax)) {
            out.scalar_tf.data_min = cmin;
            out.scalar_tf.data_max = cmax;
            if (!params.lock_scalar_range) {
                out.scalar_tf.disp_min = cmin;
                out.scalar_tf.disp_max = (std::abs(cmax - cmin) < 1e-6f) ? (cmin + 1.0f) : cmax;
            }
        }
    }

    return out;
}

GeneratedCADScene build_200part_benchmark_scene(int selected_part_idx) {
    GeneratedCADScene out;
    out.geometry_version = g_scene_geometry_version.fetch_add(1, std::memory_order_relaxed);
    int part_i = 0;
    auto push_part = [&](const std::string &name, const std::string &cat, double m, Vec3 pos,
                         std::array<float, 3> half_ext = {0.03f, 0.03f, 0.03f}) {
        out.assembly_parts.push_back({name, cat, m, {pos.x, pos.y, pos.z}, false, half_ext});
        ++part_i;
    };

    // 2 plates
    for (int i = 0; i < 2; ++i) {
        const bool sel = (part_i == selected_part_idx);
        add_oriented_box(out, {0.0f, 0.0f, i * 0.05f}, {0.40f, 0.30f, 0.012f}, 0.0f,
                         sel ? 0.25f : 0.76f, sel ? 0.56f : 0.80f, sel ? 0.90f : 0.85f);
        push_part("plate_" + std::to_string(part_i), "Plate", 0.28, {0.0f, 0.0f, i * 0.05f});
    }
    // 6 arms + 6 motors + 12 blades + 6 battery packs = 30
    for (int i = 0; i < 6; ++i) {
        const float ang = 2.0f * kPi * static_cast<float>(i) / 6.0f;
        const Vec3 tip{0.62f * std::cos(ang), 0.62f * std::sin(ang), 0.04f};
        add_oriented_box(out, {tip.x * 0.5f, tip.y * 0.5f, 0.015f}, {0.55f, 0.032f, 0.022f}, ang, 0.75f, 0.80f, 0.85f);
        push_part("arm_" + std::to_string(part_i), "Arm", 0.11, tip);

        add_cylinder_z(out, tip, 0.028f, 0.030f, 16, 0.30f, 0.35f, 0.42f);
        push_part("motor_" + std::to_string(part_i), "Motor", 0.14, tip);

        for (int b = 0; b < 2; ++b) {
            add_twisted_propeller(out, {tip.x, tip.y, tip.z + 0.03f}, 0.40f, 15.0f, 1, 0.0f, part_i == selected_part_idx);
            push_part("blade_" + std::to_string(part_i), "Blade", 0.02, tip);
        }
        const Vec3 pk{-0.15f + i * 0.06f, -0.05f, -0.04f};
        add_oriented_box(out, pk, {0.05f, 0.09f, 0.045f}, 0.0f, 0.28f, 0.34f, 0.44f);
        push_part("pack_" + std::to_string(part_i), "Battery", 0.32, pk);
    }
    // 8 avionics boards
    for (int i = 0; i < 8; ++i) {
        const Vec3 bd{-0.08f + (i % 4) * 0.05f, -0.035f + (i / 4) * 0.055f, 0.06f};
        add_oriented_box(out, bd, {0.04f, 0.04f, 0.008f}, 0.0f, 0.18f, 0.52f, 0.82f);
        push_part("board_" + std::to_string(part_i), "Board", 0.03, bd);
    }
    // 160 fasteners (2 layers of 80)
    for (int f = 0; f < 160; ++f) {
        const int layer = f / 80;
        const int idx = f % 80;
        const Vec3 fp{-0.18f + (idx % 10) * 0.039f, -0.13f + (idx / 10) * 0.037f, layer * 0.05f};
        add_cylinder_z(out, fp, 0.004f, 0.010f, 8, 0.55f, 0.58f, 0.63f);
        push_part("fastener_" + std::to_string(part_i), "Fastener", 0.002, fp);
    }
    return out;
}

GeneratedCADScene build_2000part_benchmark_scene(int selected_part_idx) {
    GeneratedCADScene out;
    out.geometry_version = g_scene_geometry_version.fetch_add(1, std::memory_order_relaxed);
    std::vector<lab::AabbItem> bvh_items;
    bvh_items.reserve(2000);
    int part_i = 0;
    auto push_part = [&](const std::string &name, const std::string &cat, double m, Vec3 pos, Vec3 half_ext) {
        out.assembly_parts.push_back({name, cat, m, {pos.x, pos.y, pos.z}, false, {half_ext.x, half_ext.y, half_ext.z}});
        bvh_items.push_back({
            part_i,
            {pos.x - half_ext.x, pos.y - half_ext.y, pos.z - half_ext.z},
            {pos.x + half_ext.x, pos.y + half_ext.y, pos.z + half_ext.z},
        });
        ++part_i;
    };

    // 180 structural airframe plates, wing spars, ribs, stringers & avionics
    for (int r = 0; r < 60; ++r) {
        const float y = -0.90f + static_cast<float>(r) * (1.80f / 59.0f);
        const bool sel = (part_i == selected_part_idx);
        add_oriented_box(out, {0.0f, y, 0.02f}, {0.28f, 0.008f, 0.042f}, 0.0f,
                         sel ? 0.25f : 0.74f, sel ? 0.56f : 0.79f, sel ? 0.90f : 0.86f);
        push_part("wing_rib_" + std::to_string(r), "Structure", 0.035, {0.0f, y, 0.02f}, {0.14f, 0.004f, 0.021f});
    }
    for (int s = 0; s < 60; ++s) {
        const float x = -0.11f + (s % 4) * 0.07f;
        const float y = -0.82f + (s / 4) * 0.11f;
        add_oriented_box(out, {x, y, 0.042f}, {0.012f, 0.105f, 0.008f}, 0.0f, 0.28f, 0.44f, 0.72f);
        push_part("stringer_" + std::to_string(s), "Structure", 0.018, {x, y, 0.042f}, {0.006f, 0.052f, 0.004f});
    }
    for (int f = 0; f < 60; ++f) {
        const float z = (f < 30) ? -0.025f : 0.068f;
        const float x = -0.75f + (f % 30) * 0.05f;
        add_oriented_box(out, {x, 0.0f, z}, {0.040f, 0.14f, 0.008f}, 0.0f, 0.34f, 0.38f, 0.46f);
        push_part("keel_frame_" + std::to_string(f), "Fuselage", 0.045, {x, 0.0f, z}, {0.020f, 0.07f, 0.004f});
    }

    // Prototype hex-head fastener mesh for GPU hardware instancing (glDrawElementsInstanced)
    {
        GeneratedCADScene proto;
        add_cylinder_z(proto, {0.0f, 0.0f, 0.0f}, 0.004f, 0.012f, 8, 0.60f, 0.65f, 0.72f);
        out.instance_proto_verts = std::move(proto.vertices);
        out.instance_proto_indices = std::move(proto.indices);
    }
    // 1,820 hardware-instanced ISO fasteners along wing spars & fuselage skins (total = 2,000 parts)
    out.instances.reserve(1820);
    for (int i = 0; i < 1820; ++i) {
        const int row = i / 91;
        const int col = i % 91;
        const float x = -0.12f + static_cast<float>(row % 10) * 0.026f;
        const float y = -0.89f + static_cast<float>(col) * (1.78f / 90.0f);
        const float z = (row >= 10) ? -0.002f : 0.045f;
        InstanceXform inst;
        inst.pos_m[0] = x; inst.pos_m[1] = y; inst.pos_m[2] = z;
        inst.scale = 1.0f;
        inst.color[0] = 0.66f; inst.color[1] = 0.72f; inst.color[2] = 0.80f;
        out.instances.push_back(inst);
        push_part("iso_bolt_" + std::to_string(i), "Fastener", 0.0018, {x, y, z}, {0.004f, 0.004f, 0.006f});
    }

    lab::SpatialBVH bvh;
    bvh.build(std::move(bvh_items));
    out.bvh_overlap_pairs = static_cast<int>(bvh.find_all_overlapping_pairs().size());
    return out;
}

namespace {

double halton_seq(int idx, int base) {
    double f = 1.0, r = 0.0;
    int i = idx + 1;
    while (i > 0) {
        f /= static_cast<double>(base);
        r += f * static_cast<double>(i % base);
        i /= base;
    }
    return r;
}

double quasi_norm(int idx, int base) {
    // Symmetric triangular/normal-like variate in [-2.2, +2.2] from Halton sequence
    const double u1 = halton_seq(idx, base);
    const double u2 = halton_seq(idx, base + 2);
    return (u1 + u2 - 1.0) * 2.2;
}

void apply_monte_carlo_flight_success(const AircraftDesignParams &params, LiveEvidenceSummary &summary,
                                      double base_stability_pct, bool has_rotor_tip_gate, double s_ref) {
    constexpr int kTrials = 200;
    summary.monte_carlo_trials = 0;
    if (summary.validation_status == "FAIL") {
        summary.monte_carlo_passed = 0;
        summary.predicted_readiness_pct = 0.0;
        summary.monte_carlo_limiter = summary.benchmark_source_tag;
        return;
    }

    const double weight_nom = std::max(0.05, summary.total_mass_kg * 9.80665);
    const double cap_nom = weight_nom * std::max(0.0, summary.thrust_to_weight);
    const double mfg_tol = std::clamp(static_cast<double>(params.mfg_tolerance_pct) / 100.0, 0.005, 0.35);
    const double wind_nom = std::max(0.0, summary.wind_speed_m_s);
    const double turb = std::clamp(static_cast<double>(params.turbulence_pct) / 100.0, 0.0, 0.8);
    const double rain = std::max(0.0, static_cast<double>(params.rain_mm_h));
    const double v_cutoff = std::max(0.0, summary.cutoff_voltage_v);
    const double v_bus_nom = std::max(v_cutoff + 0.2, summary.loaded_bus_voltage_v);
    const double sag_nom = std::max(0.15, summary.hover_or_cruise_current_a * std::max(0.008, static_cast<double>(params.battery_r0_ohm)));
    const double temp_rise_nom = std::max(2.0, summary.motor_temp_c - static_cast<double>(params.oat_c));
    const double temp_limit = (params.family == VehicleFamily::RocketSpacecraft) ? 1850.0
                              : ((params.family == VehicleFamily::Jet || params.family == VehicleFamily::Airliner) ? 900.0 : 95.0);

    int passed = 0;
    int fail_thrust = 0, fail_batt = 0, fail_therm = 0, fail_struct = 0, fail_mach = 0;
    for (int k = 0; k < kTrials; ++k) {
        const double z_mass = quasi_norm(k, 2);
        const double z_wind = quasi_norm(k, 3);
        const double z_thr = quasi_norm(k, 5);
        const double z_elec = quasi_norm(k, 7);
        const double z_mat = quasi_norm(k, 11);

        const double weight_k = weight_nom * std::max(0.70, 1.0 + mfg_tol * 0.55 * z_mass);
        const double gust_k = std::max(0.0, wind_nom * (1.0 + turb * 0.65 * z_wind) + (turb * 6.5) * std::max(0.0, z_wind));
        const double wind_drag_k = 0.5 * std::max(0.2, summary.air_density_kg_m3) * (0.22 + 0.08 * std::max(0.02, s_ref)) * gust_k * gust_k;
        // A single forward propulsor must overcome drag. Lift acts normal to the flow.
        const double req_k = uses_wing_propeller(params.family)
                                 ? std::max(0.0, summary.drag_n) + wind_drag_k
                             : (params.family == VehicleFamily::Airliner || params.family == VehicleFamily::Jet)
                                 ? weight_k * 0.92
                                 : std::hypot(weight_k, wind_drag_k);

        const double rho_k = std::clamp(1.0 - 0.04 * z_wind - 0.015 * std::max(0.0, z_elec), 0.78, 1.12);
        const double wet_k = 1.0 - std::min(0.18, rain * 0.0025);
        const double avail_k = cap_nom * rho_k * wet_k * std::max(0.55, 1.0 + mfg_tol * 0.65 * z_thr);
        const double load_ratio = req_k / std::max(1e-4, avail_k);

        const double v_bus_k = v_bus_nom - sag_nom * (std::max(0.8, load_ratio * 1.1) - 1.0 + mfg_tol * 1.1 * std::max(0.0, z_elec));
        const double temp_k = static_cast<double>(params.oat_c) + 4.0 * std::max(0.0, z_elec) +
                              temp_rise_nom * std::max(0.85, load_ratio * (1.0 + 0.5 * mfg_tol * std::max(0.0, z_elec)));
        const double fos_k = summary.structural_fos * std::max(0.50, 1.0 - mfg_tol * 0.75 * std::max(0.0, z_mat)) / std::max(0.85, load_ratio * 0.95);
        const double mach_k = summary.rotor_tip_mach * (1.0 + 0.04 * std::max(0.0, z_thr));

        if (load_ratio > 1.0) {
            ++fail_thrust;
        } else if (v_cutoff > 0.5 && v_bus_k < v_cutoff) {
            ++fail_batt;
        } else if (temp_k > temp_limit) {
            ++fail_therm;
        } else if (fos_k < 1.15) {
            ++fail_struct;
        } else if (has_rotor_tip_gate && mach_k > 0.70) {
            ++fail_mach;
        } else {
            ++passed;
        }
    }

    summary.monte_carlo_trials = kTrials;
    summary.monte_carlo_passed = passed;
    const double mc_pct = (100.0 * static_cast<double>(passed)) / static_cast<double>(kTrials);
    (void)base_stability_pct;
    if (passed == kTrials) {
        summary.predicted_readiness_pct = 100.0;
        summary.monte_carlo_limiter = "None (200/200 static margins ok)";
    } else {
        summary.predicted_readiness_pct = mc_pct;
        int best_f = fail_thrust;
        std::string reason = "Gust Climb / Thrust Margin";
        if (fail_batt > best_f) { best_f = fail_batt; reason = "Battery Sag Below Cutoff"; }
        if (fail_therm > best_f) { best_f = fail_therm; reason = "Thermal Overheat Limit"; }
        if (fail_struct > best_f) { best_f = fail_struct; reason = "Structural / Gust Load FoS"; }
        if (fail_mach > best_f) { reason = "Rotor Tip Compressibility"; }
        summary.monte_carlo_limiter = reason + " (" + std::to_string(best_f) + "/200 fail)";
    }
}

void populate_extended_engineering_suites(const AircraftDesignParams &params, LiveEvidenceSummary &summary,
                                          double s_ref, double v, double rho, double mach, double reynolds) {
    lab::OrbitalTransferParams op;
    op.r2_alt_km = std::max(180.0, static_cast<double>(params.orbit_target_alt_km));
    op.shielding_al_mm = params.titanium_screws ? 5.0 : 3.5;
    summary.ext_orbital = lab::evaluate_orbital_and_transfer(op);

    lab::AreaRuleRansParams ap;
    ap.alpha_deg = static_cast<double>(params.alpha_deg);
    ap.mach = std::max(0.03, mach);
    ap.reynolds = std::max(1e4, reynolds);
    ap.thickness_frac = std::clamp(static_cast<double>(params.wing_tc_ratio), 0.04, 0.22);
    ap.vortex_generators = params.vortex_generators;
    ap.area_rule_bump_ratio = params.stealth_shaping ? 1.08 : 1.18;
    summary.ext_aero = lab::evaluate_zhukovsky_and_rans_2d(ap);

    lab::AdvancedPropulsionCycleParams cp;
    cp.scramjet_mach = std::max(2.5, mach > 2.0 ? mach : 6.0);
    summary.ext_cycles = lab::evaluate_advanced_propulsion_cycles(cp);

    lab::FlutterFractureParams fp;
    fp.airspeed_m_s = std::max(5.0, v);
    fp.air_density_kg_m3 = rho;
    fp.half_chord_m = std::max(0.03, static_cast<double>(params.root_chord_m) * 0.5);
    fp.span_m = std::max(0.25, static_cast<double>(params.wingspan_m));
    fp.initial_crack_mm = std::max(0.1, static_cast<double>(params.initial_crack_mm));
    summary.ext_flutter = lab::evaluate_flutter_and_fracture(fp);

    lab::FlightDynamicsControlParams fdp;
    fdp.airspeed_m_s = std::max(6.0, v);
    fdp.mass_kg = std::max(0.2, summary.total_mass_kg);
    fdp.wing_area_m2 = std::max(0.04, s_ref);
    fdp.wingspan_m = std::max(0.25, static_cast<double>(params.wingspan_m));
    fdp.mean_chord_m = std::max(0.06, static_cast<double>(params.root_chord_m));
    summary.ext_controls = lab::evaluate_flight_dynamics_and_control(fdp);

    lab::CarpetSizingSafetyParams csp;
    csp.mass_kg = std::max(0.2, summary.total_mass_kg);
    csp.wing_area_m2 = std::max(0.04, s_ref);
    csp.max_thrust_n = std::max(2.0, csp.mass_kg * 9.80665 * 0.45);
    csp.cruise_speed_m_s = std::max(8.0, v);
    csp.rho_kg_m3 = rho;
    csp.redundant_channels = std::clamp(params.redundant_fcc_channels, 1, 4);
    summary.ext_sizing = lab::evaluate_carpet_sizing_and_safety(csp);

    lab::MfgVirtualTestParams mp;
    mp.cruise_speed_m_s = std::max(14.0, v);
    mp.dive_speed_m_s = std::max(mp.cruise_speed_m_s * 1.4, 30.0);
    mp.wing_loading_n_m2 = (csp.mass_kg * 9.80665) / csp.wing_area_m2;
    summary.ext_mfg = lab::evaluate_mfg_and_virtual_test(mp);

    lab::AircraftSubsystemsParams sp;
    sp.hyd_pressure_bar = std::max(50.0, static_cast<double>(params.hyd_pressure_bar));
    sp.flight_alt_m = std::max(0.0, static_cast<double>(params.altitude_asl_m));
    sp.touchdown_mass_kg = std::max(0.5, summary.total_mass_kg);
    sp.touchdown_speed_m_s = std::max(8.0, v * 0.7);
    summary.ext_subsystems = lab::evaluate_aircraft_subsystems(sp);

    lab::SignaturesEmcParams sigp;
    sigp.faceted_shaping = params.stealth_shaping;
    sigp.s_duct_intake = params.stealth_shaping;
    sigp.internal_bay = params.stealth_shaping;
    sigp.ram_thickness_mm = params.use_stealth_ram ? std::max(0.1, static_cast<double>(params.ram_thickness_mm)) : 0.0;
    sigp.lightning_ka = std::max(20.0, static_cast<double>(params.lightning_ka));
    sigp.frontal_area_m2 = std::max(0.02, s_ref * 0.25);
    summary.ext_signatures = lab::evaluate_signatures_and_emc(sigp);

    lab::FaultTolHmiMroParams mrop;
    mrop.voter_channels = std::clamp(params.redundant_fcc_channels, 1, 4);
    summary.ext_mro = lab::evaluate_ft_hmi_and_mro(mrop);

    // Installed rotor comparisons need the live thrust and wind demand calculated below.
    summary.ext_alt_prop = {};
    if (params.alt_prop_mode != 0) {
        lab::AltPropulsionParams concept_params;
        concept_params.mode = params.alt_prop_mode;
        concept_params.rotor_count = params.rotor_count;
        concept_params.ehd_voltage_kv = params.ehd_voltage_kv;
        concept_params.ehd_gap_mm = params.ehd_gap_mm;
        concept_params.cyclorotor_rpm = params.cyclorotor_rpm;
        concept_params.vehicle_mass_kg = summary.total_mass_kg;
        concept_params.air_density_kg_m3 = rho;
        summary.ext_alt_prop = lab::evaluate_alternative_propulsion(concept_params);
    }

    auto &afcp = summary.afc_inputs;
    afcp.airspeed_m_s = std::max(12.0, v);
    afcp.air_density_kg_m3 = std::max(0.08, rho);
    afcp.wing_area_m2 = std::max(0.1, s_ref);
    afcp.wingspan_m = std::max(0.5, static_cast<double>(params.wingspan_m));
    afcp.sweep_deg = static_cast<double>(params.sweep_deg);
    afcp.n_afc_slots = std::clamp(params.afc_slots, 2, 32);
    afcp.bleed_frac_pct = params.afc_enabled ? std::clamp<double>(params.afc_bleed_pct, 0.0, 20.0) : 0.0;
    afcp.backup_flaps_locked = params.afc_backup_flaps_locked;
    summary.ext_afc_inventor = lab::evaluate_active_flow_and_invention(afcp);
}

} // namespace

bool multirotor_drive_available(const AircraftDesignParams &p, const GeneratedCADScene &scene) {
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    if (p.family != VehicleFamily::Multirotor || p.rotor_count < 1 || p.rotor_count > 32 ||
        scene.installed_rotors.size() != static_cast<std::size_t>(p.rotor_count) ||
        !positive(p.motor_mass_kg) || !positive(p.battery_mass_kg) || !positive(p.rotor_rpm) ||
        !positive(p.battery_capacity_ah) || p.battery_cells_s <= 0 || !positive(p.prop_pitch_deg) ||
        (p.use_bench_calibration && p.cal_measured_max_thrust_n != 0.0f &&
         !positive(p.cal_measured_max_thrust_n))) return false;

    const auto installed = [&](const std::string &name) {
        return std::count_if(scene.assembly_parts.begin(), scene.assembly_parts.end(), [&](const auto &part) {
            return part.name == name && !part.suppressed && positive(part.mass_kg);
        }) == 1;
    };
    if (!installed(flight_battery_name(p.battery_cells_s))) return false;
    if (p.has_custom_rotors() && pitched_propeller_input_error(p.active_part, p.prop_pitch_deg)) return false;
    const double diameter = p.installed_prop_diameter_m();
    const int blades = p.installed_prop_blades();
    if (!positive(diameter) || blades < 1) return false;
    // One motor and disk per declared station. Extra loose props have no drive mapping.
    for (int i = 1; i <= p.rotor_count; ++i) {
        const auto suffix = std::to_string(i);
        if (!installed("motor_esc_rotor_" + suffix)) return false;
        const auto id = "rotor_" + suffix;
        const auto it = std::find_if(scene.installed_rotors.begin(), scene.installed_rotors.end(),
                                     [&](const auto &r) { return r.id == id; });
        if (it == scene.installed_rotors.end() || it->diameter_m != diameter || it->blade_count != blades)
            return false;
    }
    return true;
}

bool uses_wing_propeller(VehicleFamily family) {
    return family == VehicleFamily::FixedWing || family == VehicleFamily::Seaplane ||
           family == VehicleFamily::FlyingWing || family == VehicleFamily::MorphingWing;
}

WingPropellerLayout wing_propeller_layout(const AircraftDesignParams &p) {
    switch (p.family) {
    case VehicleFamily::FixedWing:
        return {{p.fuselage_length_m * 0.51f, 0.0f, 0.0f}, p.frame_mass_kg * 0.55};
    case VehicleFamily::Seaplane:
        return {{p.fuselage_length_m * 0.51f, 0.0f, 0.14f}, p.frame_mass_kg * 0.45};
    case VehicleFamily::MorphingWing:
        return {{p.fuselage_length_m * 0.45f, 0.0f, 0.0f}, p.frame_mass_kg};
    case VehicleFamily::FlyingWing:
        return {{-p.root_chord_m * 0.72f, 0.0f, 0.0f}, p.frame_mass_kg};
    default:
        return {};
    }
}

static double apply_project_thrust_limit(const AircraftDesignParams &p, double estimated_thrust_n) {
    if (!p.use_bench_calibration || p.cal_measured_max_thrust_n == 0.0f) return estimated_thrust_n;
    const double limit = p.cal_measured_max_thrust_n;
    if (!std::isfinite(limit) || limit <= 0.0) return 0.0;
    return std::min(estimated_thrust_n, limit);
}

double wing_static_thrust_estimate_n(const AircraftDesignParams &p, const GeneratedCADScene &scene,
                                     double density_kg_m3) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
    if (!uses_wing_propeller(p.family) || !positive(p.motor_mass_kg) || !positive(p.battery_mass_kg) ||
        !positive(p.rotor_rpm) || !positive(p.prop_diameter_m) || !positive(density_kg_m3) ||
        !positive(p.prop_pitch_deg) || !positive(p.battery_capacity_ah) || p.battery_cells_s <= 0 ||
        p.prop_blades < 1 || !std::isfinite(p.mfg_tolerance_pct)) return 0.0;
    const auto present = [&](const char *name) {
        return std::any_of(scene.assembly_parts.begin(), scene.assembly_parts.end(), [&](const auto &part) {
            return part.name == name && !part.suppressed && positive(part.mass_kg);
        });
    };
    if (p.family == VehicleFamily::MorphingWing) {
        if (!present("morph_propulsion") || !present("catalog_4s_pack")) return 0.0;
    } else if (p.family == VehicleFamily::FlyingWing) {
        if (!present("pusher_propulsion") || !present("battery_pack")) return 0.0;
    } else if (!present("propulsion_pack")) return 0.0;
    std::string motor_id;
    switch (p.hardware_catalog_idx) {
    case 0: motor_id = p.active_propulsion_part_id; break;
    case 1: motor_id = "motor_ecoii_2807_1300kv"; break;
    case 3: motor_id = "motor_coreless_7x20_1s"; break;
    default: return 0.0; // EDF and turbine ratings do not describe an open propeller.
    }
    const auto *motor = lab::find_standard_part_by_id(motor_id);
    if (!motor || motor->category != "Motors" || !positive(motor->max_thrust_n)) return 0.0;
    // Existing static screening convention CT = T / (rho A (omega R)^2).
    // UNVERIFIED_ESTIMATE. No advance-ratio curve or inflow dependence is inferred.
    constexpr double pi = std::numbers::pi_v<double>;
    const double radius = 0.5 * wing_propeller_diameter_m(p);
    const double tip = (2.0 * pi / 60.0) * p.rotor_rpm * radius;
    const double pitch = std::clamp(p.prop_pitch_deg / 16.0, 0.5, 1.8);
    const double derating = 1.0 - std::clamp(p.mfg_tolerance_pct / 100.0, 0.0, 0.35);
    const double thrust = 0.016 * density_kg_m3 * pi * radius * radius * tip * tip * pitch * derating;
    return positive(thrust) ? apply_project_thrust_limit(p, std::min(thrust, motor->max_thrust_n)) : 0.0;
}

namespace {

void summarize_fasteners_and_harness(LiveEvidenceSummary &summary, const lab::FastenerHarnessResult &result) {
    summary.bolt_shear_fos = result.joint_shear_fos;
    summary.bolt_torque_nm = result.recommended_torque_nm;
    summary.bolt_bearing_fos = result.bearing_fos;
    summary.wire_drop_v = result.wire_drop_v;
    summary.wire_ampacity_a = result.wire_ampacity_a;
    summary.harness_derating_factor = result.bundle_derating_factor;
    summary.bolt_ok = result.bolt_ok;
    summary.wire_ok = result.wire_ok;
}

void summarize_studies_and_assembly(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                    LiveEvidenceSummary &summary, const EmbeddedCfdFeaCache *cfd_fea) {
    const std::uint64_t cur_rev_eval = compute_design_revision_hash(params);
    if (cfd_fea && cfd_fea->has_field && cfd_fea->design_rev_hash == cur_rev_eval) {
        summary.cfd_fea_solved = true;
        summary.cfd_fluid_cells = cfd_fea->n_fluid_cells;
        summary.cfd_aero_panels = cfd_fea->n_aero_panels;
        summary.fem_solid_elems = cfd_fea->n_solid_elems;
        summary.fem_peak_vm_mpa = cfd_fea->peak_vm_mpa;
        summary.fem_max_disp_mm = cfd_fea->max_disp_mm;
        if (!cfd_fea->aero_solver_label.empty()) {
            summary.active_cfd_solver_method = cfd_fea->aero_solver_label;
        } else if (cfd_fea->has_viscous_3d) {
            summary.active_cfd_solver_method = "3D Cut-Cell Viscous FVM";
        } else if (cfd_fea->last_unstruct_rans.valid) {
            summary.active_cfd_solver_method = "3D Conformal Comp-RANS";
        } else if (cfd_fea->n_aero_panels > 0 || !cfd_fea->panel_cp.empty()) {
            summary.active_cfd_solver_method = "3D VLM + BL/Wave";
        } else {
            summary.active_cfd_solver_method = "Not Solved (Structural-Only)";
        }
        if (!cfd_fea->structural_solver_label.empty()) {
            summary.active_struct_solver_method = cfd_fea->structural_solver_label;
        } else if (cfd_fea->has_nonlinear_fea) {
            summary.active_struct_solver_method = cfd_fea->nonlinear_res.solver_name;
        } else if (cfd_fea->has_conformal_fea) {
            summary.active_struct_solver_method = "Conformal 3D C3D8I FEA";
        } else {
            summary.active_struct_solver_method = "Not Solved";
        }
        if (params.family == VehicleFamily::CustomPart && std::isfinite(cfd_fea->structural_fos))
            summary.structural_fos = cfd_fea->structural_fos;
    } else {
        summary.cfd_fea_solved = false;
        summary.cfd_fluid_cells = 0;
        summary.cfd_aero_panels = 0;
        summary.fem_solid_elems = 0;
        summary.fem_peak_vm_mpa = 0.0;
        summary.fem_max_disp_mm = 0.0;
        summary.active_cfd_solver_method = "Not Solved";
        summary.active_struct_solver_method = params.family == VehicleFamily::CustomPart
            ? "Not Solved" : "Analytical Beam Screening";
    }

    summary.library_parts_count = static_cast<int>(params.inserted_parts.size());
    summary.library_parts_mass_kg = 0.0;
    for (const auto &ip : params.inserted_parts) summary.library_parts_mass_kg += ip.mass_kg;

    const auto &msol = scene.latest_mates_solution;
    summary.mates_active_count = msol.active_mates;
    summary.mates_free_dof = msol.total_free_dof;
    summary.mates_min_clearance_mm = msol.min_clearance_mm;
    summary.mates_limit_violated = msol.any_limit_violated;
    summary.mates_interference = msol.any_interference;
    summary.mates_swept_min_clearance_mm = msol.swept_min_clearance_mm;
    summary.mates_swept_interference = msol.swept_interference;
    summary.mates_summary = msol.summary;
    double mn_fos = std::numeric_limits<double>::infinity();
    bool any_fos = false;
    for (const auto &ms : msol.mate_states) {
        if (ms.reaction_loads_available && std::isfinite(ms.joint_fos)) {
            mn_fos = std::min(mn_fos, ms.joint_fos);
            any_fos = true;
        }
    }
    summary.mates_min_fos = any_fos ? mn_fos : std::numeric_limits<double>::quiet_NaN();
}

} // namespace

void evaluate_live_physics_and_curves(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                      LiveEvidenceSummary &summary, const EmbeddedCfdFeaCache *cfd_fea) {
    // The workbench reuses the summary, including playback state. Refresh
    // optional screens before any family-specific path can return early.
    const double unavailable = std::numeric_limits<double>::quiet_NaN();
    summary.structural_fos = summary.bolt_shear_fos = summary.bolt_torque_nm = summary.bolt_bearing_fos = unavailable;
    summary.wire_drop_v = summary.wire_ampacity_a = summary.harness_derating_factor = unavailable;
    summary.bolt_ok = summary.wire_ok = summary.resonance_safe = false;
    summary.modal_f1_hz = summary.rotor_1p_hz = unavailable;
    summary.spl_dba = summary.bpf_hz = summary.sonic_boom_psf = unavailable;
    summary.rf_margin_db = summary.rcs_dbsm = unavailable;
    summarize_studies_and_assembly(params, scene, summary, cfd_fea);
    summary.benchmark_match_pct = -1.0;
    summary.monte_carlo_trials = 0;
    summary.monte_carlo_passed = 0;
    summary.monte_carlo_limiter.clear();
    summary.rotor_thrust_limit_n = 0.0;
    summary.rocket_traj_t_s.clear();
    summary.rocket_traj_alt_km.clear();
    summary.rocket_traj_q_kpa.clear();
    std::vector<lab::MassPoint> pts;
    std::vector<lab::MassObjectInput> m_objs;
    pts.reserve(scene.assembly_parts.size());
    m_objs.reserve(scene.assembly_parts.size());
    double nonstruct_mass_sum = 0.0;
    int nonstruct_part_count = 0;
    auto is_nonstructural_equipment = [](const AssemblyPartSummary &p) -> bool {
        if (p.is_custom_part && p.category != "Batteries" && p.category != "Avionics" && p.category != "Sensors") {
            return false;
        }
        return (p.name.find("battery") != std::string::npos) ||
               (p.name.find("avionics") != std::string::npos) ||
               (p.name.find("payload") != std::string::npos) ||
               (p.name.find("pilot") != std::string::npos) ||
               (p.name.find("brs_") != std::string::npos) ||
               (p.name == "usable_fuel") || (p.name == "tank_and_ecu") ||
               (p.name == "propulsion_pack") ||
               (p.name == "hv_battery_motors_pack") ||
               (p.category.find("Battery") != std::string::npos) ||
               (p.category.find("LiPo") != std::string::npos) ||
               (p.category.find("Payload") != std::string::npos) ||
               (p.category.find("Sensor") != std::string::npos);
    };
    bool all_extents_ok = !scene.assembly_parts.empty();
    for (const auto &p : scene.assembly_parts) {
        if (p.suppressed) continue;
        if (p.mass_kg > 1e-6) {
            pts.push_back({p.mass_kg, p.position_m});
            if (is_nonstructural_equipment(p)) {
                nonstruct_mass_sum += p.mass_kg;
                ++nonstruct_part_count;
            }
            lab::MassObjectInput mo;
            mo.id = p.name;
            mo.mass_kg = p.mass_kg;
            mo.mass_known = true;
            mo.position_m = p.position_m;
            mo.cog_local_m = {0.0, 0.0, 0.0};
            const double dx = 2.0 * static_cast<double>(p.half_extents_m[0]);
            const double dy = 2.0 * static_cast<double>(p.half_extents_m[1]);
            const double dz = 2.0 * static_cast<double>(p.half_extents_m[2]);
            if (std::isfinite(dx) && std::isfinite(dy) && std::isfinite(dz) &&
                dx > 1e-4 && dy > 1e-4 && dz > 1e-4) {
                mo.inertia_about_own_cog = {
                    (1.0 / 12.0) * p.mass_kg * (dy * dy + dz * dz),
                    (1.0 / 12.0) * p.mass_kg * (dx * dx + dz * dz),
                    (1.0 / 12.0) * p.mass_kg * (dx * dx + dy * dy),
                    0.0, 0.0, 0.0,
                };
                mo.inertia_known = true;
            } else {
                mo.inertia_known = false;
                all_extents_ok = false;
            }
            m_objs.push_back(std::move(mo));
        }
    }
    if (params.family == VehicleFamily::CustomPart && pts.empty()) {
        summary.total_mass_kg = 0.0;
        summary.center_of_mass_m = {};
    }
    if (!pts.empty()) {
        const auto mp = lab::combine_mass_points(pts);
        summary.total_mass_kg = mp.mass_kg;
        summary.center_of_mass_m = mp.center_of_mass_m;
    }
    summary.nonstructural_lumped_mass_kg = nonstruct_mass_sum;
    summary.nonstructural_mass_provenance =
        (nonstruct_part_count > 0) ? "EXPLICIT_NONSTRUCTURAL_ASSEMBLY_PARTS" : "NONE_INSTALLED";
    summary.inertia_tensor_valid = false;
    summary.inertia_mass_consistent = true;
    summary.inertia_provenance = "UNSPECIFIED";
    if (!m_objs.empty() && all_extents_ok) {
        const auto amp = lab::combine_mass_objects(m_objs);
        if (amp.valid && amp.all_masses_known && amp.all_inertias_known) {
            const auto mat = amp.inertia_about_cog.to_matrix();
            summary.inertia_about_cog_kg_m2 = {
                mat[0][0], mat[0][1], mat[0][2],
                mat[1][0], mat[1][1], mat[1][2],
                mat[2][0], mat[2][1], mat[2][2],
            };
            summary.inertia_tensor_valid = true;
            summary.inertia_provenance = "BOUNDING_BOX_EXTENTS_APPROXIMATION";
        }
    }
    summary.modelled_mass_kg = summary.total_mass_kg;
    summary.mass_override_discrepancy_kg = 0.0;
    summary.bench_calibrated = params.use_bench_calibration &&
                               (params.cal_measured_mass_kg > 0.0f || params.cal_measured_max_thrust_n > 0.0f ||
                                params.cal_measured_r0_ohm > 0.0f || params.cal_measured_hover_a > 0.0f);
    if (params.use_bench_calibration && params.cal_measured_mass_kg > 0.005f) {
        const double override_mass = static_cast<double>(params.cal_measured_mass_kg);
        summary.mass_override_discrepancy_kg = override_mass - summary.modelled_mass_kg;
        summary.total_mass_kg = override_mass;
        if (summary.inertia_tensor_valid &&
            std::abs(summary.mass_override_discrepancy_kg) > 1e-4 * std::max(1.0, summary.modelled_mass_kg)) {
            summary.inertia_mass_consistent = false;
            summary.inertia_provenance = "BOUNDING_BOX_EXTENTS_APPROXIMATION_MASS_OVERRIDE_MISMATCH";
        }
    }

    const float spin = params.spin_phase_rad;
    const float wing_flex_m = std::clamp(0.008f * (params.airspeed_m_s / 25.0f) * (params.wingspan_m / 1.5f) *
                                             (1.0f + 0.04f * std::abs(params.alpha_deg)),
                                         0.0f, 0.065f);
    const float elevon_deg = params.rc_roll * 18.0f + params.rc_pitch * 12.0f;

    if (params.family == VehicleFamily::Multirotor || params.family == VehicleFamily::CargoUAV) {
        const int nr = (params.family == VehicleFamily::CargoUAV) ? 6 : std::clamp(params.rotor_count, 1, 32);
        if (nr >= 2) {
            const double clr_prop_d = params.installed_prop_diameter_m();
            std::vector<lab::RotorDisk> disks;
            disks.reserve(nr);
            for (int i = 0; i < nr; ++i) {
                const float angle = (nr == 2) ? (static_cast<float>(i) * kPi)
                                              : ((kPi / static_cast<float>(nr)) + 2.0f * kPi * static_cast<float>(i) / static_cast<float>(nr));
                disks.push_back({{params.arm_length_m * std::cos(angle), params.arm_length_m * std::sin(angle), 0.015},
                                 clr_prop_d * 0.5});
            }
            const auto clr = lab::evaluate_rotor_pair_clearance(disks, 0.020);
            summary.clearance_ok = clr.clear;
            summary.min_tip_clearance_m = clr.minimum_tip_clearance_m;
        } else {
            summary.clearance_ok = true;
            summary.min_tip_clearance_m = 0.5;
        }
    } else {
        summary.clearance_ok = true;
        summary.min_tip_clearance_m = 0.05;
    }

    // Subsonic/transonic/stratospheric ISA altitude + manual wind/turbulence + mfg tolerance derating
    const double alt_m = std::clamp(static_cast<double>(params.altitude_asl_m), 0.0, 35000.0);
    const double t_kelvin = (alt_m <= 11000.0)
                                ? std::max(216.65, 273.15 + static_cast<double>(params.oat_c) - 0.0065 * alt_m)
                                : std::max(216.65, 216.65 + (static_cast<double>(params.oat_c) - 15.0) * 0.15);
    const double p_atm = (alt_m <= 11000.0)
                             ? 101325.0 * std::pow(1.0 - (0.0065 * alt_m) / 288.15, 5.25588)
                             : 22632.06 * std::exp(-(alt_m - 11000.0) / 6341.62);
    const double rho = p_atm / (287.058 * t_kelvin);
    summary.air_density_kg_m3 = rho;
    const double wind_mag = std::hypot(static_cast<double>(params.wind_x_m_s), static_cast<double>(params.wind_y_m_s));
    summary.wind_speed_m_s = wind_mag;

    if (params.family == VehicleFamily::CustomPart) {
        summary.lift_n = summary.drag_n = summary.cl = summary.cd = summary.lift_to_drag = unavailable;
        summary.thrust_to_weight = summary.hover_throttle_pct = summary.est_endurance_min = unavailable;
        summary.hover_or_cruise_current_a = summary.loaded_bus_voltage_v = summary.motor_temp_c = unavailable;
        summary.curve_alpha_deg.clear();
        summary.curve_cl.clear();
        summary.curve_cd.clear();
        summary.predicted_readiness_pct = unavailable;
        summary.benchmark_source_tag.clear();
        summary.validation_status = "UNVALIDATED_CUSTOM";
        summary.status_detail = "Standalone part. Aerodynamic loads require a solved pressure field.";
        return;
    }
    constexpr double mu = 1.789e-5;
    const double a_sound = std::sqrt(1.4 * 287.058 * t_kelvin);
    const double gust_frac = std::clamp(static_cast<double>(params.turbulence_pct) / 100.0, 0.0, 0.6);
    const double peak_wind = wind_mag * (1.0 + gust_frac);
    const double v = std::max(1.0, static_cast<double>(params.airspeed_m_s) + peak_wind * 0.35);
    const double q = 0.5 * rho * v * v;
    const double mac = 0.5 * (params.root_chord_m + params.tip_chord_m);
    summary.mach = v / a_sound;
    summary.reynolds = (rho * v * mac) / mu;

    const double ar = std::max(2.5, scene.aspect_ratio > 0.1 ? scene.aspect_ratio : 6.0);
    const double e_oswald = 0.84;
    const double cl_alpha = (2.0 * kPi * ar) / (ar + 2.0);
    const double m_camber = (!params.airfoil_code.empty() && std::isdigit(static_cast<unsigned char>(params.airfoil_code[0])))
                              ? static_cast<double>(params.airfoil_code[0] - '0') * 0.01
                              : 0.02;
    const double alpha0_rad = -2.0 * m_camber;
    const double alpha_rad = static_cast<double>(params.alpha_deg) * (kPi / 180.0);

    // Rain wet penalty matching adverse_weather.py + custom body/wing part aerodynamic impact
    const double rain = std::max(0.0, static_cast<double>(params.rain_mm_h));
    const double wet_cd_penalty = 0.0018 * std::sqrt(rain);
    const double wet_cl_scale = 1.0 - std::min(0.28, 0.03 * std::sqrt(rain));
    double custom_cd_delta = 0.0;
    double custom_cl_scale = 1.0;
    if (params.attach_custom_part) {
        if (params.active_part.sketch_kind == SketchShapeKind::CustomBodyShell ||
            params.active_part.sketch_kind == SketchShapeKind::RoundedPlate ||
            params.active_part.sketch_kind == SketchShapeKind::HexMount ||
            params.active_part.sketch_kind == SketchShapeKind::FreeformBrep) {
            custom_cd_delta = 0.014 * std::clamp(static_cast<double>(params.active_part.width_m) / 0.08, 0.25, 3.0);
        } else if (params.active_part.sketch_kind == SketchShapeKind::AirfoilSection) {
            custom_cl_scale = 1.06;
            custom_cd_delta = 0.004;
        }
    }
    summary.cl = cl_alpha * (alpha_rad - alpha0_rad) * wet_cl_scale * custom_cl_scale;
    summary.cd = 0.024 + wet_cd_penalty + custom_cd_delta + (summary.cl * summary.cl) / (kPi * ar * e_oswald);
    const double s_ref = std::max(0.05, scene.reference_area_m2);
    summary.lift_n = q * s_ref * summary.cl;
    summary.drag_n = q * s_ref * summary.cd;
    summary.lift_to_drag = summary.cl / std::max(1e-6, summary.cd);

    summary.curve_alpha_deg.clear();
    summary.curve_cl.clear();
    summary.curve_cd.clear();
    for (int a = -4; a <= 14; a += 2) {
        const double arad = static_cast<double>(a) * (kPi / 180.0);
        const double cl_a = cl_alpha * (arad - alpha0_rad) * wet_cl_scale;
        const double cd_a = 0.024 + wet_cd_penalty + (cl_a * cl_a) / (kPi * ar * e_oswald);
        summary.curve_alpha_deg.push_back(static_cast<float>(a));
        summary.curve_cl.push_back(static_cast<float>(cl_a));
        summary.curve_cd.push_back(static_cast<float>(cd_a));
    }

    // Electronics, rotor tip Mach, manual wind drag thrust cost, and manufacturing tolerance derating
    const double mfg_tol = std::clamp(static_cast<double>(params.mfg_tolerance_pct) / 100.0, 0.0, 0.35);
    const double tol_factor = 1.0 - mfg_tol;
    const double weight_n = std::max(0.5, summary.total_mass_kg * 9.80665);
    const bool wing_prop = uses_wing_propeller(params.family);
    const double wing_thrust_n = wing_static_thrust_estimate_n(params, scene, rho);
    const double effective_prop_d = wing_prop ? wing_propeller_diameter_m(params) : params.installed_prop_diameter_m();
    const double r_rot = (params.family == VehicleFamily::Helicopter)
                             ? (static_cast<double>(params.main_rotor_diameter_m) * 0.5)
                             : (effective_prop_d * 0.5);
    const double omega = std::max(0.0, static_cast<double>(params.rotor_rpm) * (2.0 * kPi / 60.0));
    const double v_tip = omega * r_rot;
    summary.rotor_tip_mach = v_tip / a_sound;
    populate_extended_engineering_suites(params, summary, s_ref, v, rho, summary.mach, summary.reynolds);
    summary.m_dd = 0.0;
    summary.cd_wave = 0.0;
    summary.hump_resistance_n = 0.0;
    summary.strouhal = 0.0;
    summary.theodorsen_ck = 1.0;
    summary.wagner_phi = 1.0;
    summary.flex_tip_deflection_mm = 0.0;
    summary.first_bending_mode_hz = 0.0;
    summary.fatigue_stress_ratio = 0.0;
    summary.divergence_margin = 10.0;
    summary.yaw_damping_cn = 0.0;
    summary.roll_moment_nm = 0.0;

    if (params.family == VehicleFamily::RocketSpacecraft) {
        auto rp = rocket_inputs(params);
        rp.wind_speed_m_s = wind_mag;
        rp.turbulence_frac = gust_frac;
        const auto rr = lab::evaluate_rocket_and_hypersonics(rp);
        const auto traj = lab::compute_rocket_ascent_trajectory(rp);
        for (const auto &pt : traj) {
            summary.rocket_traj_t_s.push_back(static_cast<float>(pt.time_s));
            summary.rocket_traj_alt_km.push_back(static_cast<float>(pt.altitude_km));
            summary.rocket_traj_q_kpa.push_back(static_cast<float>(pt.q_kpa));
        }

        summary.total_mass_kg = rr.total_mass_kg;
        summary.thrust_to_weight = rr.liftoff_tw;
        summary.rocket_dv_m_s = rr.net_delta_v_m_s;
        summary.rocket_tps_c = rr.tps_wall_temp_c;
        summary.rocket_kn = rr.knudsen_number;
        summary.rocket_orbit_ok = rr.orbit_capable;
        summary.loaded_bus_voltage_v = summary.cutoff_voltage_v = summary.hover_or_cruise_current_a = unavailable;
        summary.motor_temp_c = rr.tps_wall_temp_c;
        summary.structural_fos = std::max(0.45, (65000.0 * tol_factor) / std::max(100.0, rr.max_q_pa));
        summary.est_endurance_min = rr.delta_v_stage1_m_s / 1500.0;
        summary.mach = rp.reentry_speed_m_s / 300.0;
        if (!rr.flight_ok) {
            summary.validation_status = "FAIL";
            summary.predicted_readiness_pct = 0.0;
            summary.monte_carlo_passed = 0;
            summary.monte_carlo_limiter = "Ascent / TPS Failure";
            summary.benchmark_source_tag = !rr.liftoff_ok ? "Liftoff Thrust-to-Weight < 1.15"
                                                          : (!rr.tps_ok ? "Sutton-Graves TPS Wall Temp > 1850 C" : "Ascent Max-Q Wind-Shear Structural Limit");
            summary.status_detail = "FAIL: " + summary.benchmark_source_tag;
        } else {
            summary.validation_status = params.attach_custom_part ? "UNVALIDATED_CUSTOM" : "DEVELOPMENT";
            summary.benchmark_source_tag = params.rocket_saturn_v_preset
                                               ? "NASA Saturn V 3-Stage + Sutton-Graves TPS (DEVELOPMENT)"
                                               : "Phase 4: Tsiolkovsky Staging + Sutton-Graves TPS (DEVELOPMENT)";
            const double base_r = std::clamp((rr.orbit_capable ? 94.0 : 76.0) - peak_wind * 0.55 - params.mfg_tolerance_pct * 0.35, 10.0, 97.5);
            apply_monte_carlo_flight_success(params, summary, base_r, false, s_ref);
            summary.status_detail = rr.orbit_capable
                                        ? "LEO/TLI orbit-capable staging & TPS within radiative limit"
                                        : "Suborbital delta-v (< LEO target); TPS safe";
        }
        return;
    }

    if (params.family == VehicleFamily::Jet) {
        const double th_frac = std::clamp(static_cast<double>(params.jet_throttle_pct) / 100.0, 0.0, 1.05);
        double static_t_n = 24.0, max_temp = 95.0, max_m = 0.55;
        if (params.hardware_catalog_idx == 5) {
            static_t_n = 100.0; max_temp = 780.0; max_m = 1.65;
        } else if (params.hardware_catalog_idx == 4) {
            static_t_n = 45.0; max_temp = 750.0; max_m = 0.92;
        } else if (params.hardware_catalog_idx == 3) {
            static_t_n = 0.55; max_temp = 95.0; max_m = 0.20;
        } else if (params.hardware_catalog_idx != 2) {
            static_t_n = 16.0; max_temp = 95.0; max_m = 0.40;
        }
        const bool is_turbine = (params.hardware_catalog_idx == 4 || params.hardware_catalog_idx == 5);
        lab::CoupledJetParams jp;
        jp.mach = summary.mach;
        jp.altitude_m = alt_m;
        jp.oat_c = params.oat_c;
        jp.wing_area_m2 = s_ref;
        jp.sweep_deg = params.sweep_deg;
        jp.wing_tc_ratio = params.wing_tc_ratio;
        jp.cl_incomp = summary.cl;
        jp.intake_area_m2 = std::max(0.0004, static_cast<double>(params.intake_area_m2));
        jp.nozzle_area_ratio = std::clamp(static_cast<double>(params.nozzle_area_ratio), 0.7, 2.2);
        jp.throttle_frac = th_frac;
        jp.static_thrust_n = static_t_n;
        jp.max_egt_c = max_temp;
        jp.max_mach = max_m;
        jp.fuel_mass_kg = params.fuel_mass_kg;
        jp.fuel_flow_max_kg_min = is_turbine ? (params.hardware_catalog_idx == 5 ? 0.31 : 0.15) : 0.10;
        jp.total_mass_kg = summary.total_mass_kg;
        jp.mfg_tolerance_frac = mfg_tol;
        jp.cooling_grade = params.motor_cooling_grade;
        jp.is_turbine = is_turbine;
        jp.afterburner_on = params.jet_afterburner;
        jp.ramjet_mode = params.jet_ramjet;
        jp.skin_limit_c = 1100.0;
        const auto jr = lab::evaluate_coupled_jet_cycle(jp);
        if (!jr.valid) {
            summary.skin_temp_c = jr.skin_temp_c;
            summary.loaded_bus_voltage_v = summary.cutoff_voltage_v = 0.0;
            summary.hover_or_cruise_current_a = summary.hover_throttle_pct = 0.0;
            summary.motor_temp_c = summary.inlet_recovery_eta = summary.mach_cone_deg = 0.0;
            summary.thrust_to_weight = 0.0;
            summary.est_endurance_min = 0.0;
            summary.predicted_readiness_pct = 0.0;
            summary.validation_status = jr.skin_ok ? "INCONCLUSIVE" : "FAIL";
            summary.benchmark_source_tag = "Jet propulsion unavailable";
            summary.status_detail = !jr.skin_ok ? "FAIL: Skin temperature limit exceeded. Propulsion unavailable."
                : "INCONCLUSIVE: Check fuel and propulsion mode. Ramjet requires Mach 2 to 6 without afterburner.";
            return;
        }

        const double cos_sw = std::max(0.35, std::cos(std::abs(params.sweep_deg) * kPi / 180.0));
        const double m_sub = std::min(0.92, summary.mach * cos_sw);
        const double beta = std::sqrt(std::max(0.08, 1.0 - m_sub * m_sub));
        const double kt_denom = beta + (m_sub * m_sub / (1.0 + beta)) * std::abs(summary.cl) * 0.5;
        summary.cl = summary.cl / std::max(0.20, kt_denom);
        summary.inlet_recovery_eta = jr.inlet_recovery_eta;
        summary.mach_cone_deg = jr.mach_cone_half_angle_deg;
        summary.m_dd = jr.mach_dd;
        summary.cd_wave = jr.cd_wave;
        summary.cd = 0.020 + wet_cd_penalty + jr.spillage_cd + (summary.cl * summary.cl) / (kPi * ar * 0.82) + summary.cd_wave;
        summary.lift_n = q * s_ref * summary.cl;
        summary.drag_n = q * s_ref * summary.cd;
        summary.lift_to_drag = summary.cl / std::max(1e-6, summary.cd);
        summary.wing_flex_tip_m = std::clamp(0.004 * (summary.lift_n / std::max(1.0, weight_n)), 0.0, 0.05);

        const double jet_thrust_n = jr.nozzle_thrust_n;
        summary.thrust_to_weight = jet_thrust_n / weight_n;
        summary.hover_throttle_pct = std::clamp(params.jet_throttle_pct, 0.0f, 105.0f);
        summary.loaded_bus_voltage_v = is_turbine ? 7.4 : 22.8;
        summary.cutoff_voltage_v = is_turbine ? 6.4 : 19.2;
        summary.hover_or_cruise_current_a = is_turbine ? (4.5 + 8.0 * th_frac) : (18.0 + 68.0 * th_frac);
        summary.est_endurance_min = jr.fuel_endurance_min;
        summary.motor_temp_c = jr.egt_c;
        summary.skin_temp_c = jr.skin_temp_c;
        summary.structural_fos = (180.0 * tol_factor) / std::max(0.5, summary.lift_n * params.wingspan_m * 0.25);

        lab::FastenerHarnessParams fp;
        fp.screw_size_idx = params.screw_size_idx;
        fp.titanium_grade5 = params.titanium_screws;
        fp.joint_shear_load_n = std::max(jet_thrust_n, summary.lift_n * 0.5);
        fp.wire_awg = params.wire_awg;
        fp.continuous_current_a = summary.hover_or_cruise_current_a;
        const auto fr = lab::evaluate_fastener_and_harness_safety(fp);
        summarize_fasteners_and_harness(summary, fr);

        const bool wing_fail = (summary.lift_n / weight_n) > 8.0 || summary.structural_fos < 1.25;
        if (!jr.egt_ok || !jr.skin_ok || !jr.mach_ok || !jr.thrust_ok || wing_fail || !fr.bolt_ok || !fr.wire_ok || std::abs(params.alpha_deg) > 13.5f) {
            summary.validation_status = "FAIL";
            summary.predicted_readiness_pct = 0.0;
            summary.benchmark_source_tag = !jr.skin_ok ? "Adiabatic Skin T_aw > 1100 C (Inconel-X)"
                                                       : (!jr.egt_ok ? "Propulsor EGT/Choked-Intake Limit Breached"
                                                                     : (!jr.mach_ok ? "Propulsor Max Mach Envelope Breached"
                                                                                    : (!jr.thrust_ok ? "Net Jet Thrust < Total Drag (Wave+Spillage)"
                                                                                                     : (!fr.bolt_ok || !fr.wire_ok ? "ISO Fastener / AWG Harness Overloaded"
                                                                                                                                   : "Structural / Stall Envelope Breached"))));
            summary.status_detail = "FAIL: " + summary.benchmark_source_tag;
        } else {
            const double ready = std::clamp(88.0 + 4.0 * (jet_thrust_n / std::max(0.5, summary.drag_n)) - summary.cd_wave * 250.0 - peak_wind * 0.4 - params.mfg_tolerance_pct * 0.4, 25.0, 96.5);
            summary.predicted_readiness_pct = ready;
            if (params.attach_custom_part) {
                summary.validation_status = "UNVALIDATED_CUSTOM";
                summary.benchmark_source_tag = "Custom Airframe + Coupled Jet Cycle";
                summary.status_detail = "Coupled MIL-E-5008B inlet + nozzle + Korn wave drag active";
            } else {
                summary.validation_status = "DEVELOPMENT";
                summary.benchmark_source_tag = "Estimated jet cycle (DEVELOPMENT)";
                summary.status_detail = "Intake, wave drag and skin heating estimates. No measured match.";
            }
        }
        return;
    }

    if (params.family == VehicleFamily::Airliner) {
        const double cos_sw = std::max(0.45, std::cos(std::abs(params.sweep_deg) * kPi / 180.0));
        const double m_eff = summary.mach * cos_sw;
        const double beta = std::sqrt(std::max(0.12, 1.0 - m_eff * m_eff));
        summary.cl = std::clamp((summary.cl / beta) * 1.15, -0.35, 1.55);
        const double m_dd = 0.94 / cos_sw - params.wing_tc_ratio - std::abs(summary.cl) * 0.08;
        summary.m_dd = m_dd;
        const double cd_wave = (summary.mach > m_dd) ? 18.0 * std::pow(summary.mach - m_dd, 4.0) : 0.0;
        summary.cd_wave = cd_wave;
        summary.cd = 0.0155 + wet_cd_penalty + (summary.cl * summary.cl) / (kPi * ar * 0.85) + cd_wave;
        summary.lift_n = q * s_ref * summary.cl;
        summary.drag_n = q * s_ref * summary.cd;
        summary.lift_to_drag = summary.cl / std::max(1e-6, summary.cd);

        lab::AirlinerPressurizationParams ap;
        ap.altitude_m = alt_m;
        ap.mach = summary.mach;
        ap.fuselage_radius_m = 2.85;
        ap.skin_thickness_m = 0.0022;
        ap.cl_design = summary.cl;
        ap.cd_total = summary.cd;
        const auto apr = lab::evaluate_airliner_pressurization(ap);
        summary.cabin_delta_p_kpa = apr.cabin_delta_p_kpa;
        summary.hoop_fos = apr.hoop_fos;
        summary.structural_fos = std::min(apr.hoop_fos, (5600.0 * tol_factor) / std::max(1.0, summary.lift_n * params.wingspan_m * 0.14));

        const double max_thrust_n = std::clamp(static_cast<double>(params.jet_throttle_pct) / 100.0, 0.0, 1.05) * (weight_n * 0.34);
        summary.thrust_to_weight = max_thrust_n / weight_n;
        summary.hover_throttle_pct = std::clamp(params.jet_throttle_pct, 0.0f, 105.0f);
        summary.est_endurance_min = 380.0 * (summary.lift_to_drag / 18.5);
        summary.loaded_bus_voltage_v = 28.0;
        summary.cutoff_voltage_v = 22.0;
        summary.hover_or_cruise_current_a = 18.5;
        summary.motor_temp_c = 640.0 + summary.hover_throttle_pct * 1.4;

        lab::FastenerHarnessParams fp;
        fp.screw_size_idx = params.screw_size_idx;
        fp.titanium_grade5 = params.titanium_screws;
        fp.joint_shear_load_n = std::max(max_thrust_n, summary.lift_n * 0.25);
        fp.wire_awg = params.wire_awg;
        fp.continuous_current_a = summary.hover_or_cruise_current_a;
        const auto fr = lab::evaluate_fastener_and_harness_safety(fp);
        summarize_fasteners_and_harness(summary, fr);

        if (!apr.press_ok || summary.structural_fos < 1.25 || !fr.bolt_ok || !fr.wire_ok || summary.mach > 0.96 || std::abs(params.alpha_deg) > 13.0f) {
            summary.validation_status = "FAIL";
            summary.predicted_readiness_pct = 0.0;
            summary.benchmark_source_tag = !apr.press_ok ? "Cabin Pressurization Hoop FoS < 1.5x"
                                                         : (summary.mach > 0.96 ? "Transonic Drag Divergence / Overspeed" : "Airliner Structural / Joint Limit");
            summary.status_detail = "FAIL: " + summary.benchmark_source_tag;
        } else {
            summary.validation_status = params.attach_custom_part ? "UNVALIDATED_CUSTOM" : "DEVELOPMENT";
            summary.benchmark_source_tag = "NASA CRM Transonic + Cabin Hoop Stress (DEVELOPMENT)";
            summary.predicted_readiness_pct = std::clamp(88.0 + (summary.lift_to_drag - 14.0) * 0.8 - peak_wind * 0.35 - params.mfg_tolerance_pct * 0.35, 25.0, 96.2);
            summary.status_detail = "CRM supercritical aero + 58 kPa cabin hoop stress + turbofan active";
        }
        return;
    }

    if (params.family == VehicleFamily::HumanScale) {
        lab::HumanScaleParams hp;
        hp.mode = params.human_scale_mode;
        hp.pilot_mass_kg = std::max(40.0, static_cast<double>(params.pilot_mass_kg));
        hp.airframe_apparatus_mass_kg = std::max(12.0, static_cast<double>(params.frame_mass_kg));
        hp.energy_propulsion_mass_kg = std::max(0.5, static_cast<double>(params.battery_mass_kg) +
                                                         static_cast<double>(params.motor_mass_kg) * std::max(1, params.rotor_count));
        hp.brs_pack_mass_kg = std::max(4.0, static_cast<double>(params.payload_mass_kg));
        hp.rotor_count = std::clamp(params.rotor_count, 1, 32);
        hp.rotor_diameter_m = std::max(0.25, static_cast<double>(params.prop_diameter_m));
        hp.rotor_rpm = static_cast<double>(params.rotor_rpm);
        hp.wingspan_m = std::max(4.0, static_cast<double>(params.wingspan_m));
        hp.cruise_speed_m_s = std::max(2.0, static_cast<double>(params.airspeed_m_s));
        // Scale available actuator thrust realistically for human-scale multirotor (~2.1x nominal weight at 2250 RPM / 1.05m prop)
        const double scale_t_per_rotor = (0.018 * rho * kPi * std::pow(hp.rotor_diameter_m * 0.5, 2.0) *
                                          std::pow(std::max(80.0, hp.rotor_rpm * (2.0 * kPi / 60.0) * hp.rotor_diameter_m * 0.5), 2.0));
        hp.max_total_thrust_n = apply_project_thrust_limit(params,
            std::max(500.0, static_cast<double>(hp.rotor_count) * scale_t_per_rotor * tol_factor));
        hp.battery_voltage_v = static_cast<double>(std::max(6, params.battery_cells_s)) * 28.0; // HV eVTOL bus (~392-400V at 14S module)
        hp.battery_capacity_ah = std::max(1.0, static_cast<double>(params.battery_capacity_ah));
        hp.brs_canopy_area_m2 = std::max(10.0, static_cast<double>(params.brs_canopy_area_m2));
        hp.deploy_altitude_m = std::max(5.0, static_cast<double>(params.brs_deploy_alt_m));
        hp.deploy_speed_m_s = std::max(8.0, v);
        hp.seat_stroke_m = std::max(0.05, static_cast<double>(params.seat_stroke_m));
        hp.air_density_kg_m3 = rho;
        const auto hr = lab::evaluate_human_scale_flight(hp);

        summary.total_mass_kg = hr.total_mass_kg;
        summary.thrust_to_weight = hr.nominal_tw;
        summary.human_n1_tw = hr.n_minus_1_tw;
        summary.human_brs_sink_m_s = hr.brs_sink_speed_m_s;
        summary.human_seat_gz = hr.seat_impact_gz;
        summary.human_brs_ok = hr.brs_recovery_ok;
        summary.human_eiband_ok = hr.eiband_gz_ok;
        summary.human_n1_ok = hr.n_minus_1_ok;
        summary.hover_or_cruise_current_a = hr.bus_current_a;
        summary.loaded_bus_voltage_v = hp.battery_voltage_v - hr.bus_current_a * 0.04;
        summary.cutoff_voltage_v = hp.battery_voltage_v * 0.78;
        const bool can_hover = hp.mode == 0 && hr.nominal_tw >= 1.0;
        summary.est_endurance_min = can_hover ? hr.endurance_min : 0.0;
        summary.structural_fos = std::max(0.6, (18.0 * tol_factor) / std::max(1.0, hr.seat_impact_gz));
        summary.hover_throttle_pct = can_hover ? std::clamp(100.0 / (hr.nominal_tw * 1.15), 10.0, 100.0) : 0.0;
        summary.motor_temp_c = static_cast<double>(params.oat_c) + hr.hover_or_cruise_power_w * 0.0022;

        if (!hr.all_modeled_gates_ok) {
            summary.validation_status = "FAIL";
            summary.predicted_readiness_pct = 0.0;
            summary.monte_carlo_passed = 0;
            summary.benchmark_source_tag = !hr.human_power_feasible ? "Human Muscle Power Deficit (Bio-Hover Refused)"
                                           : (!hr.n_minus_1_ok ? "N-1 Rotor-Out Hover T/W < 1.08"
                                                               : (!hr.brs_recovery_ok ? "BRS Parachute Sink > 6.5 m/s or Alt Too Low"
                                                                                      : "Eiband Seat +Gz > 15G or T/W < 1.35"));
            summary.status_detail = "FAIL: " + summary.benchmark_source_tag;
            summary.monte_carlo_limiter = summary.benchmark_source_tag;
        } else {
            summary.validation_status = params.attach_custom_part ? "UNVALIDATED_CUSTOM" : "DEVELOPMENT";
            summary.benchmark_source_tag = "Phase 2: Pilot+Apparatus AUW + N-1 + Knacke BRS + Eiband 15G (DEVELOPMENT)";
            const double base_h = std::clamp(86.0 + (hr.n_minus_1_tw - 1.08) * 18.0 - (hr.brs_sink_speed_m_s - 4.0) * 1.8 - peak_wind * 0.4, 25.0, 96.5);
            apply_monte_carlo_flight_success(params, summary, base_h, false, 3.0);
            summary.status_detail = "Software checks only; zero crewed airworthiness without full-scale qualification";
        }
        return;
    }

    if (params.family == VehicleFamily::InsectFlapper) {
        const double morph_s = std::clamp(1.0 - 0.38 * (params.morph_tuck_pct / 100.0), 0.55, 1.0);
        const double r_wing = std::clamp(static_cast<double>(params.wingspan_m) * 0.5, 0.03, 0.30) * morph_s;
        const double chord_m = std::max(0.010, static_cast<double>(params.root_chord_m));
        lab::FlappingParams fp;
        fp.wing_radius_m = r_wing;
        fp.mean_chord_m = chord_m;
        fp.flap_freq_hz = std::clamp(static_cast<double>(params.flap_freq_hz), 4.0, 220.0);
        fp.stroke_amp_rad = std::clamp(static_cast<double>(params.stroke_amp_deg), 10.0, 95.0) * (kPi / 180.0);
        fp.vehicle_mass_kg = summary.total_mass_kg;
        fp.forward_airspeed_m_s = v;
        fp.rho_kg_m3 = rho;
        fp.mfg_tolerance_frac = mfg_tol;
        const auto fr = lab::evaluate_flapping_strip_bemt(fp);

        lab::FlexBeamParams fx;
        fx.span_m = r_wing;
        fx.section_mass_kg = std::max(0.001, params.frame_mass_kg * 0.30);
        fx.ei_nm2 = 0.045 * tol_factor;
        fx.gj_nm2 = 0.025 * tol_factor;
        fx.chord_m = chord_m;
        fx.peak_lift_n = fr.mean_lift_n * 0.5;
        fx.airspeed_m_s = std::max(v, 5.0);
        fx.rho_kg_m3 = rho;
        const auto fxr = lab::evaluate_compliant_flex_aeroelastic(fx);

        summary.rotor_tip_mach = fr.tip_mach;
        summary.strouhal = fr.strouhal;
        summary.theodorsen_ck = fr.theodorsen_mag;
        summary.wagner_phi = fr.wagner_phi;
        summary.flex_tip_deflection_mm = fxr.tip_deflection_mm;
        summary.first_bending_mode_hz = fxr.first_mode_hz;
        summary.fatigue_stress_ratio = fxr.fatigue_stress_ratio;
        summary.divergence_margin = fxr.divergence_margin;
        summary.lift_n = fr.mean_lift_n;
        summary.drag_n = fr.mean_drag_n;
        summary.thrust_to_weight = fr.hover_tw;
        summary.hover_throttle_pct = std::clamp(100.0 / std::max(0.1, summary.thrust_to_weight * 1.2), 10.0, 140.0);
        const double power_w = fr.aero_shaft_power_w / 0.58 + 0.55;
        summary.cutoff_voltage_v = static_cast<double>(std::clamp(params.battery_cells_s, 1, 6)) * 3.20;
        const double v_oc = static_cast<double>(std::clamp(params.battery_cells_s, 1, 6)) * 3.85;
        const double r_eff = std::max(0.015, static_cast<double>(params.battery_r0_ohm) * (1.0 + 1.5 * mfg_tol));
        const double disc_1s = v_oc * v_oc - 4.0 * r_eff * power_w;
        if (disc_1s >= 0.0) {
            summary.hover_or_cruise_current_a = (v_oc - std::sqrt(disc_1s)) / (2.0 * r_eff);
            summary.loaded_bus_voltage_v = v_oc - summary.hover_or_cruise_current_a * r_eff;
        } else {
            summary.hover_or_cruise_current_a = v_oc / (2.0 * r_eff);
            summary.loaded_bus_voltage_v = summary.cutoff_voltage_v - 0.5;
        }
        summary.est_endurance_min = (std::max(0.1, static_cast<double>(params.battery_capacity_ah)) * tol_factor /
                                     std::max(0.1, summary.hover_or_cruise_current_a)) * 60.0 * 0.85;
        summary.motor_temp_c = static_cast<double>(params.oat_c) + power_w * (params.motor_cooling_grade == 0 ? 7.5 : 3.8);
        summary.structural_fos = std::min(10.0, 1.0 / std::max(0.05, fxr.fatigue_stress_ratio));
        if (summary.rotor_tip_mach > 0.25 || summary.thrust_to_weight < 1.05 ||
            summary.loaded_bus_voltage_v < summary.cutoff_voltage_v || summary.motor_temp_c > 95.0 ||
            !fxr.structural_ok) {
            summary.est_endurance_min = 0.0;
            summary.validation_status = "FAIL";
            summary.predicted_readiness_pct = 0.0;
            summary.benchmark_source_tag = summary.rotor_tip_mach > 0.25
                                               ? "Incompressible Flapping Mach > 0.25"
                                               : (!fxr.structural_ok ? "Compliant Flex Fatigue / Divergence Limit" : "Insect MAV Insufficient Lift / 1S Sag");
            summary.status_detail = "FAIL: " + summary.benchmark_source_tag;
        } else {
            summary.validation_status = params.attach_custom_part ? "UNVALIDATED_CUSTOM" : "DEVELOPMENT";
            summary.benchmark_source_tag = params.attach_custom_part ? "Custom Flapping MAV (Physics+Elec Only)" : "DelFly Flex + FlapSim 30g + PigeonBot (DEVELOPMENT)";
            summary.predicted_readiness_pct = std::clamp(85.0 + (summary.thrust_to_weight - 1.05) * 7.0 - peak_wind * 4.0 - params.mfg_tolerance_pct * 0.35, 15.0, 96.0);
            summary.status_detail = "Strip-BEMT Polhamus LEV + Theodorsen C(k) + Wagner + Euler-Bernoulli flex active";
        }
        return;
    }

    if (params.family == VehicleFamily::MorphingWing) {
        lab::MorphingParams mp;
        mp.baseline_span_m = params.wingspan_m;
        mp.baseline_area_m2 = 0.5 * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        mp.wing_tuck_frac = params.morph_tuck_pct / 100.0;
        mp.wing_asym_diff = params.wing_asymmetry_diff;
        mp.tail_spread_frac = params.tail_spread_pct / 100.0;
        mp.tail_tilt_rad = params.tail_tilt_deg * (kPi / 180.0);
        mp.alpha_rad = alpha_rad;
        mp.airspeed_m_s = v;
        mp.rho_kg_m3 = rho;
        mp.vehicle_mass_kg = summary.total_mass_kg;
        const auto mr = lab::evaluate_morphing_stability(mp);

        lab::FlexBeamParams fx;
        fx.span_m = mr.effective_span_m * 0.5;
        fx.section_mass_kg = std::max(0.05, params.frame_mass_kg * 0.45);
        fx.ei_nm2 = 28.0 * tol_factor;
        fx.gj_nm2 = 16.0 * tol_factor;
        fx.thickness_m = 0.016;
        fx.chord_m = mac;
        fx.peak_lift_n = mr.lift_n * 0.5;
        fx.airspeed_m_s = v;
        fx.rho_kg_m3 = rho;
        const auto fxr = lab::evaluate_compliant_flex_aeroelastic(fx);

        summary.cl = mr.cl;
        summary.cd = mr.cd;
        summary.lift_n = mr.lift_n;
        summary.drag_n = mr.drag_n;
        summary.lift_to_drag = mr.cl / std::max(1e-6, mr.cd);
        summary.roll_moment_nm = mr.roll_moment_nm;
        summary.yaw_damping_cn = mr.yaw_damping_coeff;
        summary.flex_tip_deflection_mm = fxr.tip_deflection_mm;
        summary.first_bending_mode_hz = fxr.first_mode_hz;
        summary.fatigue_stress_ratio = fxr.fatigue_stress_ratio;
        summary.divergence_margin = fxr.divergence_margin;
        summary.thrust_to_weight = wing_thrust_n / weight_n;
        summary.hover_throttle_pct = 0.0;
        const double p_req = (mr.drag_n * v) / 0.68 + 18.0;
        const int cells = std::clamp(params.battery_cells_s, 1, 12);
        const double v_oc = static_cast<double>(cells) * 3.85;
        summary.cutoff_voltage_v = static_cast<double>(cells) * 3.20;
        const double r_eff = std::max(0.005, static_cast<double>(params.battery_r0_ohm) * (1.0 + 1.5 * mfg_tol));
        summary.hover_or_cruise_current_a = p_req / std::max(3.0, v_oc);
        summary.loaded_bus_voltage_v = std::max(2.0, v_oc - summary.hover_or_cruise_current_a * r_eff);
        summary.est_endurance_min = (std::max(0.2, static_cast<double>(params.battery_capacity_ah)) * tol_factor /
                                     std::max(0.2, summary.hover_or_cruise_current_a)) * 60.0 * 0.85;
        summary.motor_temp_c = static_cast<double>(params.oat_c) + 0.12 * p_req;
        summary.structural_fos = std::min(12.0, fxr.divergence_margin);
        if (!fxr.structural_ok || std::abs(params.alpha_deg) > 14.0f || summary.mach > 0.25 ||
            summary.loaded_bus_voltage_v < summary.cutoff_voltage_v) {
            summary.validation_status = "FAIL";
            summary.predicted_readiness_pct = 0.0;
            summary.benchmark_source_tag = !fxr.structural_ok ? "Morphing Torsional Divergence / Flex Limit" : "Morphing Envelope Breached";
            summary.status_detail = "FAIL: " + summary.benchmark_source_tag;
        } else {
            summary.validation_status = params.attach_custom_part ? "UNVALIDATED_CUSTOM" : "DEVELOPMENT";
            summary.benchmark_source_tag = params.attach_custom_part ? "Custom Morphing Wing (Physics+Elec Only)" : "PigeonBot II 81-State Morph + Euler-Bernoulli (DEVELOPMENT)";
            summary.predicted_readiness_pct = std::clamp(88.0 + summary.yaw_damping_cn * 40.0 - peak_wind * 0.6 - params.mfg_tolerance_pct * 0.35, 25.0, 96.5);
            summary.status_detail = "Morphing and flex screening. Static propulsion UNVERIFIED_ESTIMATE.";
            if (!(wing_thrust_n > 0.0)) {
                summary.validation_status = "UNAVAILABLE";
                summary.predicted_readiness_pct = 0.0;
                summary.status_detail = "Powered flight unavailable: missing or inactive wing propulsion.";
            }
        }
        return;
    }

    const double disk_area = (params.family == VehicleFamily::Multirotor)
                                 ? (std::clamp(params.rotor_count, 1, 32) * kPi * r_rot * r_rot)
                                 : (params.family == VehicleFamily::CargoUAV
                                        ? (6.0 * kPi * r_rot * r_rot)
                                        : (params.family == VehicleFamily::VTOL
                                               ? (4.0 * kPi * r_rot * r_rot)
                                               : (params.family == VehicleFamily::Tailsitter ? (2.0 * kPi * r_rot * r_rot) : (kPi * r_rot * r_rot))));
    const double pitch_scale = std::clamp(static_cast<double>(params.prop_pitch_deg) / 16.0, 0.5, 1.8) *
                               (params.has_custom_rotors()
                                    ? std::clamp(0.85 + 0.08 * params.installed_prop_blades(), 0.9, 1.35)
                                    : 1.0);
    // Helicopter lower-solidity single rotor operates near C_T ~ 0.0028 vs high-solidity drone props
    const double ct_coeff = (params.family == VehicleFamily::Helicopter) ? 0.0028 : 0.016;
    const double duct_gain = (params.attach_custom_part && params.active_part.sketch_kind == SketchShapeKind::RingDuct) ? 1.12 : 1.0;
    // Static screening is limited by user-declared project capacity when supplied.
    const bool missing_drive = params.family == VehicleFamily::Multirotor &&
                               !multirotor_drive_available(params, scene);
    const double max_rotor_thrust_n = missing_drive ? 0.0 : wing_prop ? wing_thrust_n :
        apply_project_thrust_limit(params, ct_coeff * rho * disk_area * v_tip * v_tip * pitch_scale * duct_gain * tol_factor);
    if (params.family == VehicleFamily::VTOL) summary.rotor_thrust_limit_n = max_rotor_thrust_n;
    // Wind + turbulence tilt drag increases required thrust vector magnitude sqrt(W^2 + F_wind_gust^2)
    const double f_wind_gust_n = 0.5 * rho * (0.28 + 0.08 * s_ref) * peak_wind * peak_wind;
    const double req_hover_thrust_n = std::hypot(weight_n, f_wind_gust_n);
    if (params.family == VehicleFamily::Multirotor && params.alt_prop_mode == 0 && !missing_drive) {
        lab::AltPropulsionParams rotor;
        rotor.toroidal_prop = params.toroidal_prop_enabled;
        rotor.rotor_count = params.rotor_count;
        rotor.prop_diameter_m = effective_prop_d;
        rotor.vehicle_mass_kg = summary.total_mass_kg;
        rotor.air_density_kg_m3 = rho;
        rotor.rotor_thrust_n = max_rotor_thrust_n;
        rotor.required_hover_thrust_n = req_hover_thrust_n;
        summary.ext_alt_prop = lab::evaluate_alternative_propulsion(rotor);
    }

    bool cargo_ok = true;
    bool creator_ok = true;
    if (params.family == VehicleFamily::CargoUAV) {
        lab::CargoSlungLoadParams cp;
        cp.carrier_mass_kg = std::max(0.4, summary.total_mass_kg - (params.payload_released ? 0.0 : static_cast<double>(params.cargo_mass_kg)));
        cp.cargo_mass_kg = std::max(0.0, static_cast<double>(params.cargo_mass_kg));
        cp.cable_length_m = std::max(0.15, static_cast<double>(params.cable_length_m));
        cp.airspeed_m_s = v;
        cp.rho_kg_m3 = rho;
        cp.max_thrust_n = max_rotor_thrust_n;
        cp.payload_released = params.payload_released;
        const auto cr = lab::evaluate_cargo_slung_load(cp);
        summary.pendulum_hz = cr.pendulum_freq_hz;
        summary.trail_angle_deg = cr.trail_angle_deg;
        summary.thrust_to_weight = cr.residual_tw;
        cargo_ok = cr.stable_ok;
    } else if (params.family == VehicleFamily::Tailsitter || params.family == VehicleFamily::FlyingWing) {
        lab::CreatorArchetypeParams ap;
        ap.mode = (params.family == VehicleFamily::Tailsitter) ? 0 : 1;
        ap.mass_kg = summary.total_mass_kg;
        ap.wing_area_m2 = s_ref;
        ap.wingspan_m = params.wingspan_m;
        ap.max_thrust_n = max_rotor_thrust_n;
        ap.airspeed_m_s = v;
        ap.transition_pitch_deg = params.transition_pitch_deg;
        ap.duct_area_ratio = params.duct_area_ratio;
        ap.sweep_deg = params.sweep_deg;
        ap.rho_kg_m3 = rho;
        const auto ar_res = lab::evaluate_creator_archetypes(ap);
        summary.propwash_slip_m_s = ar_res.propwash_slip_m_s;
        creator_ok = ar_res.authority_ok;
    }

    double seaplane_reserve_buoyancy = 2.5;
    bool seaplane_hump_ok = true;
    if (params.family == VehicleFamily::Seaplane) {
        lab::SeaplanePlaningParams sp;
        sp.total_mass_kg = summary.total_mass_kg;
        sp.float_beam_m = std::max(0.05, static_cast<double>(params.float_beam_m));
        sp.float_length_m = std::max(0.50, static_cast<double>(params.fuselage_length_m) * 0.95);
        sp.deadrise_deg = params.float_deadrise_deg;
        sp.water_chop_m = params.water_chop_m;
        sp.wing_area_m2 = s_ref;
        sp.wing_cl = summary.cl;
        sp.speed_m_s = v * 0.55;
        sp.air_rho_kg_m3 = rho;
        const auto sr = lab::evaluate_savitsky_seaplane(sp);
        seaplane_reserve_buoyancy = sr.buoyancy_reserve_ratio;
        summary.hump_resistance_n = sr.hump_resistance_n * (1.0 + 0.5 * mfg_tol);
        seaplane_hump_ok = sr.planing_or_buoyant_ok && (wing_thrust_n > 1.15 * summary.hump_resistance_n);
        summary.thrust_to_weight = wing_thrust_n / weight_n;
    } else if (params.family != VehicleFamily::CargoUAV) {
        summary.thrust_to_weight = wing_prop ? wing_thrust_n / weight_n : max_rotor_thrust_n / req_hover_thrust_n;
    }

    // Wire Aeroacoustics, RF Link/Stealth RCS, Helicopter VRS/Precession & Hydro Cavitation
    {
        lab::AeroacousticsParams ap;
        ap.rotor_count = (params.family == VehicleFamily::CargoUAV) ? 6 : std::clamp(params.rotor_count, 1, 32);
        ap.blade_count = std::max(2, params.installed_prop_blades());
        ap.rotor_rpm = params.rotor_rpm;
        ap.rotor_diameter_m = effective_prop_d;
        ap.total_thrust_n = max_rotor_thrust_n;
        ap.rho_kg_m3 = rho;
        ap.a_sound_m_s = a_sound;
        const auto acr = lab::evaluate_aeroacoustics(ap);
        summary.bpf_hz = acr.bpf_hz;
        summary.spl_dba = acr.total_spl_dba;
        summary.sonic_boom_psf = acr.sonic_boom_psf;

        lab::RfStealthParams rfp;
        rfp.distance_km = std::max(0.1, static_cast<double>(params.rf_distance_km));
        rfp.rain_mm_h = rain;
        rfp.sweep_deg = params.sweep_deg;
        rfp.stealth_shaping = params.stealth_shaping;
        const auto rfr = lab::evaluate_rf_and_rcs(rfp);
        summary.rf_margin_db = rfr.link_margin_db;
        summary.rcs_dbsm = rfr.rcs_dbsm;
    }
    if (params.family == VehicleFamily::Helicopter) {
        lab::HelicopterHighSpeedParams hp;
        hp.mass_kg = summary.total_mass_kg;
        hp.rotor_diameter_m = std::max(0.3, static_cast<double>(params.main_rotor_diameter_m));
        hp.rotor_rpm = params.rotor_rpm;
        hp.horizontal_speed_m_s = v;
        hp.vertical_speed_m_s = static_cast<double>(params.heli_descent_m_s);
        hp.rho_kg_m3 = rho;
        hp.a_sound_m_s = a_sound;
        const auto hhr = lab::evaluate_helicopter_highspeed(hp);
        summary.heli_mu = hhr.advance_ratio_mu;
        summary.heli_gyro_nm = hhr.gyro_precession_torque_nm;
        summary.heli_vrs = hhr.vrs_entered || !hhr.envelope_ok;
    } else {
        summary.heli_vrs = false;
    }
    if (params.family == VehicleFamily::Seaplane) {
        lab::HydroCavitationParams hcp;
        hcp.prop_diameter_m = std::max(0.05, static_cast<double>(params.prop_diameter_m) * 0.45);
        hcp.prop_rpm = params.rotor_rpm;
        hcp.water_temp_c = std::clamp(static_cast<double>(params.oat_c), 2.0, 40.0);
        const auto hcr = lab::evaluate_hydro_cavitation(hcp);
        summary.cavitation_sigma = hcr.cavitation_number;
    }
    summary.wing_flex_tip_m = std::clamp(0.008 * (summary.lift_n / std::max(1.0, weight_n)), 0.0, 0.06);
    summary.hover_throttle_pct = wing_prop ? 0.0 :
        std::clamp(100.0 / std::max(0.15, summary.thrust_to_weight * 1.45), 5.0, 140.0);

    const double eta_prop = 0.72 * std::max(0.70, tol_factor);
    const double power_req_w = wing_prop
                                   ? (((summary.drag_n + summary.hump_resistance_n * 0.25) * v) / 0.68 + 25.0)
                                   : ((req_hover_thrust_n * std::sqrt(req_hover_thrust_n / std::max(1e-4, 2.0 * rho * disk_area))) / eta_prop + 35.0);
    const int cells = std::clamp(params.battery_cells_s, 3, 14);
    const double v_nom = static_cast<double>(cells) * 3.85;
    summary.cutoff_voltage_v = static_cast<double>(cells) * 3.20;
    // A declared resistance changes the resistance estimate; other bench inputs cannot reduce its margin.
    const bool has_declared_r0 = params.use_bench_calibration &&
        std::isfinite(params.cal_measured_r0_ohm) && params.cal_measured_r0_ohm > 0.001f;
    const double base_r0 = has_declared_r0
                               ? static_cast<double>(params.cal_measured_r0_ohm)
                               : static_cast<double>(params.battery_r0_ohm);
    const double r0 = std::max(0.002, base_r0 * (1.0 + (has_declared_r0 ? 0.25 : 1.5) * mfg_tol));
    const double disc = v_nom * v_nom - 4.0 * r0 * power_req_w;
    if (disc >= 0.0) {
        summary.hover_or_cruise_current_a = (v_nom - std::sqrt(disc)) / (2.0 * r0);
        summary.loaded_bus_voltage_v = v_nom - summary.hover_or_cruise_current_a * r0;
    } else {
        summary.hover_or_cruise_current_a = v_nom / (2.0 * r0);
        summary.loaded_bus_voltage_v = summary.cutoff_voltage_v - 1.5;
    }
    if (!wing_prop && params.use_bench_calibration && params.cal_measured_hover_a > 0.1f) {
        summary.hover_or_cruise_current_a = static_cast<double>(params.cal_measured_hover_a);
        summary.loaded_bus_voltage_v = std::max(2.0, v_nom - summary.hover_or_cruise_current_a * r0);
    }
    const double cap_ah = std::max(0.5, static_cast<double>(params.battery_capacity_ah)) * tol_factor;
    summary.est_endurance_min = (cap_ah / std::max(0.5, summary.hover_or_cruise_current_a)) * 60.0 * 0.85;
    const double cool_scale = (params.motor_cooling_grade == 0) ? 0.55 : (params.motor_cooling_grade == 2 ? 0.22 : 0.35);
    summary.motor_temp_c = static_cast<double>(params.oat_c) + (summary.hover_or_cruise_current_a * summary.hover_or_cruise_current_a * r0 + 0.10 * power_req_w) * cool_scale;

    const double lever_m = (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::VTOL)
                               ? (static_cast<double>(params.wingspan_m) * 0.25)
                               : (params.family == VehicleFamily::Helicopter ? static_cast<double>(params.tail_boom_length_m) * 0.5 : static_cast<double>(params.arm_length_m));
    const double load_per_limb = (params.family == VehicleFamily::Multirotor) ? (req_hover_thrust_n / std::max(1, params.rotor_count)) : (req_hover_thrust_n * 0.5);
    const double root_moment_nm = std::max(0.2, load_per_limb * lever_m * 1.5);
    const double allowable_moment_nm = (params.family == VehicleFamily::CargoUAV) ? 45.0 : 26.0;
    // Manufacturing tolerance derates structural yield safety factor
    summary.structural_fos = (allowable_moment_nm * tol_factor) / root_moment_nm;
    if (cfd_fea && summary.cfd_fea_solved && std::isfinite(cfd_fea->structural_fos))
        summary.structural_fos = std::min(summary.structural_fos, cfd_fea->structural_fos);

    lab::FastenerHarnessParams fh;
    fh.screw_size_idx = params.screw_size_idx;
    fh.titanium_grade5 = params.titanium_screws;
    fh.joint_shear_load_n = std::max(weight_n * 1.6, req_hover_thrust_n);
    fh.wire_awg = params.wire_awg;
    fh.continuous_current_a = summary.hover_or_cruise_current_a;
    const auto fhr = lab::evaluate_fastener_and_harness_safety(fh);
    summarize_fasteners_and_harness(summary, fhr);

    // Euler-Bernoulli 1st bending natural mode & 1P/BPF rotor harmonic excitation check
    {
        lab::ModalResonanceParams mp_res;
        mp_res.cantilever_length_m = std::max(0.03, lever_m);
        mp_res.tip_mass_kg = (params.family == VehicleFamily::Multirotor || params.family == VehicleFamily::VTOL)
                                 ? static_cast<double>(params.motor_mass_kg)
                                 : std::max(0.02, params.frame_mass_kg * 0.08);
        mp_res.rotor_rpm = static_cast<double>(params.rotor_rpm);
        mp_res.prop_blades = std::max(2, params.installed_prop_blades());
        const auto mres = lab::evaluate_modal_resonance(mp_res);
        summary.modal_f1_hz = mres.first_bending_hz;
        summary.rotor_1p_hz = mres.excitation_1p_hz;
        summary.resonance_safe = mres.resonance_safe;
    }

    // Finite-difference +/-2% global parameter sensitivity (which uncertainties dominate endurance)
    {
        const double p_nom = std::max(1.0, power_req_w);
        const double i_nom = std::max(0.2, summary.hover_or_cruise_current_a);
        const double dv_nom = std::max(0.5, summary.loaded_bus_voltage_v);
        summary.sens_prop_pct = std::clamp(2.0 * (p_nom / std::max(1.0, p_nom - 35.0)), 0.5, 18.0);
        summary.sens_batt_r0_pct = std::clamp((i_nom * i_nom * (0.02 * r0)) / std::max(1.0, dv_nom * i_nom) * 100.0 + 0.3, 0.1, 15.0);
        summary.sens_mass_pct = (params.family == VehicleFamily::FixedWing) ? 2.1 : 3.0; // Momentum P ~ W^(3/2) -> +2% m = +3% P
        summary.sens_wind_pct = std::clamp((f_wind_gust_n / std::max(1.0, req_hover_thrust_n)) * 8.5, 0.1, 25.0);
    }

    const bool battery_overload_fail = (summary.loaded_bus_voltage_v < summary.cutoff_voltage_v) || (summary.motor_temp_c > 95.0);
    const bool tip_mach_fail = (params.family != VehicleFamily::FixedWing &&
                                params.family != VehicleFamily::Seaplane && params.family != VehicleFamily::FlyingWing && summary.rotor_tip_mach > 0.70);
    const bool tw_fail = !missing_drive && (params.family != VehicleFamily::FixedWing &&
                          params.family != VehicleFamily::Seaplane && params.family != VehicleFamily::FlyingWing && summary.thrust_to_weight < 1.05);
    const bool seaplane_fail = (params.family == VehicleFamily::Seaplane) && (!seaplane_hump_ok || seaplane_reserve_buoyancy < 1.80);
    const bool wing_load_fail = ((params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::Seaplane || params.family == VehicleFamily::FlyingWing) && (summary.lift_n / weight_n) > 3.8);
    const bool structural_fail = summary.structural_fos < 1.25;

    if (!summary.clearance_ok) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Tip-clearance envelope breached";
        summary.validation_status = "FAIL";
        summary.status_detail = "FAIL: Rotor tip clearance < 20 mm physical minimum";
    } else if (!cargo_ok || !creator_ok || !fhr.bolt_ok || !fhr.wire_ok || summary.heli_vrs) {
        summary.predicted_readiness_pct = 0.0;
        summary.validation_status = "FAIL";
        if (summary.heli_vrs) {
            summary.benchmark_source_tag = "Helicopter Vortex Ring State / Advancing Tip / Stall Limit";
            summary.status_detail = "FAIL: Helicopter VRS / retreating blade stall / M_adv > 0.90 envelope breached";
        } else if (!fhr.bolt_ok || !fhr.wire_ok) {
            summary.benchmark_source_tag = "ISO 4762 Fastener Shear / AWG Harness Ampacity Limit";
            summary.status_detail = !fhr.bolt_ok ? "FAIL: Joint bolt shear FoS < 2.0 (increase M3..M6 or Ti)"
                                                 : "FAIL: AWG wire ampacity/sag limit exceeded";
        } else if (!cargo_ok) {
            summary.benchmark_source_tag = "Cargo Slung-Load Blowback / T/W Limit";
            summary.status_detail = "FAIL: Cargo tether trail > 38 deg or residual T/W < 1.15";
        } else {
            summary.benchmark_source_tag = (params.family == VehicleFamily::FlyingWing) ? "Flying-Wing Static Margin Limit" : "Tailsitter Transition Authority Limit";
            summary.status_detail = (params.family == VehicleFamily::FlyingWing)
                                        ? "FAIL: Swept flying wing pitch margin < 2.5% (sweep < 12 deg)"
                                        : "FAIL: Tailsitter propwash slipstream / transition lift insufficient";
        }
    } else if (seaplane_fail) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Seaplane Savitsky / Buoyancy Gate";
        summary.validation_status = "FAIL";
        summary.status_detail = (seaplane_reserve_buoyancy < 1.80)
                                    ? "FAIL: Insufficient float buoyancy reserve (< 1.8x weight)"
                                    : "FAIL: Stuck behind seaplane water hump drag (thrust < 1.15x R_hump)";
    } else if (battery_overload_fail) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Thevenin 2-RC battery overload / thermal limit";
        summary.validation_status = "FAIL";
        summary.status_detail = (summary.loaded_bus_voltage_v < summary.cutoff_voltage_v)
                                    ? "FAIL: Battery overload sag dropped bus below cutoff voltage"
                                    : "FAIL: Overheated propulsion pack/winding (> 95 C)";
    } else if (tip_mach_fail) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Compressibility tip-Mach envelope (> 0.70)";
        summary.validation_status = "FAIL";
        summary.status_detail = "FAIL: Rotor blade tip speed exceeded Mach 0.70 (transonic shock)";
    } else if (tw_fail) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Thrust-to-weight insufficient (< 1.05)";
        summary.validation_status = "FAIL";
        summary.status_detail = "FAIL: Overweight / insufficient RPM (T/W < 1.05 — cannot hover)";
    } else if (structural_fail || wing_load_fail) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Euler-Bernoulli structural / load limit";
        summary.validation_status = "FAIL";
        summary.status_detail = "FAIL: Structural arm/wing load safety factor < 1.25x or g-load > 3.8g";
    } else if (std::abs(params.alpha_deg) > 14.0f || summary.mach > 0.30) {
        summary.predicted_readiness_pct = 0.0;
        summary.benchmark_source_tag = "Outside attached-flow / Mach <= 0.30 envelope";
        summary.validation_status = "OUT_OF_ENVELOPE";
        summary.status_detail = "OUT_OF_ENVELOPE: Stall |alpha| > 14 deg or Mach > 0.30 (unvalidated model domain)";
    } else {
        const double aero_margin = (params.family == VehicleFamily::Multirotor)
                                       ? std::clamp((summary.min_tip_clearance_m - 0.020) * 600.0 + 78.0 + std::min(12.0, (summary.thrust_to_weight - 1.1) * 8.0), 55.0, 97.5)
                                       : std::clamp(68.0 + (summary.lift_n / weight_n) * 14.0 + summary.lift_to_drag * 0.65, 45.0, 96.5);
        const double cog_mag = std::sqrt(summary.center_of_mass_m[0] * summary.center_of_mass_m[0] +
                                         summary.center_of_mass_m[1] * summary.center_of_mass_m[1]);
        const double base_stab = std::clamp(aero_margin - cog_mag * 25.0 - rain * 0.15 - peak_wind * 0.45 - params.mfg_tolerance_pct * 0.35, 10.0, 98.0);
        if (summary.bench_calibrated) {
            summary.benchmark_source_tag = "User Bench Measurements Active (No matched whole-flight receipt)";
            summary.validation_status = "DEVELOPMENT";
            summary.status_detail = "User bench overrides active; run Twin Comparison against frozen source";
        } else if (params.attach_custom_part || !params.inserted_parts.empty()) {
            summary.benchmark_source_tag = "Brand-New Custom Design (Physics+Elec+200 MC)";
            summary.validation_status = "UNVALIDATED_CUSTOM";
            summary.status_detail = "Physics+Elec+Wind+MfgTol+Mates checked (No physical lab bench receipt yet)";
        } else {
            if (params.family == VehicleFamily::Multirotor) {
                summary.benchmark_source_tag = "Preloaded Asset: UIUC+SIT+QDrone+M100 (DEVELOPMENT)";
            } else if (params.family == VehicleFamily::FixedWing) {
                summary.benchmark_source_tag = "Preloaded Asset: Airfoil360 Tunnel+Prandtl (DEVELOPMENT)";
            } else if (params.family == VehicleFamily::Helicopter) {
                summary.benchmark_source_tag = "Preloaded Asset: NASA Caradonna-Tung BEMT (DEVELOPMENT)";
            } else if (params.family == VehicleFamily::Seaplane) {
                summary.benchmark_source_tag = "Preloaded Asset: Savitsky 1964 + Airfoil360 (DEVELOPMENT)";
            } else if (params.family == VehicleFamily::CargoUAV) {
                summary.benchmark_source_tag = "Cargo Slung-Load Pendulum + Hex (DEVELOPMENT)";
            } else if (params.family == VehicleFamily::Tailsitter) {
                summary.benchmark_source_tag = "dRehmFlight Propwash + Tailsitter Transition (DEVELOPMENT)";
            } else if (params.family == VehicleFamily::FlyingWing) {
                summary.benchmark_source_tag = "Swept Reflex Wing Static-Margin Model (DEVELOPMENT)";
            } else {
                summary.benchmark_source_tag = "Preloaded Asset: PX4 VTOL 2572d282+Quadplane (DEVELOPMENT)";
            }
            summary.validation_status = "DEVELOPMENT";
            summary.status_detail = "Preloaded asset + Wind/Gust + Mfg Tolerance physics active";
        }
        const bool check_tip = (params.family != VehicleFamily::FixedWing && params.family != VehicleFamily::Seaplane &&
                                params.family != VehicleFamily::FlyingWing);
        if (missing_drive || (wing_prop && !(wing_thrust_n > 0.0))) {
            summary.validation_status = "UNAVAILABLE";
            summary.predicted_readiness_pct = 0.0;
            summary.status_detail = missing_drive ? "Powered flight unavailable: incomplete multirotor drive." :
                                                   "Powered flight unavailable: missing or inactive wing propulsion.";
        } else {
            apply_monte_carlo_flight_success(params, summary, base_stab, check_tip, s_ref);
        }
    }
    // Keep the required power and throttle for diagnosis. A rejected hover
    // operating point cannot support an endurance estimate.
    if (!wing_prop && (missing_drive || summary.validation_status == "FAIL" ||
                       summary.validation_status == "OUT_OF_ENVELOPE")) {
        summary.est_endurance_min = 0.0;
    }
    if (summary.validation_status == "FAIL") {
        summary.monte_carlo_passed = 0;
        summary.monte_carlo_limiter = summary.benchmark_source_tag;
    }
}

namespace {
std::uint32_t crc32_update(std::uint32_t crc, const std::uint8_t *buf, std::size_t len) {
    crc ^= 0xffffffffu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= buf[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
    }
    return crc ^ 0xffffffffu;
}

void append_be32(std::vector<std::uint8_t> &dst, std::uint32_t v) {
    dst.push_back(static_cast<std::uint8_t>((v >> 24) & 0xff));
    dst.push_back(static_cast<std::uint8_t>((v >> 16) & 0xff));
    dst.push_back(static_cast<std::uint8_t>((v >> 8) & 0xff));
    dst.push_back(static_cast<std::uint8_t>(v & 0xff));
}

void append_png_chunk(std::vector<std::uint8_t> &out, const char type[4], const std::vector<std::uint8_t> &payload) {
    append_be32(out, static_cast<std::uint32_t>(payload.size()));
    const std::size_t type_pos = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), payload.begin(), payload.end());
    const std::uint32_t crc = crc32_update(0, out.data() + type_pos, 4 + payload.size());
    append_be32(out, crc);
}
} // namespace

std::uint64_t compute_design_revision_hash(const AircraftDesignParams &params) {
    std::uint64_t h = 14695981039346656037ULL;
    auto mix_u64 = [&](std::uint64_t v) {
        h ^= v;
        h *= 1099511628211ULL;
    };
    auto mix_f = [&](float v) {
        std::uint32_t bits = 0;
        static_assert(sizeof(bits) == sizeof(v));
        std::memcpy(&bits, &v, sizeof(bits));
        mix_u64(bits);
    };
    auto mix_str = [&](const std::string &s) {
        mix_u64(s.size());
        for (unsigned char c : s) mix_u64(c);
    };

    mix_u64(static_cast<std::uint64_t>(params.family));
    mix_u64(static_cast<std::uint64_t>(params.rotor_count));
    mix_u64(static_cast<std::uint64_t>(params.hardware_catalog_idx));
    mix_u64(static_cast<std::uint64_t>(params.battery_cells_s));
    mix_u64(static_cast<std::uint64_t>(params.screw_size_idx));
    mix_u64(params.titanium_screws ? 1ULL : 0ULL);
    mix_u64(params.attach_custom_part ? 1ULL : 0ULL);
    mix_f(params.arm_length_m);
    mix_f(params.frame_width_m);
    mix_f(params.hub_height_m);
    mix_f(params.prop_diameter_m);
    mix_f(params.prop_pitch_deg);
    mix_u64(static_cast<std::uint64_t>(params.prop_blades));
    mix_f(params.vtol_tilt_deg);
    mix_f(params.wingspan_m);
    mix_f(params.root_chord_m);
    mix_f(params.tip_chord_m);
    mix_f(params.sweep_deg);
    mix_f(params.dihedral_deg);
    mix_f(params.twist_tip_deg);
    mix_f(params.fuselage_length_m);
    mix_f(params.fuselage_radius_m);
    mix_f(params.main_rotor_diameter_m);
    mix_f(params.tail_boom_length_m);
    mix_f(params.frame_mass_kg);
    mix_f(params.motor_mass_kg);
    mix_f(params.battery_mass_kg);
    mix_f(params.payload_mass_kg);
    mix_f(params.battery_capacity_ah);
    mix_f(params.battery_r0_ohm);
    mix_f(params.alpha_deg);
    mix_f(params.airspeed_m_s);
    mix_f(params.altitude_asl_m);
    mix_f(params.oat_c);
    mix_f(params.rain_mm_h);
    mix_f(params.wind_x_m_s);
    mix_f(params.wind_y_m_s);
    mix_f(params.turbulence_pct);
    mix_f(params.rotor_rpm);
    mix_f(params.mfg_tolerance_pct);
    mix_u64(static_cast<std::uint64_t>(params.wire_awg));
    if (params.family == VehicleFamily::RocketSpacecraft) {
        mix_u64(params.rocket_saturn_v_preset);
        mix_f(params.rocket_stage1_prop_kg);
        mix_f(params.rocket_stage2_prop_kg);
        mix_f(params.rocket_isp1_s);
        mix_f(params.rocket_thrust_kn);
        mix_f(params.rocket_nose_radius_m);
        mix_f(params.reentry_speed_km_s);
        mix_f(params.reentry_alt_km);
    }
    mix_f(params.wing_tc_ratio);
    mix_f(params.fuel_mass_kg);
    mix_f(params.cargo_mass_kg);
    mix_f(params.pilot_mass_kg);
    mix_str(params.airfoil_code);
    mix_str(params.active_propulsion_part_id);
    mix_str(params.active_battery_part_id);
    if (params.attach_custom_part || params.family == VehicleFamily::CustomPart) {
        mix_str(params.active_part.part_name);
        mix_str(params.active_part.material_name);
        mix_u64(static_cast<std::uint64_t>(params.active_part.sketch_kind));
        mix_u64(params.active_part.freeform_mode ? 1ULL : 0ULL);
        mix_f(params.active_part.width_m);
        mix_f(params.active_part.length_m);
        mix_f(params.active_part.thickness_m);
        mix_f(params.active_part.hole_radius_m);
        mix_f(params.active_part.density_kg_m3);
        mix_u64(params.active_part.revolve_360);
        mix_u64(params.active_part.circular_pattern_count);
        if (params.active_part.freeform_mode) {
            mix_str(serialize_freeform_part_json(params.active_part));
            for (const auto &feature : params.active_part.freeform_features) {
                mix_u64(feature.target_indices.size());
                for (int id : feature.target_indices) mix_u64(id);
            }
        }
    }
    mix_u64(params.inserted_parts.size());
    for (const auto &ip : params.inserted_parts) {
        mix_str(ip.instance_id);
        mix_str(ip.catalog_id);
        mix_str(ip.part_def_id);
        mix_str(ip.parent_instance_id);
        mix_str(ip.attached_body_id);
        mix_f(static_cast<float>(ip.mass_kg));
        mix_f(ip.pos_m[0]); mix_f(ip.pos_m[1]); mix_f(ip.pos_m[2]);
        mix_f(ip.rot_deg[0]); mix_f(ip.rot_deg[1]); mix_f(ip.rot_deg[2]);
        if (ip.has_orientation_quat) {
            for (double qc : ip.orientation_wxyz) mix_f(static_cast<float>(qc));
        }
    }
    mix_u64(params.mate_bodies.size());
    for (const auto &mb : params.mate_bodies) {
        mix_str(mb.id);
        mix_f(static_cast<float>(mb.mass_kg));
    }
    mix_u64(params.mechanical_mates.size());
    for (const auto &mm : params.mechanical_mates) {
        mix_str(mm.id);
        mix_u64(static_cast<std::uint64_t>(mm.kind));
        mix_str(mm.parent_body);
        mix_str(mm.child_body);
        mix_f(static_cast<float>(mm.drive_value));
    }
    mix_str(params.structural_material_id);
    mix_f(static_cast<float>(params.structural_youngs_modulus_pa * 1e-9));
    mix_f(static_cast<float>(params.structural_yield_mpa));
    mix_u64(static_cast<std::uint64_t>(params.viscous_cfd_closure));
    mix_u64(static_cast<std::uint64_t>(params.viscous_cfd_res));
    mix_u64(static_cast<std::uint64_t>(params.nonlinear_fea_mode));
    mix_f(params.fea_load_factor_g);
    mix_u64(params.composite_plies.size());
    for (const auto &pl : params.composite_plies) {
        mix_str(pl.material);
        mix_f(static_cast<float>(pl.angle_deg));
        mix_f(static_cast<float>(pl.thickness_mm));
    }
    for (int id : params.fea_fixed_face_ids) mix_u64(static_cast<std::uint64_t>(id) + 1000001ULL);
    for (int id : params.fea_loaded_face_ids) mix_u64(static_cast<std::uint64_t>(id) + 2000001ULL);
    for (int id : params.cfd_inlet_face_ids) mix_u64(static_cast<std::uint64_t>(id) + 3000001ULL);
    for (int id : params.cfd_outlet_face_ids) mix_u64(static_cast<std::uint64_t>(id) + 4000001ULL);
    mix_u64(static_cast<std::uint64_t>(params.ctrl_output_node_id));
    mix_u64(params.ctrl_nodes.size());
    for (const auto &cn : params.ctrl_nodes) {
        mix_u64(static_cast<std::uint64_t>(cn.id));
        mix_str(cn.block_id);
        mix_str(cn.kind);
        mix_f(static_cast<float>(cn.p0));
        mix_f(static_cast<float>(cn.p1));
        mix_f(static_cast<float>(cn.p2));
        mix_u64(static_cast<std::uint64_t>(cn.in0 + 10));
        mix_u64(static_cast<std::uint64_t>(cn.in1 + 10));
        mix_u64(static_cast<std::uint64_t>(cn.in2 + 10));
        mix_u64(static_cast<std::uint64_t>(cn.in3 + 10));
    }
    return (h & ((1ULL << 52) - 1ULL)) | (1ULL << 51);
}

bool write_png_rgba(const std::string &path, int width, int height, const std::vector<std::uint8_t> &rgba_bottom_up) {
    if (width <= 0 || height <= 0 || rgba_bottom_up.size() < static_cast<std::size_t>(width) * height * 4) {
        return false;
    }
    std::vector<std::uint8_t> raw;
    raw.reserve(static_cast<std::size_t>(height) * (1 + width * 4));
    for (int y = height - 1; y >= 0; --y) {
        raw.push_back(0); // filter None
        const std::uint8_t *row = rgba_bottom_up.data() + static_cast<std::size_t>(y) * width * 4;
        raw.insert(raw.end(), row, row + width * 4);
    }

    // Zlib header (CM=8, CINFO=7, FCHECK) + stored uncompressed deflate blocks + Adler32
    std::vector<std::uint8_t> zlib;
    zlib.push_back(0x78);
    zlib.push_back(0x01);
    std::size_t pos = 0;
    while (pos < raw.size()) {
        const std::size_t chunk = std::min<std::size_t>(65535, raw.size() - pos);
        const bool last = (pos + chunk == raw.size());
        zlib.push_back(last ? 0x01 : 0x00);
        const auto len = static_cast<std::uint16_t>(chunk);
        const auto nlen = static_cast<std::uint16_t>(~len);
        zlib.push_back(static_cast<std::uint8_t>(len & 0xff));
        zlib.push_back(static_cast<std::uint8_t>((len >> 8) & 0xff));
        zlib.push_back(static_cast<std::uint8_t>(nlen & 0xff));
        zlib.push_back(static_cast<std::uint8_t>((nlen >> 8) & 0xff));
        zlib.insert(zlib.end(), raw.begin() + pos, raw.begin() + pos + chunk);
        pos += chunk;
    }
    std::uint32_t s1 = 1, s2 = 0;
    for (std::uint8_t byte : raw) {
        s1 = (s1 + byte) % 65521u;
        s2 = (s2 + s1) % 65521u;
    }
    append_be32(zlib, (s2 << 16) | s1);

    std::vector<std::uint8_t> png = {137, 80, 78, 71, 13, 10, 26, 10};
    std::vector<std::uint8_t> ihdr;
    append_be32(ihdr, static_cast<std::uint32_t>(width));
    append_be32(ihdr, static_cast<std::uint32_t>(height));
    ihdr.push_back(8); // bit depth
    ihdr.push_back(6); // RGBA
    ihdr.push_back(0);
    ihdr.push_back(0);
    ihdr.push_back(0);
    append_png_chunk(png, "IHDR", ihdr);
    append_png_chunk(png, "IDAT", zlib);
    append_png_chunk(png, "IEND", {});

    const std::filesystem::path fs_png = lab::to_fs_path(
        std::filesystem::path(std::u8string(reinterpret_cast<const char8_t *>(path.data()), path.size())));
    std::ofstream ofs(fs_png, std::ios::binary);
    if (!ofs) return false;
    ofs.write(reinterpret_cast<const char *>(png.data()), static_cast<std::streamsize>(png.size()));
    return static_cast<bool>(ofs);
}

bool export_vehicle_blueprint_svg(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                  const LiveEvidenceSummary &summary, const std::string &svg_path) {
    if (scene.vertices.empty()) return false;
    const auto xml_text = [](const std::string &value) {
        std::string escaped;
        for (const char ch : value) {
            switch (ch) {
            case '&': escaped += "&amp;"; break;
            case '<': escaped += "&lt;"; break;
            case '>': escaped += "&gt;"; break;
            default: escaped += static_cast<unsigned char>(ch) < 0x20 ? ' ' : ch;
            }
        }
        return escaped;
    };
    std::array<float, 3> bmin{1e9f, 1e9f, 1e9f}, bmax{-1e9f, -1e9f, -1e9f};
    for (const auto &v : scene.vertices) {
        bmin[0] = std::min(bmin[0], v.px); bmax[0] = std::max(bmax[0], v.px);
        bmin[1] = std::min(bmin[1], v.py); bmax[1] = std::max(bmax[1], v.py);
        bmin[2] = std::min(bmin[2], v.pz); bmax[2] = std::max(bmax[2], v.pz);
    }
    const float dx = bmax[0] - bmin[0];
    const float dy = bmax[1] - bmin[1];
    const float dz = bmax[2] - bmin[2];
    const float span_max = std::max({dx, dy, dz});
    if (!std::isfinite(span_max) || span_max <= 0.0f) return false;
    const float scale = 240.0f / span_max;

    const std::filesystem::path fs_svg = lab::to_fs_path(
        std::filesystem::path(std::u8string(reinterpret_cast<const char8_t *>(svg_path.data()), svg_path.size())));
    std::ofstream out(fs_svg, std::ios::out | std::ios::trunc);
    if (!out) return false;
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1200\" height=\"840\" viewBox=\"0 0 1200 840\">\n"
        << "  <rect width=\"1200\" height=\"840\" fill=\"#f8fafc\"/>\n"
        << "  <rect x=\"18\" y=\"18\" width=\"1164\" height=\"804\" fill=\"none\" stroke=\"#1e293b\" stroke-width=\"2.5\"/>\n"
        << "  <line x1=\"600\" y1=\"18\" x2=\"600\" y2=\"640\" stroke=\"#cbd5e1\" stroke-dasharray=\"6,4\"/>\n"
        << "  <line x1=\"18\" y1=\"340\" x2=\"1182\" y2=\"340\" stroke=\"#cbd5e1\" stroke-dasharray=\"6,4\"/>\n";

    auto emit_view = [&](const char *title, float cx, float cy, int axis_u, int axis_v) {
        out << "  <text x=\"" << (cx - 170) << "\" y=\"" << (cy - 135)
            << "\" font-family=\"monospace\" font-size=\"13\" font-weight=\"bold\" fill=\"#0f172a\">" << title << "</text>\n";
        const std::size_t stride = std::max<std::size_t>(1, scene.cad_edges.size() / 4000);
        for (std::size_t i = 0; i + 1 < scene.cad_edges.size(); i += 2 * stride) {
            const auto &a = scene.cad_edges[i];
            const auto &b = scene.cad_edges[i + 1];
            const float au = (axis_u == 0 ? a.px : (axis_u == 1 ? a.py : a.pz)) - 0.5f * (bmin[axis_u] + bmax[axis_u]);
            const float av = (axis_v == 0 ? a.px : (axis_v == 1 ? a.py : a.pz)) - 0.5f * (bmin[axis_v] + bmax[axis_v]);
            const float bu = (axis_u == 0 ? b.px : (axis_u == 1 ? b.py : b.pz)) - 0.5f * (bmin[axis_u] + bmax[axis_u]);
            const float bv = (axis_v == 0 ? b.px : (axis_v == 1 ? b.py : b.pz)) - 0.5f * (bmin[axis_v] + bmax[axis_v]);
            out << "  <line x1=\"" << (cx + au * scale) << "\" y1=\"" << (cy - av * scale)
                << "\" x2=\"" << (cx + bu * scale) << "\" y2=\"" << (cy - bv * scale)
                << "\" stroke=\"#1e3a8a\" stroke-width=\"1.0\"/>\n";
        }
        // CoG symbol
        const float cu = static_cast<float>(summary.center_of_mass_m[axis_u]) - 0.5f * (bmin[axis_u] + bmax[axis_u]);
        const float cv = static_cast<float>(summary.center_of_mass_m[axis_v]) - 0.5f * (bmin[axis_v] + bmax[axis_v]);
        const float px = cx + cu * scale, py = cy - cv * scale;
        out << "  <circle cx=\"" << px << "\" cy=\"" << py << "\" r=\"6\" fill=\"none\" stroke=\"#dc2626\" stroke-width=\"1.5\"/>\n"
            << "  <line x1=\"" << (px - 10) << "\" y1=\"" << py << "\" x2=\"" << (px + 10) << "\" y2=\"" << py << "\" stroke=\"#dc2626\"/>\n"
            << "  <line x1=\"" << px << "\" y1=\"" << (py - 10) << "\" x2=\"" << px << "\" y2=\"" << (py + 10) << "\" stroke=\"#dc2626\"/>\n";
    };

    emit_view("TOP VIEW (XY PLANFORM)", 310.0f, 185.0f, 1, 0);
    emit_view("FRONT VIEW (YZ SPAN/DIHEDRAL)", 890.0f, 185.0f, 1, 2);
    emit_view("RIGHT SIDE VIEW (XZ PROFILE)", 310.0f, 495.0f, 0, 2);

    // This path projects display edges. No B-rep section or tolerances are available.
    out << "  <text x=\"630\" y=\"370\" font-family=\"monospace\" font-size=\"14\" font-weight=\"bold\" fill=\"#0f172a\">DISPLAY MESH  /  DEVELOPMENT PREVIEW</text>\n"
        << "  <text x=\"630\" y=\"398\" font-family=\"monospace\" font-size=\"12\" fill=\"#92400e\">SECTION A-A unavailable here. No hidden-line removal or GD&amp;T.</text>\n"
        << "  <text x=\"630\" y=\"422\" font-family=\"monospace\" font-size=\"12\" fill=\"#334155\">Bounds follow the displayed pose and level of detail.</text>\n"
        << "  <text x=\"630\" y=\"452\" font-family=\"monospace\" font-size=\"12\" fill=\"#334155\">Overall L x W x H: "
        << (dx * 1000.0f) << " x " << (dy * 1000.0f) << " x " << (dz * 1000.0f) << " mm";
    if (std::isfinite(summary.bolt_torque_nm)) out << " | Fastener T=" << summary.bolt_torque_nm << " Nm";
    out << "</text>\n"
        << "  <text x=\"630\" y=\"474\" font-family=\"monospace\" font-size=\"12\" fill=\"#334155\">CoG (mm): ("
        << (summary.center_of_mass_m[0] * 1000.0) << ", " << (summary.center_of_mass_m[1] * 1000.0) << ", "
        << (summary.center_of_mass_m[2] * 1000.0) << ")";
    if (std::isfinite(summary.modal_f1_hz)) out << " | 1st Bending f1: " << summary.modal_f1_hz << " Hz";
    out << "</text>\n"
        << "  <text x=\"630\" y=\"496\" font-family=\"monospace\" font-size=\"12\" fill=\"#334155\">BOM (" << scene.assembly_parts.size() << " Assemblies): ";
    for (std::size_t i = 0; i < std::min<std::size_t>(4, scene.assembly_parts.size()); ++i) {
        if (i > 0) out << ", ";
        out << "[" << (i + 1) << "] " << xml_text(scene.assembly_parts[i].name);
    }
    out << "</text>\n"
        << "  <text x=\"630\" y=\"520\" font-family=\"monospace\" font-size=\"11\" fill=\"#475569\">REV TABLE: unavailable in mesh preview</text>\n";
    for (std::size_t i = 0; i < std::min<std::size_t>(4, scene.assembly_parts.size()); ++i) {
        const float bx = 645.0f + static_cast<float>(i) * 52.0f;
        out << "  <circle cx=\"" << bx << "\" cy=\"548\" r=\"11\" fill=\"#ffffff\" stroke=\"#dc2626\" stroke-width=\"1.5\"/>\n"
            << "  <text x=\"" << (bx - 4.0f) << "\" y=\"552\" font-family=\"monospace\" font-size=\"11\" font-weight=\"bold\" fill=\"#dc2626\">" << (i + 1) << "</text>\n";
    }

    // Title block bottom bar
    out << "  <rect x=\"18\" y=\"640\" width=\"1164\" height=\"182\" fill=\"#f1f5f9\" stroke=\"#1e293b\" stroke-width=\"2\"/>\n"
        << "  <text x=\"36\" y=\"676\" font-family=\"monospace\" font-size=\"18\" font-weight=\"bold\" fill=\"#0f172a\">AERODYNAMICS LAB — ORTHOGRAPHIC PREVIEW / NOT FOR MANUFACTURE</text>\n"
        << "  <text x=\"36\" y=\"712\" font-family=\"monospace\" font-size=\"13\" fill=\"#1e293b\">PROJECT: " << xml_text(params.project_name)
        << "   | MASS: " << summary.total_mass_kg << " kg";
    if (std::isfinite(summary.thrust_to_weight)) out << "   | T/W: " << summary.thrust_to_weight << "x";
    if (std::isfinite(summary.structural_fos)) out << "   | FoS: " << summary.structural_fos << "x";
    out << "</text>\n"
        << "  <text x=\"36\" y=\"742\" font-family=\"monospace\" font-size=\"13\" fill=\"#1e293b\">SAMPLED MARGINS: ";
    if (summary.monte_carlo_trials > 0) {
        out << summary.monte_carlo_passed << "/" << summary.monte_carlo_trials;
    } else {
        out << "NOT RUN";
    }
    out << "   | STATUS: " << xml_text(summary.validation_status) << "</text>\n"
        << "  <text x=\"36\" y=\"774\" font-family=\"monospace\" font-size=\"12\" fill=\"#475569\">Sampled display edges. Estimates only. No flight qualification.</text>\n"
        << "</svg>\n";
    out.close();
    return static_cast<bool>(out);
}

} // namespace aerolab
