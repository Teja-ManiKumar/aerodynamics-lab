#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <string>

namespace lab {

using Vector3 = std::array<double, 3>;
using QuaternionWxyz = std::array<double, 4>;

struct MassPoint {
    double mass_kg;
    Vector3 position_m;
};

struct MassProperties {
    double mass_kg;
    Vector3 center_of_mass_m;
};

struct RotorDisk {
    Vector3 position_m;
    double radius_m;
};

struct ClearanceResult {
    bool clear;
    double minimum_tip_clearance_m;
};

MassProperties combine_mass_points(std::span<const MassPoint> parts);
Vector3 transform_point_wxyz(const Vector3 &translation_m, const QuaternionWxyz &q_wxyz, const Vector3 &local_m);
ClearanceResult evaluate_rotor_pair_clearance(std::span<const RotorDisk> rotors, double minimum_required_m);

using Matrix3 = std::array<std::array<double, 3>, 3>;

struct InertiaTensor3 {
    double xx = 0.0;
    double yy = 0.0;
    double zz = 0.0;
    double xy = 0.0;
    double xz = 0.0;
    double yz = 0.0;

    [[nodiscard]] Matrix3 to_matrix() const;
    static InertiaTensor3 from_matrix(const Matrix3 &m, double symmetry_tol = 1e-9);
};

struct MassObjectInput {
    std::string id;
    double mass_kg = 0.0;
    bool mass_known = true;
    Vector3 cog_local_m{0.0, 0.0, 0.0};
    InertiaTensor3 inertia_about_own_cog{};
    bool inertia_known = true;
    Vector3 position_m{0.0, 0.0, 0.0};
    QuaternionWxyz orientation_wxyz{1.0, 0.0, 0.0, 0.0};
    bool suppressed = false;
    bool visible = true;
};

struct AssemblyMassProperties {
    double mass_kg = 0.0;
    Vector3 center_of_mass_m{0.0, 0.0, 0.0};
    InertiaTensor3 inertia_about_cog{};
    InertiaTensor3 inertia_about_origin{};
    Vector3 principal_moments_kg_m2{0.0, 0.0, 0.0};
    bool all_masses_known = true;
    bool all_inertias_known = true;
    bool valid = true;
    std::string error;
    std::size_t included_instance_count = 0;
    std::size_t suppressed_instance_count = 0;
};

Matrix3 quaternion_wxyz_to_rotation_matrix(const QuaternionWxyz &q_wxyz, double unit_tol = 1e-4);
InertiaTensor3 rotate_inertia_tensor_wxyz(const InertiaTensor3 &I_local_cog, const QuaternionWxyz &q_wxyz);
bool validate_inertia_tensor_about_cog(const InertiaTensor3 &tensor, Vector3 *out_principal = nullptr,
                                       std::string *out_reason = nullptr);
AssemblyMassProperties combine_mass_objects(std::span<const MassObjectInput> objects, bool allow_zero_total_mass = false);
MassObjectInput make_rectangular_solid_mass_object(const std::string &id, double dx_m, double dy_m, double dz_m,
                                                   double density_kg_m3,
                                                   const Vector3 &cog_local_m = {0.0, 0.0, 0.0},
                                                   const Vector3 &position_m = {0.0, 0.0, 0.0},
                                                   const QuaternionWxyz &orientation_wxyz = {1.0, 0.0, 0.0, 0.0});

} // namespace lab
