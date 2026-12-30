#pragma once

#include "cad_types.hpp"
#include "gl_core_33.hpp"

#include <array>
#include <cstdint>
#include <set>
#include <vector>

namespace aerolab {

struct Mat4 {
    float m[16]{}; // column-major
};

class ViewportGL {
public:
    ViewportGL() = default;
    ~ViewportGL();

    ViewportGL(const ViewportGL &) = delete;
    ViewportGL &operator=(const ViewportGL &) = delete;

    bool init(gl33::Dispatch *gl);
    void shutdown();

    void upload_scene(const GeneratedCADScene &scene);
    void set_hidden_solids(const std::set<std::uint32_t> &hidden_solids);
    void set_selection_highlight(bool enabled, std::array<float, 3> center_m, std::array<float, 3> half_ext_m) noexcept;
    std::uint64_t gpu_upload_count() const noexcept { return gpu_upload_count_; }
    std::uint64_t gpu_cache_hit_count() const noexcept { return gpu_cache_hit_count_; }
    int actual_msaa_samples() const noexcept { return active_msaa_samples_; }
    bool ssao_active() const noexcept { return ssao_active_; }
    void upload_trajectory_path(const std::vector<std::array<double, 3>> &traj_pos_m);
    void upload_grid_and_bounds(float extent_m = 2.0f, float step_m = 0.25f);
    void upload_isosurface(const std::vector<MeshVertex> &verts, const std::vector<std::uint32_t> &indices);
    void upload_velocity_vectors(const std::vector<EdgeVertex> &cones);

    void render(int width, int height, const CameraOrbitState &cam, ViewportLayout layout, ShadingMode shading,
                bool dark_canvas, bool show_wake, bool show_cog, const std::array<double, 3> &cog_m,
                const std::array<double, 3> &vehicle_pos_m, const std::array<double, 4> &vehicle_quat_wxyz,
                bool has_solved_stress = false, const SectionCutState &section_cut = SectionCutState{},
                bool show_isosurface = false, bool show_velocity_vectors = true,
                bool show_transform_gizmo = false, std::array<float, 3> gizmo_anchor = {0.0f, 0.0f, 0.0f},
                int active_gizmo_axis = 0, const GraphicsSettings *gfx = nullptr,
                const ScalarTransferFunction *scalar_tf = nullptr);

    void scene_bounds(std::array<float, 3> &out_min, std::array<float, 3> &out_max) const noexcept {
        out_min = bounds_min_;
        out_max = bounds_max_;
    }

    std::uint64_t texture_id() const { return static_cast<std::uint64_t>(color_tex_); }
    bool read_fbo_rgba(int width, int height, std::vector<std::uint8_t> &out_rgba);

private:
    void ensure_fbo(int width, int height, int requested_msaa, bool need_ssao);
    void rebuild_visibility_indices();
    void render_ssao_pass(const Mat4 &vp, const Mat4 &proj, const Mat4 &view, const Mat4 &model,
                          const SectionCutState &section_cut, const GraphicsSettings &gcfg,
                          int vp_x, int vp_y, int vp_w, int vp_h);
    void render_single_camera(const Mat4 &vp, const Mat4 &proj, const Mat4 &view,
                              const std::array<float, 3> &eye, const Mat4 &model,
                              ShadingMode shading, bool dark_canvas, bool show_wake, bool show_cog,
                              const std::array<double, 3> &cog_m, bool has_solved_stress,
                              const SectionCutState &section_cut, bool show_isosurface,
                              bool show_velocity_vectors, bool show_transform_gizmo,
                              std::array<float, 3> gizmo_anchor, int active_gizmo_axis,
                              const GraphicsSettings &gcfg, const ScalarTransferFunction &tf,
                              bool use_ssao, int scissor_x, int scissor_y, int scissor_w, int scissor_h);

    gl33::Dispatch *gl_ = nullptr;
    gl33::GLuint fbo_ = 0;
    gl33::GLuint color_tex_ = 0;
    gl33::GLuint depth_rb_ = 0;
    gl33::GLuint msaa_fbo_ = 0;
    gl33::GLuint msaa_color_rb_ = 0;
    gl33::GLuint msaa_depth_rb_ = 0;
    bool has_msaa_ = false;
    int configured_msaa_ = -1;
    int active_msaa_samples_ = 0;
    bool ssao_active_ = false;
    int fbo_w_ = 0;
    int fbo_h_ = 0;

    // SSAO G-buffer + raw AO + bilateral blur FBOs (half-res)
    gl33::GLuint gbuf_fbo_ = 0, gbuf_norm_tex_ = 0, gbuf_depth_tex_ = 0;
    gl33::GLuint ssao_fbo_ = 0, ssao_raw_tex_ = 0;
    gl33::GLuint ssao_blur_fbo_ = 0, ssao_blur_tex_ = 0;
    int ssao_w_ = 0, ssao_h_ = 0;

    gl33::GLuint prog_mesh_ = 0;
    gl33::GLuint prog_line_ = 0;
    gl33::GLuint prog_sky_ = 0;
    gl33::GLuint prog_shadow_ = 0;
    gl33::GLuint prog_gbuf_ = 0;
    gl33::GLuint prog_ssao_ = 0;
    gl33::GLuint prog_ssao_blur_ = 0;
    gl33::GLuint prog_cap_ = 0;
    gl33::GLuint shadow_fbo_ = 0;
    gl33::GLuint shadow_depth_tex_ = 0;
    gl33::GLuint env_cubemap_tex_ = 0;
    Mat4 light_vp_{};
    bool has_shadow_map_ = false;

    gl33::GLuint vao_mesh_ = 0, vbo_mesh_ = 0, ebo_mesh_ = 0, ebo_trans_ = 0;
    gl33::GLsizei mesh_index_count_ = 0;
    gl33::GLsizei trans_index_count_ = 0;

    gl33::GLuint vao_inst_ = 0, vbo_inst_ = 0, ebo_inst_ = 0, vbo_inst_data_ = 0;
    gl33::GLsizei inst_index_count_ = 0;
    gl33::GLsizei inst_count_ = 0;

    gl33::GLuint vao_edges_ = 0, vbo_edges_ = 0;
    gl33::GLsizei edge_vert_count_ = 0;
    std::vector<std::size_t> solid_edge_offsets_;

    gl33::GLuint vao_wake_ = 0, vbo_wake_ = 0;
    gl33::GLsizei wake_vert_count_ = 0;

    gl33::GLuint vao_grid_ = 0, vbo_grid_ = 0;
    gl33::GLsizei grid_vert_count_ = 0;

    gl33::GLuint vao_path_ = 0, vbo_path_ = 0;
    gl33::GLsizei path_vert_count_ = 0;

    gl33::GLuint vao_sky_ = 0, vbo_sky_ = 0;
    gl33::GLuint vao_gizmo_ = 0, vbo_gizmo_ = 0;
    gl33::GLuint vao_iso_ = 0, vbo_iso_ = 0, ebo_iso_ = 0;
    gl33::GLsizei iso_index_count_ = 0;
    gl33::GLuint vao_vec_ = 0, vbo_vec_ = 0;
    gl33::GLsizei vec_vert_count_ = 0;
    std::array<float, 3> bounds_min_{-0.6f, -0.6f, -0.3f};
    std::array<float, 3> bounds_max_{0.6f, 0.6f, 0.3f};

    std::vector<std::uint32_t> cached_indices_;
    std::vector<std::uint32_t> cached_tri_solid_ids_;
    std::vector<std::uint32_t> cached_tri_translucent_flags_;
    std::set<std::uint32_t> hidden_solids_;

    std::uint64_t uploaded_geometry_version_ = 0;
    std::uint64_t uploaded_proto_hash_ = 0;
    std::size_t uploaded_proto_v_bytes_ = 0;
    std::size_t uploaded_proto_i_bytes_ = 0;
    std::size_t cap_mesh_v_ = 0, cap_mesh_i_ = 0, cap_trans_i_ = 0, cap_edges_ = 0, cap_wake_ = 0;
    std::size_t cap_inst_v_ = 0, cap_inst_i_ = 0, cap_inst_data_ = 0;
    std::uint64_t gpu_upload_count_ = 0;
    std::uint64_t gpu_cache_hit_count_ = 0;

    bool has_selection_box_ = false;
    float custom_translucent_alpha_ = 0.36f;
    bool custom_pbr_enabled_ = false;
    float custom_pbr_metallic_ = 0.72f;
    float custom_pbr_roughness_ = 0.28f;
    std::array<float, 3> selection_center_{0.0f, 0.0f, 0.0f};
    std::array<float, 3> selection_half_ext_{0.04f, 0.04f, 0.04f};
};

Mat4 mat4_perspective(float fov_y_rad, float aspect, float z_near, float z_far);
Mat4 mat4_ortho(float half_w, float half_h, float z_near, float z_far);
Mat4 mat4_look_at(std::array<float, 3> eye, std::array<float, 3> target, std::array<float, 3> up);
Mat4 mat4_from_pos_quat(std::array<double, 3> pos, std::array<double, 4> quat_wxyz);
Mat4 mat4_mul(const Mat4 &a, const Mat4 &b);
Mat4 mat4_inverse(const Mat4 &m);
std::array<float, 3> compute_camera_eye(const CameraOrbitState &cam);
Mat4 build_camera_proj(int width, int height, const CameraOrbitState &cam, bool perspective);
Mat4 build_camera_view(const CameraOrbitState &cam);
std::array<float, 3> eval_scientific_colormap(ColormapPreset preset, float t_norm);

} // namespace aerolab
