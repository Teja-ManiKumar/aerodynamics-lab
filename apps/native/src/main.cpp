#include "app_workbench.hpp"
#include "gl_core_33.hpp"
#include "logo_assets.hpp"
#include "startup_window.hpp"
#include "lab/engineering_document.hpp"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numeric>
#include <thread>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dwmapi.h>
#include <psapi.h>
#include <shellapi.h>
#include "profile_activation.hpp"

static std::filesystem::path g_crash_log_dir;

static LONG WINAPI aerolab_unhandled_exception_filter(EXCEPTION_POINTERS *ep) {
    if (ep && ep->ExceptionRecord && !g_crash_log_dir.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(g_crash_log_dir, ec);
        const auto pid = static_cast<unsigned long>(GetCurrentProcessId());
        const auto path = g_crash_log_dir / ("crash_pid_" + std::to_string(pid) + ".log");
        if (FILE *fp = _wfopen(path.wstring().c_str(), L"w")) {
            const auto *er = ep->ExceptionRecord;
            const auto mod_base = reinterpret_cast<std::uintptr_t>(GetModuleHandleW(nullptr));
            const auto ex_addr = reinterpret_cast<std::uintptr_t>(er->ExceptionAddress);
            const auto rel_off = (ex_addr >= mod_base) ? (ex_addr - mod_base) : 0ULL;
            std::fprintf(fp, "code=0x%08lX addr=%p rel=0x%llX pid=%lu\n",
                         static_cast<unsigned long>(er->ExceptionCode),
                         er->ExceptionAddress,
                         static_cast<unsigned long long>(rel_off),
                         pid);
            if (er->NumberParameters >= 2) {
                std::fprintf(fp, "access_op=%llu fault_va=0x%llX\n",
                             static_cast<unsigned long long>(er->ExceptionInformation[0]),
                             static_cast<unsigned long long>(er->ExceptionInformation[1]));
            }
            const HWND active_hwnd = GetActiveWindow();
            void *glfw_prop = active_hwnd ? GetPropW(active_hwnd, L"GLFW") : nullptr;
            std::fprintf(fp, "active_hwnd=%p glfw_prop=%p\n",
                         static_cast<void *>(active_hwnd), glfw_prop);
#if defined(_M_X64) || defined(__x86_64__)
            if (const auto *ctx = ep->ContextRecord) {
                std::fprintf(fp, "rip=0x%llX rsp=0x%llX rbp=0x%llX rax=0x%llX rdi=0x%llX r12=0x%llX\n",
                             static_cast<unsigned long long>(ctx->Rip),
                             static_cast<unsigned long long>(ctx->Rsp),
                             static_cast<unsigned long long>(ctx->Rbp),
                             static_cast<unsigned long long>(ctx->Rax),
                             static_cast<unsigned long long>(ctx->Rdi),
                             static_cast<unsigned long long>(ctx->R12));
            }
#endif
            void *frames[12]{};
            const USHORT n_frames = CaptureStackBackTrace(0, 12, frames, nullptr);
            for (USHORT fi = 0; fi < n_frames; ++fi) {
                const auto faddr = reinterpret_cast<std::uintptr_t>(frames[fi]);
                std::fprintf(fp, "frame[%u]=%p rel=0x%llX\n", fi, frames[fi],
                             static_cast<unsigned long long>((faddr >= mod_base) ? (faddr - mod_base) : 0ULL));
            }
            std::fclose(fp);
        }
    }
    return EXCEPTION_CONTINUE_SEARCH;
}
#endif

static void pace_compositor_frame(std::chrono::steady_clock::time_point frame_start) {
#ifdef _WIN32
    if (SUCCEEDED(DwmFlush())) {
        return;
    }
#endif
    const auto target = frame_start + std::chrono::microseconds(16667);
    if (std::chrono::steady_clock::now() < target) {
        std::this_thread::sleep_until(target);
    }
}

static std::filesystem::path utf8_path(const std::string &s) {
    return std::filesystem::path(std::u8string(reinterpret_cast<const char8_t *>(s.data()), s.size()));
}

int main(int argc, char **argv) {
#ifdef _WIN32
    SetUnhandledExceptionFilter(aerolab_unhandled_exception_filter);
#endif
#ifdef _WIN32
    std::vector<std::string> utf8_arg_storage;
    std::vector<char *> utf8_argv;
    int wargc = 0;
    if (LPWSTR *wargv = CommandLineToArgvW(GetCommandLineW(), &wargc); wargv != nullptr && wargc > 0) {
        utf8_arg_storage.reserve(static_cast<std::size_t>(wargc));
        utf8_argv.reserve(static_cast<std::size_t>(wargc) + 1);
        for (int i = 0; i < wargc; ++i) {
            const int len = WideCharToMultiByte(CP_UTF8, 0, wargv[i], -1, nullptr, 0, nullptr, nullptr);
            std::string u8(len > 1 ? static_cast<std::size_t>(len - 1) : 0, '\0');
            if (len > 1) {
                WideCharToMultiByte(CP_UTF8, 0, wargv[i], -1, u8.data(), len, nullptr, nullptr);
            }
            utf8_arg_storage.push_back(std::move(u8));
            utf8_argv.push_back(utf8_arg_storage.back().data());
        }
        utf8_argv.push_back(nullptr);
        argc = wargc;
        argv = utf8_argv.data();
        LocalFree(wargv);
    }
#endif
    bool smoke_test = false;
    bool benchmark_200 = false;
    bool benchmark_2000 = false;
    int benchmark_frames = 600;
    std::string benchmark_out;
    std::string screenshot_path;
    bool four_view = false;
    bool cp_view = false;
    bool open_rc_hud = false;
    bool stress_view = false;
    bool motion_study = false;
    bool freeform_demo = false;
    bool cfd_fea_demo = false;
    bool library_demo = false;
    bool mates_demo = false;
    bool cut_view = false;
    int cut_axis = 1;
    bool has_cut_offset = false;
    float cut_offset = 0.0f;
    bool cut_flip = false;
    bool open_about = false;
    bool viscous_cfd_demo = false;
    bool nonlinear_fea_demo = false;
    bool zebra_view = false;
    bool curvature_view = false;
    bool class_a_gordon = false;
    bool open_suites = false;
    bool vv_audit = false;
    bool opt_icing_demo = false;
    bool no_python_mode = false;
    bool boundary_search_demo = false;
    bool cli_ortho = false;
    int cli_graphics_quality = -1; // -1=default High, 0=Low, 1=Medium, 2=High
    int cli_ui_context = -1;
    int cli_colormap = -1;
    bool cli_damage_view = false;
    bool cli_yplus_view = false;
    float override_airspeed = -1.0f;
    float override_explode = -1.0f;
    std::string preset_name;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) smoke_test = true;
        else if (std::strcmp(argv[i], "--benchmark-200") == 0) benchmark_200 = true;
        else if (std::strcmp(argv[i], "--benchmark-2000") == 0) { benchmark_200 = true; benchmark_2000 = true; }
        else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) benchmark_frames = std::max(30, std::atoi(argv[++i]));
        else if (std::strcmp(argv[i], "--output") == 0 && i + 1 < argc) benchmark_out = argv[++i];
        else if (std::strcmp(argv[i], "--4view") == 0 || std::strcmp(argv[i], "--four-view") == 0) four_view = true;
        else if (std::strcmp(argv[i], "--cp") == 0 || std::strcmp(argv[i], "--cp-view") == 0) cp_view = true;
        else if (std::strcmp(argv[i], "--stress") == 0) stress_view = true;
        else if (std::strcmp(argv[i], "--motion") == 0) motion_study = true;
        else if (std::strcmp(argv[i], "--freeform-demo") == 0) freeform_demo = true;
        else if (std::strcmp(argv[i], "--cfd-fea-demo") == 0) cfd_fea_demo = true;
        else if (std::strcmp(argv[i], "--library-demo") == 0) library_demo = true;
        else if (std::strcmp(argv[i], "--mates-demo") == 0) mates_demo = true;
        else if (std::strcmp(argv[i], "--cut") == 0 || std::strcmp(argv[i], "--cut-view") == 0) cut_view = true;
        else if (std::strcmp(argv[i], "--cut-flip") == 0) cut_flip = true;
        else if (std::strcmp(argv[i], "--cut-axis") == 0 && i + 1 < argc) {
            const char *ax = argv[++i];
            if (ax[0] == 'x' || ax[0] == 'X') cut_axis = 0;
            else if (ax[0] == 'z' || ax[0] == 'Z') cut_axis = 2;
            else cut_axis = 1;
        } else if (std::strcmp(argv[i], "--cut-offset") == 0 && i + 1 < argc) {
            has_cut_offset = true;
            cut_offset = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--about") == 0) open_about = true;
        else if (std::strcmp(argv[i], "--viscous-cfd") == 0) viscous_cfd_demo = true;
        else if (std::strcmp(argv[i], "--nonlinear-fea") == 0) nonlinear_fea_demo = true;
        else if (std::strcmp(argv[i], "--zebra") == 0) zebra_view = true;
        else if (std::strcmp(argv[i], "--curvature") == 0) curvature_view = true;
        else if (std::strcmp(argv[i], "--class-a-gordon") == 0) class_a_gordon = true;
        else if (std::strcmp(argv[i], "--suites") == 0) open_suites = true;
        else if (std::strcmp(argv[i], "--vv-audit") == 0) { vv_audit = true; open_suites = true; }
        else if (std::strcmp(argv[i], "--opt-icing") == 0) { opt_icing_demo = true; open_suites = true; }
        else if (std::strcmp(argv[i], "--no-python") == 0) no_python_mode = true;
        else if (std::strcmp(argv[i], "--boundary-search") == 0) boundary_search_demo = true;
        else if (std::strcmp(argv[i], "--ortho") == 0) cli_ortho = true;
        else if (std::strcmp(argv[i], "--damage") == 0) cli_damage_view = true;
        else if (std::strcmp(argv[i], "--yplus") == 0) cli_yplus_view = true;
        else if (std::strcmp(argv[i], "--graphics-quality=low") == 0) cli_graphics_quality = 0;
        else if (std::strcmp(argv[i], "--graphics-quality=medium") == 0) cli_graphics_quality = 1;
        else if (std::strcmp(argv[i], "--graphics-quality=high") == 0) cli_graphics_quality = 2;
        else if (std::strcmp(argv[i], "--context=project") == 0) cli_ui_context = 0;
        else if (std::strcmp(argv[i], "--context=design") == 0) cli_ui_context = 1;
        else if (std::strcmp(argv[i], "--context=assembly") == 0) cli_ui_context = 2;
        else if (std::strcmp(argv[i], "--context=simulation") == 0) cli_ui_context = 3;
        else if (std::strcmp(argv[i], "--context=results") == 0) cli_ui_context = 4;
        else if (std::strcmp(argv[i], "--colormap=coolwarm") == 0) cli_colormap = 0;
        else if (std::strcmp(argv[i], "--colormap=viridis") == 0) cli_colormap = 1;
        else if (std::strcmp(argv[i], "--colormap=plasma") == 0) cli_colormap = 2;
        else if (std::strcmp(argv[i], "--colormap=turbo") == 0) cli_colormap = 3;
        else if (std::strcmp(argv[i], "--explode") == 0 && i + 1 < argc) override_explode = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "--rc-hud") == 0) open_rc_hud = true;
        else if (std::strcmp(argv[i], "--airspeed") == 0 && i + 1 < argc) override_airspeed = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "--preset") == 0 && i + 1 < argc) preset_name = argv[++i];
        else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc) screenshot_path = argv[++i];
        else if (std::strcmp(argv[i], "--allow-multi-instance") == 0) { /* handled after profile setup */ }
    }
    bool allow_multi_instance = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--allow-multi-instance") == 0) allow_multi_instance = true;
    }

#ifdef _WIN32
    aerolab::ProfileActivation activation;
    if (!smoke_test && !benchmark_200 && !allow_multi_instance) {
        const auto cfg_dir = lab::resolve_writable_state_dir(aerolab::detect_repo_root(), "config");
        const auto result = activation.start(lab::to_fs_path(cfg_dir));
        if (result == aerolab::ProfileActivation::Result::notified) {
            std::fprintf(stderr, "Activation requested for the existing workbench profile.\n");
            return 0;
        }
        if (result == aerolab::ProfileActivation::Result::failed) {
            std::fprintf(stderr, "Cannot establish the workbench profile activation channel.\n");
            return 1;
        }
    }
#else
    (void)allow_multi_instance;
#endif

    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 0);
    glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
    const bool fit_startup_window = !smoke_test && !benchmark_200 && glfwGetPlatform() != GLFW_PLATFORM_WAYLAND;
    if (smoke_test || fit_startup_window) {
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    }

    int init_w = 1360, init_h = 840;
    if (GLFWmonitor *pmon = glfwGetPrimaryMonitor()) {
        int wx = 0, wy = 0, ww = 0, wh = 0;
        glfwGetMonitorWorkarea(pmon, &wx, &wy, &ww, &wh);
        if (ww >= 1920 && wh >= 1080) {
            init_w = std::min(ww - 64, 1600);
            init_h = std::min(wh - 64, 960);
        }
    }
    GLFWwindow *window = glfwCreateWindow(init_w, init_h, "Aerodynamics Lab — Engineering CAD & Flight Workbench", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create OpenGL 3.3 Core window\n");
        glfwTerminate();
        return 2;
    }
    {
        GLFWimage win_icons[2]{
            {aerolab::kLogoIcon64Size, aerolab::kLogoIcon64Size, const_cast<unsigned char *>(aerolab::logo_icon_64_rgba())},
            {aerolab::kLogoIcon32Size, aerolab::kLogoIcon32Size, const_cast<unsigned char *>(aerolab::logo_icon_32_rgba())},
        };
        glfwSetWindowIcon(window, 2, win_icons);
    }
    if (fit_startup_window) {
        int x = 0, y = 0, count = 0;
        glfwGetWindowPos(window, &x, &y);
        GLFWmonitor **monitors = glfwGetMonitors(&count);
        // Keep the window on the screen selected by the window manager.
        // GLFW lists the primary monitor first, so use it as the fallback.
        if (monitors && count > 0) {
            int wx = 0, wy = 0, ww = 0, wh = 0;
            for (int i = count - 1; i >= 0; --i) {
                glfwGetMonitorWorkarea(monitors[i], &wx, &wy, &ww, &wh);
                if (x >= wx && x < wx + ww && y >= wy && y < wy + wh) break;
            }
            int w = 0, h = 0, left = 0, top = 0, right = 0, bottom = 0;
            glfwGetWindowSize(window, &w, &h);
            glfwGetWindowFrameSize(window, &left, &top, &right, &bottom);
            const auto horizontal = aerolab::fit_startup_window_axis({x, w}, {wx, ww}, left, right);
            const auto vertical = aerolab::fit_startup_window_axis({y, h}, {wy, wh}, top, bottom);
            if (w != horizontal.size || h != vertical.size)
                glfwSetWindowSize(window, horizontal.size, vertical.size);
            if (x != horizontal.position || y != vertical.position)
                glfwSetWindowPos(window, horizontal.position, vertical.position);
        }
        glfwShowWindow(window);
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(0);

    gl33::Dispatch gl;
    if (!gl.load()) {
        std::fprintf(stderr, "Failed to load OpenGL 3.3 procedures\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 3;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    static std::string s_ini_path;
    if (!smoke_test && !benchmark_200) {
        const auto cfg_dir = lab::resolve_writable_state_dir(aerolab::detect_repo_root(), "config");
        std::error_code ec;
        lab::create_directories_long_safe(cfg_dir, ec);
#ifdef _WIN32
        if (allow_multi_instance) {
            s_ini_path = (cfg_dir / ("imgui_layout_pid_" + std::to_string(GetCurrentProcessId()) + ".ini")).string();
        } else {
            s_ini_path = (cfg_dir / "imgui_layout.ini").string();
        }
#else
        s_ini_path = (cfg_dir / "imgui_layout.ini").string();
#endif
        io.IniFilename = s_ini_path.c_str();
    } else {
        io.IniFilename = nullptr;
    }

    float dpi_x = 1.0f, dpi_y = 1.0f;
    glfwGetWindowContentScale(window, &dpi_x, &dpi_y);
    const float dpi_scale = std::clamp(std::max(dpi_x, dpi_y), 1.0f, 2.5f);
    ImFont *loaded_ttf = nullptr;
    const char *ttf_candidates[] = {
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
    };
    for (const char *fp : ttf_candidates) {
        if (std::filesystem::exists(fp)) {
            ImFontConfig fcfg;
            fcfg.OversampleH = 2;
            fcfg.OversampleV = 2;
            fcfg.PixelSnapH = true;
            loaded_ttf = io.Fonts->AddFontFromFileTTF(fp, 15.0f * dpi_scale, &fcfg);
            if (loaded_ttf) break;
        }
    }
    if (!loaded_ttf) {
        io.Fonts->AddFontDefault();
        io.FontGlobalScale = dpi_scale;
    }
#ifdef _WIN32
    // Keep the UI face for Latin text and use installed CJK glyphs for project paths.
    if (loaded_ttf) {
        for (const char *font : {"C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simsun.ttc"}) {
            if (!std::filesystem::is_regular_file(font)) continue;
            ImFontConfig fallback;
            fallback.MergeMode = true;
            if (io.Fonts->AddFontFromFileTTF(font, 15.0f * dpi_scale, &fallback)) break;
        }
    }
#endif

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    auto app_holder = std::make_unique<aerolab::AppWorkbench>();
    aerolab::AppWorkbench &app = *app_holder;
    const auto repo_root = aerolab::detect_repo_root();
#ifdef _WIN32
    g_crash_log_dir = lab::resolve_writable_state_dir(repo_root, "logs");
#endif
    if (!app.init(&gl, repo_root)) {
        std::fprintf(stderr, "Failed to initialize Aerodynamics Lab OpenGL workbench\n");
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 4;
    }
    if (dpi_scale > 1.05f) {
        ImGui::GetStyle().ScaleAllSizes(dpi_scale);
    }
    if (no_python_mode) {
        app.set_no_python_mode(true);
    }
    glfwSetWindowUserPointer(window, &app);
    glfwSetDropCallback(window, [](GLFWwindow *win, int count, const char **paths) {
        auto *wb = static_cast<aerolab::AppWorkbench *>(glfwGetWindowUserPointer(win));
        if (!wb || !paths || count <= 0) return;
        std::vector<std::string> files;
        files.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            if (paths[i]) files.emplace_back(paths[i]);
        }
        wb->on_files_dropped(files);
    });

    auto render_one_frame = [&](float dt_s) -> int {
        int fb_w = 1360, fb_h = 840;
        glfwGetFramebufferSize(window, &fb_w, &fb_h);
        if (fb_w <= 0 || fb_h <= 0) {
            fb_w = 1360;
            fb_h = 840;
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        app.render_ui_and_scene(dt_s, fb_w, fb_h);
        ImGui::Render();
        gl.Viewport(0, 0, fb_w, fb_h);
        gl.ClearColor(0.95f, 0.96f, 0.98f, 1.0f);
        gl.Clear(gl33::GL_COLOR_BUFFER_BIT_V | gl33::GL_DEPTH_BUFFER_BIT_V);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
        return fb_w * 100000 + fb_h;
    };

    if (benchmark_200) {
        app.params.project_name = benchmark_2000 ? "2000-Part Instanced Assembly Benchmark" : "200-Part Assembly Benchmark";
        app.params.family = benchmark_2000 ? aerolab::VehicleFamily::Benchmark2000 : aerolab::VehicleFamily::Benchmark200;
        app.camera.distance_m = benchmark_2000 ? 2.4f : 2.1f;
        app.rebuild_geometry();

        for (int w = 0; w < 90; ++w) {
            const auto t0 = std::chrono::steady_clock::now();
            glfwPollEvents();
            render_one_frame(0.016f);
            pace_compositor_frame(t0);
        }

        std::vector<double> dt_ms;
        std::vector<double> cpu_ms;
        dt_ms.reserve(benchmark_frames);
        cpu_ms.reserve(benchmark_frames);
        const std::uint64_t rebuilds_before = app.geometry_rebuild_count;
        const std::uint64_t sel_before = app.selection_update_count;
        const std::uint64_t gpu_uploads_before = app.viewport() ? app.viewport()->gpu_upload_count() : 0;
        const std::uint64_t gpu_hits_before = app.viewport() ? app.viewport()->gpu_cache_hit_count() : 0;
        auto prev = std::chrono::steady_clock::now();
        for (int f = 0; f < benchmark_frames; ++f) {
            glfwPollEvents();
            app.camera.yaw_deg += 0.40f;
            if (f % 30 == 0 && !app.scene.assembly_parts.empty()) {
                app.selected_part_idx = (f / 30) % static_cast<int>(app.scene.assembly_parts.size());
                app.update_selection_presentation();
            }
            const auto now = std::chrono::steady_clock::now();
            const float dt = std::chrono::duration<float>(now - prev).count();
            render_one_frame(dt);
            const auto after_render = std::chrono::steady_clock::now();
            cpu_ms.push_back(std::chrono::duration<double, std::milli>(after_render - prev).count());
            pace_compositor_frame(prev);
            const auto after = std::chrono::steady_clock::now();
            dt_ms.push_back(std::chrono::duration<double, std::milli>(after - prev).count());
            prev = after;
        }
        std::sort(dt_ms.begin(), dt_ms.end());
        std::sort(cpu_ms.begin(), cpu_ms.end());
        const double total_ms = std::accumulate(dt_ms.begin(), dt_ms.end(), 0.0);
        const double mean_fps = (total_ms > 0.0) ? (1000.0 * benchmark_frames / total_ms) : 0.0;
        const double cpu_total_ms = std::accumulate(cpu_ms.begin(), cpu_ms.end(), 0.0);
        const double cpu_mean_ms = (benchmark_frames > 0) ? (cpu_total_ms / benchmark_frames) : 0.0;
        const double cpu_p95_ms = cpu_ms[cpu_ms.size() * 95 / 100];
        const double p50 = dt_ms[dt_ms.size() * 50 / 100];
        const double p95 = dt_ms[dt_ms.size() * 95 / 100];
        const double p99 = dt_ms[dt_ms.size() * 99 / 100];
        const double mx = dt_ms.back();
        const std::size_t unique_tris = app.scene.indices.size() / 3;
        const std::size_t proto_tris = app.scene.instance_proto_indices.size() / 3;
        const std::size_t inst_count = app.scene.instances.size();
        const std::size_t inst_tris = inst_count * proto_tris;
        const std::size_t total_rendered_tris = unique_tris + inst_tris;
        std::size_t peak_ws_bytes = 0, private_bytes = 0;
#ifdef _WIN32
        PROCESS_MEMORY_COUNTERS_EX pmc{};
        if (GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS *>(&pmc), sizeof(pmc))) {
            peak_ws_bytes = pmc.PeakWorkingSetSize;
            private_bytes = pmc.PrivateUsage;
        }
#endif
        if (!benchmark_out.empty()) {
            const std::filesystem::path bp = utf8_path(benchmark_out);
            if (bp.has_parent_path()) {
                std::error_code ec;
                lab::create_directories_long_safe(bp.parent_path(), ec);
            }
            std::ofstream ofs(lab::to_fs_path(bp));
            ofs << "{\n"
                << "  \"window_mode\": \"visible_native_opengl_imgui_dwmflush\",\n"
                << "  \"parts\": " << app.scene.assembly_parts.size() << ",\n"
                << "  \"unique_non_instanced_triangles\": " << unique_tris << ",\n"
                << "  \"prototype_triangles\": " << proto_tris << ",\n"
                << "  \"instanced_component_count\": " << inst_count << ",\n"
                << "  \"instanced_triangles\": " << inst_tris << ",\n"
                << "  \"triangles\": " << total_rendered_tris << ",\n"
                << "  \"edge_segments\": " << (app.scene.cad_edges.size() / 2) << ",\n"
                << "  \"frames\": " << benchmark_frames << ",\n"
                << "  \"mean_fps\": " << mean_fps << ",\n"
                << "  \"p50_ms\": " << p50 << ",\n"
                << "  \"p95_ms\": " << p95 << ",\n"
                << "  \"p99_ms\": " << p99 << ",\n"
                << "  \"max_ms\": " << mx << ",\n"
                << "  \"cpu_render_mean_ms\": " << cpu_mean_ms << ",\n"
                << "  \"cpu_render_p95_ms\": " << cpu_p95_ms << ",\n"
                << "  \"geometry_rebuilds_during_loop\": " << (app.geometry_rebuild_count - rebuilds_before) << ",\n"
                << "  \"selection_updates_during_loop\": " << (app.selection_update_count - sel_before) << ",\n"
                << "  \"gpu_uploads_during_loop\": " << ((app.viewport() ? app.viewport()->gpu_upload_count() : 0) - gpu_uploads_before) << ",\n"
                << "  \"gpu_cache_hits_during_loop\": " << ((app.viewport() ? app.viewport()->gpu_cache_hit_count() : 0) - gpu_hits_before) << ",\n"
                << "  \"last_geometry_rebuild_ms\": " << app.last_geometry_rebuild_ms << ",\n"
                << "  \"last_gpu_upload_ms\": " << app.last_gpu_upload_ms << ",\n"
                << "  \"last_selection_update_ms\": " << app.last_selection_update_ms << ",\n"
                << "  \"peak_working_set_bytes\": " << peak_ws_bytes << ",\n"
                << "  \"private_bytes\": " << private_bytes << "\n"
                << "}\n";
        }
        app.shutdown();
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 0;
    }

    if (preset_name == "fixed-wing") app.switch_family(aerolab::VehicleFamily::FixedWing);
    else if (preset_name == "helicopter") app.switch_family(aerolab::VehicleFamily::Helicopter);
    else if (preset_name == "vtol") app.switch_family(aerolab::VehicleFamily::VTOL);
    else if (preset_name == "seaplane") app.switch_family(aerolab::VehicleFamily::Seaplane);
    else if (preset_name == "jet") app.switch_family(aerolab::VehicleFamily::Jet);
    else if (preset_name == "insect") app.switch_family(aerolab::VehicleFamily::InsectFlapper);
    else if (preset_name == "morphing") app.switch_family(aerolab::VehicleFamily::MorphingWing);
    else if (preset_name == "cargo") app.switch_family(aerolab::VehicleFamily::CargoUAV);
    else if (preset_name == "tailsitter") app.switch_family(aerolab::VehicleFamily::Tailsitter);
    else if (preset_name == "flying-wing") app.switch_family(aerolab::VehicleFamily::FlyingWing);
    else if (preset_name == "rocket") app.switch_family(aerolab::VehicleFamily::RocketSpacecraft);
    else if (preset_name == "airliner") app.switch_family(aerolab::VehicleFamily::Airliner);
    else if (preset_name == "part") app.switch_family(aerolab::VehicleFamily::CustomPart);
    if (override_airspeed > 0.5f) {
        app.params.airspeed_m_s = override_airspeed;
        if (app.params.family == aerolab::VehicleFamily::Jet && override_airspeed > 330.0f) {
            app.params.hardware_catalog_idx = 5;
            app.params.jet_throttle_pct = 100.0f;
            app.params.jet_afterburner = true;
            if (override_airspeed > 600.0f) {
                app.params.jet_ramjet = true;
                app.params.altitude_asl_m = 31120.0f;
            }
        }
        app.rebuild_geometry();
    }
    if (override_explode >= 0.0f) {
        app.params.explode_factor = override_explode;
        app.rebuild_geometry();
    }
    if (motion_study) {
        app.params.motion_study_active = true;
    }
    if (open_rc_hud) {
        app.params.show_rc_hud = true;
    }
    if (four_view) {
        app.viewport_layout = aerolab::ViewportLayout::Ortho4View;
    }
    if (freeform_demo) {
        app.switch_family(aerolab::VehicleFamily::CustomPart);
        app.freeform_ui.open_window = true;
        aerolab::init_default_freeform_sketch(app.params.active_part);
        // Add shell + pocket cut on picked top face + edge fillet cleanly
        aerolab::FreeformCadFeature f_shell;
        f_shell.op = aerolab::FreeformOpKind::Shell;
        f_shell.radius_m = 0.004f;
        app.params.active_part.freeform_features.push_back(f_shell);

        aerolab::FreeformCadFeature f_cut;
        f_cut.op = aerolab::FreeformOpKind::ExtrudeCut;
        f_cut.depth_m = 0.025f;
        f_cut.sketch.workplane.preset = "FACE";
        f_cut.sketch.workplane.picked_face_id = 0;
        f_cut.sketch.entities = {{"cut0", aerolab::FreeformEntityKind::Circle, false, true, 0.0f, 0.0f, 0.0f, 0.0f, 0.014f}};
        app.params.active_part.freeform_features.push_back(f_cut);

        aerolab::FreeformCadFeature f_fillet;
        f_fillet.op = aerolab::FreeformOpKind::Fillet;
        f_fillet.radius_m = 0.0018f;
        f_fillet.target_indices = {0, 1};
        app.params.active_part.freeform_features.push_back(f_fillet);

        app.trigger_freeform_occt_build();
        while (app.worker() && app.worker()->is_busy()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        if (app.worker()) app.worker()->consume_pending_occt_mesh(app.brep_cache);
        app.params.active_part.picked_face_id = 0;
        app.camera.distance_m = 0.34f;
        app.rebuild_geometry();
    }
    if (cfd_fea_demo) {
        app.trigger_embedded_cfd_fea_solve();
        while (app.worker() && app.worker()->is_busy()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        app.consume_screening_result();
    }
    if (library_demo) {
        app.lib_mates_ui.open_library_window = true;
        if (const auto *b = lab::find_standard_part_by_id("bearing_608zz")) {
            aerolab::insert_library_item_into_scene(*b, app.params, {0.12f, 0.20f, 0.08f}, "chassis");
        }
        if (const auto *m = lab::find_standard_part_by_id("motor_mn501s_kv300")) {
            aerolab::insert_library_item_into_scene(*m, app.params, {0.22f, -0.22f, 0.06f}, "chassis");
        }
        if (const auto *t = lab::find_standard_part_by_id("tube_cf_16x14_400")) {
            aerolab::insert_library_item_into_scene(*t, app.params, {-0.10f, 0.0f, -0.05f}, "chassis");
        }
        app.rebuild_geometry();
    }
    if (mates_demo) {
        app.lib_mates_ui.open_mates_window = true;
        app.params.show_mate_gizmos = true;
        app.params.vtol_tilt_deg = 42.0f;
        if (!app.params.mechanical_mates.empty()) {
            app.params.mechanical_mates[0].drive_value = 42.0;
        }
        app.rebuild_geometry();
    }
    if (cut_view) {
        app.section_cut.enabled = true;
        app.section_cut.axis = static_cast<aerolab::SectionCutAxis>(cut_axis);
        app.section_cut.flip = cut_flip;
        if (has_cut_offset) {
            app.section_cut.offset_m = cut_offset;
        } else {
            app.recenter_section_cut();
        }
    }
    if (open_about) {
        app.show_about_modal = true;
    }
    if (class_a_gordon) {
        app.params.show_class_a_gordon = true;
        app.rebuild_geometry();
    }
    if (viscous_cfd_demo || opt_icing_demo) {
        app.run_viscous_3d_cfd_cpp();
        app.wait_for_native_solver();
    }
    if (opt_icing_demo) {
        app.params.show_cfd_isosurface = true;
        app.params.isosurface_field_kind = 1;
        app.params.isosurface_value = -0.04f;
        app.rebuild_geometry();
    }
    if (nonlinear_fea_demo) {
        app.run_nonlinear_fea_cpp();
        app.wait_for_native_solver();
    }
    if (zebra_view) {
        app.shading_mode = aerolab::ShadingMode::ZebraStripes;
        app.rebuild_geometry();
    } else if (curvature_view) {
        app.shading_mode = aerolab::ShadingMode::SurfaceCurvature;
        app.rebuild_geometry();
    } else if (stress_view) {
        app.shading_mode = aerolab::ShadingMode::StressVonMises;
        app.rebuild_geometry();
    } else if (cp_view) {
        app.shading_mode = aerolab::ShadingMode::SurfaceCp;
        app.rebuild_geometry();
    } else if (cli_damage_view) {
        app.shading_mode = aerolab::ShadingMode::PlasticCompositeDamage;
        app.rebuild_geometry();
    } else if (cli_yplus_view) {
        app.shading_mode = aerolab::ShadingMode::ViscousYPlusThermal;
        app.rebuild_geometry();
    }
    if (cli_graphics_quality >= 0) {
        app.apply_graphics_preset(static_cast<aerolab::GraphicsQualityPreset>(cli_graphics_quality));
    }
    if (cli_ortho) {
        app.graphics.perspective_projection = false;
    }
    if (cli_ui_context >= 0) {
        app.ui_context = static_cast<aerolab::UiContextMode>(cli_ui_context);
    }
    if (cli_colormap >= 0) {
        app.graphics.colormap = static_cast<aerolab::ColormapPreset>(cli_colormap);
        app.rebuild_geometry();
    }
    if (open_suites) {
        app.params.show_engineering_suites = true;
        if (opt_icing_demo) app.params.suites_active_tab = 4;
        else if (vv_audit) app.params.suites_active_tab = 3;
        else if (nonlinear_fea_demo) app.params.suites_active_tab = 1;
        else if (viscous_cfd_demo) app.params.suites_active_tab = 0;
    }
    if (boundary_search_demo) {
        app.show_boundary_search_window = true;
        app.boundary_include_mode5 = true;
        app.boundary_dirty = true;
    }

    auto last_t = std::chrono::steady_clock::now();
    int frames = 0;
    bool exit_ok = true;

    while (!app.request_app_exit) {
#ifdef _WIN32
        if (activation.requested()) {
            if (glfwGetWindowAttrib(window, GLFW_ICONIFIED)) glfwRestoreWindow(window);
            glfwFocusWindow(window);
        }
#endif
        if (glfwWindowShouldClose(window)) {
            if (!smoke_test && !benchmark_200 && app.has_unsaved_changes()) {
                glfwSetWindowShouldClose(window, GLFW_FALSE);
                app.request_app_exit_guarded();
            } else {
                break;
            }
        }
        glfwPollEvents();
        if (app.params.use_usb_joystick && glfwJoystickPresent(GLFW_JOYSTICK_1)) {
            int count = 0;
            const float *axes = glfwGetJoystickAxes(GLFW_JOYSTICK_1, &count);
            if (axes && count >= 4) {
                app.params.rc_roll = std::clamp(axes[0], -1.0f, 1.0f);
                app.params.rc_pitch = std::clamp(axes[1], -1.0f, 1.0f);
                app.params.rc_throttle = std::clamp(0.5f * (-axes[2] + 1.0f), 0.0f, 1.0f);
                app.params.rc_yaw = std::clamp(axes[3], -1.0f, 1.0f);
            }
        }
        const auto now = std::chrono::steady_clock::now();
        const float dt = std::chrono::duration<float>(now - last_t).count();
        last_t = now;

        const int packed = render_one_frame(dt);
        const int fb_w = packed / 100000;
        const int fb_h = packed % 100000;

        ++frames;
        if (smoke_test && frames == 3 && !screenshot_path.empty()) {
            const std::filesystem::path sp = utf8_path(screenshot_path);
            if (sp.has_parent_path()) {
                std::error_code ec;
                lab::create_directories_long_safe(sp.parent_path(), ec);
            }
            std::vector<std::uint8_t> win_rgba(static_cast<std::size_t>(fb_w) * fb_h * 4);
            gl.ReadPixels(0, 0, fb_w, fb_h, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, win_rgba.data());
            if (!aerolab::write_png_rgba(screenshot_path, fb_w, fb_h, win_rgba)) {
                exit_ok = false;
            }
        }
        if (smoke_test && frames >= 4) {
            break;
        }
        if (!smoke_test) {
            pace_compositor_frame(now);
        }
    }

    app.shutdown();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return exit_ok ? 0 : 5;
}
