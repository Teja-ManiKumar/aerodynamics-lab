cmake_minimum_required(VERSION 3.20)
project(aerodynamics_lab_native LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenGL REQUIRED)
find_package(Threads REQUIRED)

if(NOT TARGET lab_core)
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../packages/engineering-core" engineering_core_build)
endif()

include(FetchContent)

set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    glfw
    URL https://github.com/glfw/glfw/archive/refs/tags/3.4.zip
    URL_HASH SHA256=a133ddc3d3c66143eba9035621db8e0bcf34dba1ee9514a9e23e96afd39fd57a
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)

FetchContent_Declare(
    imgui
    URL https://github.com/ocornut/imgui/archive/144727fad6ded3055d388dadc4072c9c25ee1891.zip
    URL_HASH SHA256=a246cf3d961e295d2a1ab0c46fbe98fddbc10c594a6b49890d5b37789f630fe8
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)

FetchContent_MakeAvailable(glfw imgui)

if(WIN32)
    # GLFW 3.4's modifier cleanup trusts a process-local pointer on the active
    # HWND. Input queues can share activation across processes. Patch only
    # our build copy and require review if the pinned implementation changes.
    set(win32_source "${glfw_SOURCE_DIR}/src/win32_window.c")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${win32_source}")
    file(READ "${win32_source}" win32_text)
    set(unsafe_lookup [=[window = GetPropW(handle, L"GLFW");]=])
    set(local_lookup [=[// Modified by Aerodynamics Lab: only inspect this GLFW instance's windows.
        window = _glfw.windowListHead;
        while (window && window->win32.handle != handle)
            window = window->next;]=])
    string(REPLACE "${unsafe_lookup}" "${local_lookup}" patched_text "${win32_text}")
    if(patched_text STREQUAL win32_text)
        message(FATAL_ERROR "Review GLFW Win32 active window lookup before upgrading")
    endif()
    set(patched_source "${CMAKE_CURRENT_BINARY_DIR}/win32_window_local.c")
    file(CONFIGURE OUTPUT "${patched_source}" CONTENT "${patched_text}" @ONLY)
    set_property(SOURCE "${win32_source}" TARGET_DIRECTORY glfw PROPERTY HEADER_FILE_ONLY TRUE)
    target_sources(glfw PRIVATE "${patched_source}")
endif()

add_library(imgui_docking STATIC
    "${imgui_SOURCE_DIR}/imgui.cpp"
    "${imgui_SOURCE_DIR}/imgui_draw.cpp"
    "${imgui_SOURCE_DIR}/imgui_tables.cpp"
    "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
    "${imgui_SOURCE_DIR}/imgui_demo.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp"
)
target_include_directories(imgui_docking PUBLIC
    "${imgui_SOURCE_DIR}"
    "${imgui_SOURCE_DIR}/backends"
)
target_link_libraries(imgui_docking PUBLIC glfw OpenGL::GL)
target_compile_features(imgui_docking PUBLIC cxx_std_20)

add_library(lab_native_engine STATIC
    src/cad_mesh_builder.cpp
    src/freeform_sketch_cad.cpp
    src/library_and_mates_ui.cpp
    src/engineering_suites_ui.cpp
    src/pro_panels_ui.cpp
    src/viewport_gl.cpp
    src/viewport_post_and_sharing.cpp
    src/worker_ipc.cpp
    src/flight_identity.cpp
    src/stress_boundary_search.cpp
    src/menus_and_panels.cpp
    src/app_workbench.cpp
    src/logo_assets.cpp
)
target_include_directories(lab_native_engine PUBLIC src)
target_link_libraries(lab_native_engine PUBLIC lab_core imgui_docking glfw OpenGL::GL Threads::Threads)
target_compile_features(lab_native_engine PUBLIC cxx_std_20)
if(NOT MSVC)
    # Keep multiply-add rounding consistent across x86_64 GCC/MSVC and ARM64 Clang
    # so analysis_mesh_sha256 matches bit-for-bit across platforms.
    target_compile_options(lab_native_engine PRIVATE -ffp-contract=off)
endif()

if(WIN32)
    target_link_libraries(lab_native_engine PUBLIC comdlg32 shell32 dwmapi psapi)
endif()

if(WIN32)
    if(MINGW)
        set(AEROLAB_RC_OBJ "${CMAKE_CURRENT_BINARY_DIR}/aerodynamics_lab_rc.obj")
        add_custom_command(
            OUTPUT "${AEROLAB_RC_OBJ}"
            COMMAND "${CMAKE_RC_COMPILER}" -O coff -i aerodynamics_lab.rc -o "${AEROLAB_RC_OBJ}"
            DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/aerodynamics_lab.rc" "${CMAKE_CURRENT_SOURCE_DIR}/src/aerodynamics_lab.ico"
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/src"
            COMMENT "Compiling Windows icon resource (aerodynamics_lab.rc)"
        )
        set_source_files_properties("${AEROLAB_RC_OBJ}" PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
        add_executable(AerodynamicsLab src/main.cpp "${AEROLAB_RC_OBJ}")
    else()
        add_executable(AerodynamicsLab src/main.cpp src/aerodynamics_lab.rc)
    endif()
else()
    add_executable(AerodynamicsLab src/main.cpp)
endif()
target_link_libraries(AerodynamicsLab PRIVATE lab_native_engine)
if(MINGW)
    target_link_options(AerodynamicsLab PRIVATE "-static" "-mwindows")
elseif(MSVC)
    target_link_options(AerodynamicsLab PRIVATE "/SUBSYSTEM:WINDOWS" "/ENTRY:mainCRTStartup" "/STACK:4194304")
endif()

enable_testing()
if(WIN32)
    add_executable(win32_activation_tests tests/win32_activation_tests.cpp)
    target_link_libraries(win32_activation_tests PRIVATE glfw)
    add_test(NAME win32_activation_tests COMMAND win32_activation_tests)
endif()
add_executable(native_cad_tests tests/native_cad_tests.cpp)
target_link_libraries(native_cad_tests PRIVATE lab_native_engine)
if(MINGW)
    target_link_options(native_cad_tests PRIVATE "-static")
elseif(MSVC)
    target_link_options(native_cad_tests PRIVATE "/STACK:4194304")
endif()
add_test(NAME native_cad_tests COMMAND native_cad_tests)
