cmake_minimum_required(VERSION 3.20)
project(aerodynamics_lab_engineering LANGUAGES CXX)

add_library(lab_core STATIC
    src/mass_properties.cpp
    src/flight_rk4.cpp
    src/solver_identity.cpp
    src/bioinspired.cpp
    src/whole_aircraft.cpp
    src/multiphysics_and_rockets.cpp
    src/standard_library.cpp
    src/mechanical_mates.cpp
    src/human_scale.cpp
    src/flight_sciences_ext.cpp
    src/controls_and_systems.cpp
    src/subsystems_and_survivability.cpp
    src/viscous_3d_cfd.cpp
    src/nonlinear_fea.cpp
    src/thermal_physics.cpp
    src/electrical_systems.cpp
    src/spatial_bvh.cpp
    src/units_and_sparse.cpp
    src/mesh_amr_prism.cpp
    src/verification_vv.cpp
    src/advanced_fea_adjoint.cpp
    src/cad_robustness_hil.cpp
    src/industrial_extensions.cpp
    src/unstructured_poly_fvm.cpp
    src/hypersonic_multiphase.cpp
    src/multiphysics_coupled.cpp
    src/solver_upgrades_g04_g30.cpp
    src/cad_enterprise_nx.cpp
    src/cfd_multiphysics_pro.cpp
    src/fea_enterprise_pro.cpp
    src/conformal_volume_mesher.cpp
    src/hpc_compute_backend.cpp
    src/unstructured_compressible_rans.cpp
    src/multiphysics_domain_pro.cpp
    src/cad_drafting_plm_pro.cpp
    src/live_aero_vlm_cad.cpp
    src/control_compiler_pro.cpp
    src/ecosystem_bridges.cpp
    src/peer_bundle.cpp
    src/engineering_document.cpp
)
target_include_directories(lab_core PUBLIC include)
target_compile_features(lab_core PUBLIC cxx_std_20)
set_target_properties(lab_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(WIN32)
    target_link_libraries(lab_core PUBLIC bcrypt)
endif()

find_package(OpenMP QUIET)
if(OpenMP_CXX_FOUND)
    target_link_libraries(lab_core PUBLIC OpenMP::OpenMP_CXX)
endif()

option(LAB_ENABLE_MPI "Enable distributed MPI domain decomposition support" OFF)
if(LAB_ENABLE_MPI)
    find_package(MPI QUIET)
    if(MPI_CXX_FOUND)
        target_link_libraries(lab_core PUBLIC MPI::MPI_CXX)
        target_compile_definitions(lab_core PUBLIC LAB_HAS_MPI=1)
    endif()
endif()

option(LAB_ENABLE_CUDA "Enable optional NVIDIA CUDA Toolkit acceleration" OFF)
if(LAB_ENABLE_CUDA)
    find_package(CUDAToolkit QUIET)
    if(CUDAToolkit_FOUND)
        target_link_libraries(lab_core PUBLIC CUDA::cudart)
        target_compile_definitions(lab_core PUBLIC LAB_HAS_CUDA=1)
    endif()
endif()

option(LAB_ENABLE_OCCT "Enable direct C++ Open CASCADE B-Rep kernel linking when installed" ON)
if(LAB_ENABLE_OCCT)
    find_package(OpenCASCADE QUIET)
    if(OpenCASCADE_FOUND)
        target_include_directories(lab_core PUBLIC ${OpenCASCADE_INCLUDE_DIR})
        foreach(_occt_lib TKernel TKMath TKBRep TKTopAlgo TKBO TKFillet TKOffset TKSTEP TKXSBase)
            if(TARGET ${_occt_lib})
                target_link_libraries(lab_core PUBLIC ${_occt_lib})
            endif()
        endforeach()
        target_compile_definitions(lab_core PUBLIC LAB_HAS_OCCT=1)
    endif()
endif()

enable_testing()
add_executable(lab_core_test tests/mass_properties_test.cpp)
target_link_libraries(lab_core_test PRIVATE lab_core)
add_test(NAME engineering_mass_properties COMMAND lab_core_test)

add_executable(ctest_mms_vv tests/test_mms_vv.cpp)
target_link_libraries(ctest_mms_vv PRIVATE lab_core)
add_test(NAME engineering_mms_vv COMMAND ctest_mms_vv)

add_executable(ctest_amr_sparse tests/test_amr_sparse.cpp)
target_link_libraries(ctest_amr_sparse PRIVATE lab_core)
add_test(NAME engineering_amr_sparse COMMAND ctest_amr_sparse)

add_executable(ctest_advanced_fea_adjoint tests/test_advanced_fea_adjoint.cpp)
target_link_libraries(ctest_advanced_fea_adjoint PRIVATE lab_core)
add_test(NAME engineering_advanced_fea_adjoint COMMAND ctest_advanced_fea_adjoint)

add_executable(ctest_cad_hil_uq tests/test_cad_hil_uq.cpp)
target_link_libraries(ctest_cad_hil_uq PRIVATE lab_core)
add_test(NAME engineering_cad_hil_uq COMMAND ctest_cad_hil_uq)

add_executable(ctest_industrial_ext tests/test_industrial_ext.cpp)
target_link_libraries(ctest_industrial_ext PRIVATE lab_core)
add_test(NAME engineering_industrial_ext COMMAND ctest_industrial_ext)

add_executable(ctest_poly_hypersonic tests/test_poly_hypersonic.cpp)
target_link_libraries(ctest_poly_hypersonic PRIVATE lab_core)
add_test(NAME engineering_poly_hypersonic COMMAND ctest_poly_hypersonic)

add_executable(ctest_coupled_ekf_swarm tests/test_coupled_ekf_swarm.cpp)
target_link_libraries(ctest_coupled_ekf_swarm PRIVATE lab_core)
add_test(NAME engineering_coupled_ekf_swarm COMMAND ctest_coupled_ekf_swarm)

add_executable(ctest_g04_g30_solvers tests/test_g04_g30_solvers.cpp)
target_link_libraries(ctest_g04_g30_solvers PRIVATE lab_core)
add_test(NAME engineering_g04_g30_solvers COMMAND ctest_g04_g30_solvers)

add_executable(ctest_enterprise_nx_pro tests/test_enterprise_nx_pro.cpp)
target_link_libraries(ctest_enterprise_nx_pro PRIVATE lab_core)
add_test(NAME engineering_enterprise_nx_pro COMMAND ctest_enterprise_nx_pro)

add_executable(ctest_arbitrary_3d_solvers tests/test_arbitrary_3d_solvers.cpp)
target_link_libraries(ctest_arbitrary_3d_solvers PRIVATE lab_core)
add_test(NAME engineering_arbitrary_3d_solvers COMMAND ctest_arbitrary_3d_solvers)

add_executable(ctest_enterprise_tier1_suite tests/test_enterprise_tier1_suite.cpp)
target_link_libraries(ctest_enterprise_tier1_suite PRIVATE lab_core)
add_test(NAME engineering_enterprise_tier1_suite COMMAND ctest_enterprise_tier1_suite)

add_executable(ctest_top_grade_suite tests/test_top_grade_suite.cpp)
target_link_libraries(ctest_top_grade_suite PRIVATE lab_core)
add_test(NAME engineering_top_grade_suite COMMAND ctest_top_grade_suite)

add_executable(ctest_cpp_core_pro tests/test_cpp_core_pro.cpp)
target_link_libraries(ctest_cpp_core_pro PRIVATE lab_core)
add_test(NAME engineering_cpp_core_pro COMMAND ctest_cpp_core_pro)

add_executable(ctest_engineering_document tests/test_engineering_document.cpp)
target_link_libraries(ctest_engineering_document PRIVATE lab_core)
add_test(NAME engineering_document COMMAND ctest_engineering_document)

add_executable(ctest_release_assert_guard tests/test_release_assert_guard.cpp)
target_link_libraries(ctest_release_assert_guard PRIVATE lab_core)
add_test(NAME engineering_release_assert_guard COMMAND ctest_release_assert_guard)
set_tests_properties(engineering_release_assert_guard PROPERTIES WILL_FAIL TRUE)

# Ensure assert() checks in C++ test targets stay active even in Release (-DNDEBUG) builds.
foreach(_tst lab_core_test ctest_mms_vv ctest_amr_sparse ctest_advanced_fea_adjoint ctest_cad_hil_uq
             ctest_industrial_ext ctest_poly_hypersonic ctest_coupled_ekf_swarm ctest_g04_g30_solvers
             ctest_enterprise_nx_pro ctest_arbitrary_3d_solvers ctest_enterprise_tier1_suite
             ctest_top_grade_suite ctest_cpp_core_pro ctest_engineering_document)
    if(MSVC)
        target_compile_options(${_tst} PRIVATE /UNDEBUG)
    else()
        target_compile_options(${_tst} PRIVATE -UNDEBUG)
    endif()
endforeach()

option(LAB_BUILD_GDEXTENSION "Build the Godot native integration" OFF)
if(LAB_BUILD_GDEXTENSION)
    include(FetchContent)
    set(GODOTCPP_DISABLE_EXCEPTIONS OFF CACHE BOOL "" FORCE)
    set(GODOTCPP_BUILD_PROFILE "${CMAKE_CURRENT_SOURCE_DIR}/godot/build_profile.json" CACHE FILEPATH "" FORCE)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${GODOTCPP_BUILD_PROFILE}")
    FetchContent_Declare(godot_cpp
        URL https://codeload.github.com/godotengine/godot-cpp/zip/e83fd0904c13356ed1d4c3d09f8bb9132bdc6b77
        URL_HASH SHA256=579af30c5f62c1084edb28216788188227d80a583f0114463699ac4edd22140f
    )
    FetchContent_MakeAvailable(godot_cpp)
    add_library(lab_engineering SHARED godot/lab_engineering.cpp)
    target_link_libraries(lab_engineering PRIVATE lab_core godot-cpp)
    if(WIN32)
        set_target_properties(lab_engineering PROPERTIES PREFIX "")
    endif()
    if(MINGW)
        target_link_options(lab_engineering PRIVATE "-static")
    endif()
    configure_file("${godot_cpp_SOURCE_DIR}/LICENSE.md"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../apps/desktop/bin/godot-cpp-LICENSE.txt" COPYONLY)
    set_target_properties(lab_engineering PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../apps/desktop/bin"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../apps/desktop/bin"
    )
endif()
