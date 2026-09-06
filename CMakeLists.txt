cmake_minimum_required(VERSION 3.25)

project(paralleldrone_native VERSION 1.0.0 LANGUAGES C CXX)

option(DRONE_BUILD_TESTS "Build the native parity and unit tests" ON)
option(DRONE_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(DRONE_ENABLE_CUDA "Build the native CUDA backend" OFF)
set(DRONE_CUDA_ARCHITECTURES "86;89" CACHE STRING "CUDA SM architectures")
set(DRONE_BUILD_PRESET "unavailable" CACHE STRING "Configure preset recorded in benchmark metadata")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)
FetchContent_Declare(
    cpm
    GIT_REPOSITORY https://github.com/cpm-cmake/CPM.cmake.git
    GIT_TAG v0.43.1
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(cpm)
include("${cpm_SOURCE_DIR}/cmake/CPM.cmake")

CPMAddPackage(
    NAME IXWebSocket
    GITHUB_REPOSITORY machinezone/IXWebSocket
    GIT_TAG v12.0.1
    OPTIONS
        "USE_TLS OFF"
        "USE_ZLIB OFF"
        "BUILD_DEMO OFF"
        "IXWEBSOCKET_INSTALL OFF"
)

CPMAddPackage(
    NAME glm
    GITHUB_REPOSITORY g-truc/glm
    GIT_TAG 1.0.1
    OPTIONS "GLM_BUILD_TESTS OFF" "BUILD_SHARED_LIBS OFF"
)

CPMAddPackage(
    NAME glfw
    GITHUB_REPOSITORY glfw/glfw
    GIT_TAG 3.4
    OPTIONS
        "GLFW_BUILD_DOCS OFF" "GLFW_BUILD_TESTS OFF"
        "GLFW_BUILD_EXAMPLES OFF" "GLFW_INSTALL OFF"
)
CPMAddPackage(
    NAME imgui
    GITHUB_REPOSITORY ocornut/imgui
    GIT_TAG docking
    DOWNLOAD_ONLY YES
)
CPMAddPackage(
    NAME imguizmo
    GITHUB_REPOSITORY CedricGuillemet/ImGuizmo
    GIT_TAG 18cef5e031d8c6973d80284c67f60549fafd78c1
    DOWNLOAD_ONLY YES
)
CPMAddPackage(
    NAME stb
    GITHUB_REPOSITORY nothings/stb
    GIT_TAG f0569113c93ad095470c54bf34a17b36646bbbb5
    DOWNLOAD_ONLY YES
)
CPMAddPackage(
    NAME picojson
    GITHUB_REPOSITORY kazuho/picojson
    GIT_TAG v1.3.0
    DOWNLOAD_ONLY YES
)
CPMAddPackage(
    NAME cgltf
    GITHUB_REPOSITORY jkuhlmann/cgltf
    GIT_TAG v1.15
    DOWNLOAD_ONLY YES
)

add_subdirectory(third_party/glad)
add_subdirectory(third_party/imgui_target)
add_library(imguizmo STATIC "${imguizmo_SOURCE_DIR}/src/ImGuizmo.cpp")
target_include_directories(imguizmo PUBLIC "${imguizmo_SOURCE_DIR}/src")
target_link_libraries(imguizmo PUBLIC imgui)

if(MSVC)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/EHsc>)
endif()

function(drone_enable_warnings target)
    if(MSVC)
        target_compile_options(
            ${target} PRIVATE
            $<$<COMPILE_LANGUAGE:CXX>:/W4>
            $<$<COMPILE_LANGUAGE:CXX>:/permissive->
        )
    else()
        target_compile_options(
            ${target} PRIVATE
            $<$<COMPILE_LANGUAGE:CXX>:-Wall>
            $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
            $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>
        )
    endif()
endfunction()

# Applied to every target rather than per target. The per-target form silently
# skipped any executable whose author forgot the call: swarm-benchmark compiled
# against instrumented objects and then failed to link the ASan runtime.
if(DRONE_ENABLE_SANITIZERS)
    if(MSVC)
        add_compile_options(/fsanitize=address)
        add_link_options(/fsanitize=address)
    else()
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

set(
    DRONE_CORE_SOURCES
    src/app/experiment.cpp
    src/app/options.cpp
    src/app/run_metadata.cpp
    src/app/scenario.cpp
    src/control/command_center.cpp
    src/control/command_recording.cpp
    src/control/completion_gate.cpp
    src/control/group_registry.cpp
    src/control/mission_plan.cpp
    src/control/metrics_recorder.cpp
    src/control/operations_monitor.cpp
    src/cpu/backend_cpu.cpp
    src/core/backend.cpp
    src/core/geo.cpp
    src/core/ablation.cpp
    src/core/benchmark_statistics.cpp
    src/core/parity_gate.cpp
    src/net/frame_recorder.cpp
    src/net/protocol.cpp
    src/net/unified_websocket_server.cpp
    src/sim/crash.cpp
    src/sim/controller.cpp
    src/sim/formations.cpp
    src/sim/obstacles.cpp
    src/sim/parity_geometry.cpp
    src/sim/physics.cpp
    src/sim/simulation.cpp
    src/sim/spatial_grid.cpp
    src/sim/subset_control.cpp
    src/sim/transitions.cpp
)
add_library(swarm_core ${DRONE_CORE_SOURCES})
target_include_directories(
    swarm_core
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src"
    PRIVATE "${picojson_SOURCE_DIR}"
)
# glm is header-only; core/geo.cpp needs dvec3 and the scenario definition
# in src/sim/scenario will too.
target_link_libraries(swarm_core PUBLIC ixwebsocket::ixwebsocket glm::glm)
target_compile_definitions(
    swarm_core PRIVATE
        DRONE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
        DRONE_COMPILER_ID="${CMAKE_CXX_COMPILER_ID}"
        DRONE_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}"
        DRONE_CMAKE_VERSION="${CMAKE_VERSION}"
        DRONE_BUILD_PRESET="${DRONE_BUILD_PRESET}"
        DRONE_BUILD_TYPE="$<CONFIG>"
        DRONE_SYSTEM_NAME="${CMAKE_SYSTEM_NAME}"
        DRONE_SYSTEM_VERSION="${CMAKE_SYSTEM_VERSION}"
)
drone_enable_warnings(swarm_core)
find_package(OpenMP QUIET)
if(OpenMP_CXX_FOUND)
    target_link_libraries(swarm_core PUBLIC OpenMP::OpenMP_CXX)
endif()

# GL-free half of the renderer. Kept separate so swarm_tests can link it and
# assert every ported parity value without a window or a GPU.
add_library(
    render_core
    src/app/view_options.cpp
    src/render/assets/gltf.cpp
    src/render/assets/heightmap.cpp
    src/render/assets/manifests.cpp
    src/render/assets/obstacle_transform.cpp
    src/render/camera.cpp
    src/render/camera_input.cpp
    src/render/coords.cpp
    src/render/drone_lod.cpp
    src/render/drone_mesh.cpp
    src/render/environment/loader.cpp
    src/render/environment/editor.cpp
    src/render/environment/pack.cpp
    src/render/hud_layout.cpp
    src/render/live/source.cpp
    src/render/replay/source.cpp
    src/render/profiler.cpp
    src/render/selection_marker.cpp
    src/render/tactical_map_model.cpp
    src/render/visual_quality.cpp
)
target_link_libraries(render_core PUBLIC swarm_core glm::glm)
target_include_directories(
    render_core
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src"
    PRIVATE "${cgltf_SOURCE_DIR}"
    PRIVATE "${picojson_SOURCE_DIR}"
    PRIVATE "${stb_SOURCE_DIR}"
)
target_compile_definitions(
    render_core PRIVATE DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)
drone_enable_warnings(render_core)

add_library(render_gl
    src/render/drone_renderer.cpp
    src/render/gcs_panel.cpp
    src/render/gl/context.cpp
    src/render/gl/gpu_timer.cpp
    src/render/gl/shader.cpp
    src/render/hud.cpp
    src/render/instances.cpp
    src/render/multisample_target.cpp
    src/render/obstacle_renderer.cpp
    src/render/renderer.cpp
    src/render/sky.cpp
    src/render/terrain.cpp
    src/render/tactical_map_renderer.cpp
    src/render/window.cpp
)
target_link_libraries(render_gl PUBLIC render_core glad glfw imgui imguizmo)
target_include_directories(render_gl PRIVATE "${stb_SOURCE_DIR}")
target_compile_definitions(
    render_gl PRIVATE DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)
drone_enable_warnings(render_gl)

add_executable(drone-view src/app/view_main.cpp)
target_link_libraries(drone-view PRIVATE render_gl)
target_compile_definitions(
    drone-view PRIVATE DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)
drone_enable_warnings(drone-view)

if(DRONE_ENABLE_CUDA)
    enable_language(CUDA)
    find_package(CUDAToolkit REQUIRED)
    set(
        P3_CUDA_SIMULATION_SOURCES
        src/cuda/simulation_backend_cuda.cu
        src/cuda/simulation_grid.cu
        src/cuda/simulation_kernels.cu
    )
    # Full-model parity kernels are added to p3_parity_core in Task 3. Declare
    # their non-contracting FP policy now so the build contract precedes the
    # implementation and cannot silently inherit NVCC's FMA default.
    set_property(
        SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/src/cuda/simulation_kernels.cu"
        APPEND PROPERTY COMPILE_OPTIONS
            --fmad=false
            --prec-div=true
            --prec-sqrt=true
    )
    target_sources(
        swarm_core PRIVATE
        src/cuda/backend_cuda.cu
        src/cuda/kernels.cu
        src/cuda/spatial_grid_cuda.cu
        ${P3_CUDA_SIMULATION_SOURCES}
    )
    target_link_libraries(swarm_core PUBLIC CUDA::cudart)
    target_compile_definitions(
        swarm_core PUBLIC DRONE_HAS_CUDA=1 DRONE_HAS_CUDA_SIMULATION=1)
    set_target_properties(
        swarm_core PROPERTIES
        CUDA_ARCHITECTURES "${DRONE_CUDA_ARCHITECTURES}"
        CUDA_SEPARABLE_COMPILATION OFF
        CUDA_STANDARD 20
        CUDA_STANDARD_REQUIRED ON
    )

    target_sources(
        render_gl PRIVATE
        src/render/cuda/instance_packer.cu
        src/render/cuda/selection_packer.cu
    )
    set_target_properties(
        render_gl PROPERTIES
        CUDA_ARCHITECTURES "${DRONE_CUDA_ARCHITECTURES}"
        CUDA_STANDARD 20
        CUDA_STANDARD_REQUIRED ON
    )

endif()

# The benchmark is deliberately available in CPU-only builds. CUDA headers and
# runtime calls inside it are guarded by DRONE_HAS_CUDA.
add_executable(swarm-benchmark bench/backend_benchmark.cpp)
target_link_libraries(swarm-benchmark PRIVATE swarm_core)
target_compile_definitions(
    swarm-benchmark PRIVATE
    DRONE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    DRONE_COMPILER_ID="${CMAKE_CXX_COMPILER_ID}"
    DRONE_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}"
    DRONE_CMAKE_VERSION="${CMAKE_VERSION}"
    DRONE_BUILD_PRESET="${DRONE_BUILD_PRESET}"
    DRONE_BUILD_TYPE="$<CONFIG>"
    DRONE_SYSTEM_NAME="${CMAKE_SYSTEM_NAME}"
    DRONE_SYSTEM_VERSION="${CMAKE_SYSTEM_VERSION}"
)
drone_enable_warnings(swarm-benchmark)

add_executable(drone-sim src/app/main.cpp)
target_link_libraries(drone-sim PRIVATE render_core)
target_compile_definitions(
    drone-sim PRIVATE DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)
drone_enable_warnings(drone-sim)

if(DRONE_BUILD_TESTS)
    include(CTest)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    find_program(DRONE_POWERSHELL_EXECUTABLE NAMES pwsh powershell)
    CPMAddPackage(
        NAME Catch2
        GITHUB_REPOSITORY catchorg/Catch2
        GIT_TAG v3.15.0
        OPTIONS "CATCH_INSTALL_DOCS OFF" "CATCH_INSTALL_EXTRAS OFF"
    )
    add_executable(
        swarm_tests
        tests/support/golden_trace.cpp
        tests/support/allocation_probe.cpp
        tests/test_golden_trace.cpp
        tests/test_backend_selection.cpp
        tests/test_benchmark_statistics.cpp
        tests/test_physics.cpp
        tests/test_controller_trajectory.cpp
        tests/test_controller_ablation.cpp
        tests/test_crash.cpp
        tests/test_step_allocations.cpp
        tests/test_obstacles.cpp
        tests/test_options.cpp
        tests/test_parity_gate.cpp
        tests/test_parity_geometry.cpp
        tests/test_phase3_trajectory.cpp
        tests/test_protocol.cpp
        tests/test_protocol_decoder.cpp
        tests/test_scenario.cpp
        tests/test_unified_websocket_server.cpp
        tests/test_frame_recorder.cpp
        tests/test_gltf_merge.cpp
        tests/test_heightmap.cpp
        tests/test_spatial_grid.cpp
        tests/test_simulation_grid.cpp
        tests/test_coords.cpp
        tests/test_drone_lod.cpp
        tests/test_drone_mesh.cpp
        tests/test_environment_pack.cpp
        tests/test_environment_editor.cpp
        tests/test_replay_source.cpp
        tests/test_camera.cpp
        tests/test_camera_input.cpp
        tests/test_command_center.cpp
        tests/test_control_surface.cpp
        tests/test_command_recording.cpp
        tests/test_selection_state.cpp
        tests/test_selection_marker.cpp
        tests/test_hud_layout.cpp
        tests/test_profiler.cpp
        tests/test_manifests.cpp
        tests/test_obstacle_transform.cpp
        tests/test_view_options.cpp
        tests/test_visual_quality.cpp
        tests/test_instances.cpp
        tests/test_live_source.cpp
        tests/test_gcs_panel_state.cpp
        tests/test_gcs_feedback.cpp
        tests/test_mission_plan.cpp
        tests/test_tactical_map.cpp
        tests/test_operations_monitor.cpp
        tests/test_experiment.cpp
        tests/test_seeded_initialization.cpp
        tests/test_metrics_recorder.cpp
        tests/test_run_metadata.cpp
        tests/test_geo.cpp
    )
    if(DRONE_ENABLE_CUDA)
        target_sources(swarm_tests PRIVATE tests/test_cuda_kernels.cpp)
    endif()
    target_include_directories(
        swarm_tests
        PRIVATE
            "${CMAKE_CURRENT_SOURCE_DIR}/tests"
            "${picojson_SOURCE_DIR}"
    )
    target_compile_definitions(
        swarm_tests
        PRIVATE
            DRONE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data"
            DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
    )
    target_link_libraries(swarm_tests PRIVATE swarm_core render_core Catch2::Catch2WithMain)
    drone_enable_warnings(swarm_tests)

    list(APPEND CMAKE_MODULE_PATH "${Catch2_SOURCE_DIR}/extras")
    include(Catch)
    catch_discover_tests(swarm_tests)

    if(DRONE_ENABLE_CUDA)
        add_library(
            p3_parity_core STATIC
            ${DRONE_CORE_SOURCES}
            src/render/assets/manifests.cpp
            src/render/environment/pack.cpp
        )
        target_include_directories(
            p3_parity_core
            PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src"
            PRIVATE "${picojson_SOURCE_DIR}"
        )
        target_link_libraries(p3_parity_core PUBLIC ixwebsocket::ixwebsocket glm::glm)
        target_sources(
            p3_parity_core PRIVATE ${P3_CUDA_SIMULATION_SOURCES})
        target_link_libraries(p3_parity_core PUBLIC CUDA::cudart)
        target_compile_definitions(
            p3_parity_core PUBLIC DRONE_HAS_CUDA_SIMULATION=1)
        target_compile_definitions(
            p3_parity_core PRIVATE
                DRONE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
                DRONE_COMPILER_ID="${CMAKE_CXX_COMPILER_ID}"
                DRONE_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}"
                DRONE_CMAKE_VERSION="${CMAKE_VERSION}"
                DRONE_BUILD_PRESET="${DRONE_BUILD_PRESET}"
                DRONE_BUILD_TYPE="$<CONFIG>"
                DRONE_SYSTEM_NAME="${CMAKE_SYSTEM_NAME}"
                DRONE_SYSTEM_VERSION="${CMAKE_SYSTEM_VERSION}"
        )
        if(MSVC)
            target_compile_options(
                p3_parity_core PRIVATE
                $<$<COMPILE_LANGUAGE:CXX>:/fp:strict>
            )
        endif()
        set_target_properties(
            p3_parity_core PROPERTIES
            CUDA_ARCHITECTURES "${DRONE_CUDA_ARCHITECTURES}"
            CUDA_SEPARABLE_COMPILATION OFF
            CUDA_STANDARD 20
            CUDA_STANDARD_REQUIRED ON
        )
        drone_enable_warnings(p3_parity_core)
        if(OpenMP_CXX_FOUND)
            target_link_libraries(p3_parity_core PUBLIC OpenMP::OpenMP_CXX)
        endif()

        add_executable(p3-parity-acceptance src/app/p3_parity_main.cpp)
        target_link_libraries(p3-parity-acceptance PRIVATE p3_parity_core)
        target_compile_definitions(
            p3-parity-acceptance PRIVATE
                DRONE_COMPILER_ID="${CMAKE_CXX_COMPILER_ID}"
                DRONE_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}"
                DRONE_CMAKE_VERSION="${CMAKE_VERSION}"
                DRONE_BUILD_PRESET="${DRONE_BUILD_PRESET}"
                DRONE_BUILD_TYPE="$<CONFIG>"
                DRONE_SYSTEM_NAME="${CMAKE_SYSTEM_NAME}"
                DRONE_SYSTEM_VERSION="${CMAKE_SYSTEM_VERSION}"
        )
        drone_enable_warnings(p3-parity-acceptance)

        add_executable(
            p3-parity-tests
            tests/support/golden_trace.cpp
            tests/test_p3_reference_build.cpp
            tests/test_cuda_simulation_controller.cpp
        tests/test_cuda_simulation_physics.cpp
        tests/test_cuda_simulation_uploads.cpp
        tests/test_cuda_crash_semantics.cpp
        tests/test_cuda_transition_semantics.cpp
        tests/test_p3_command_parity.cpp
        tests/test_cuda_operational_readback.cpp
        tests/test_cuda_end_to_end_parity.cpp
        tests/test_cuda_controller_ablation.cpp
        )
        target_include_directories(
            p3-parity-tests PRIVATE
                "${CMAKE_CURRENT_SOURCE_DIR}/tests"
                "${picojson_SOURCE_DIR}"
        )
        target_compile_definitions(
            p3-parity-tests PRIVATE
                DRONE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data"
                DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
        )
        target_link_libraries(
            p3-parity-tests PRIVATE p3_parity_core Catch2::Catch2WithMain
        )
        drone_enable_warnings(p3-parity-tests)
        catch_discover_tests(
            p3-parity-tests
            TEST_PREFIX "P3 strict reference: "
            ADD_TAGS_AS_LABELS
        )
    endif()

    add_test(
        NAME p3_fp_flags
        COMMAND "${CMAKE_COMMAND}"
            -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p3_fp_flags.cmake"
    )
    set_tests_properties(p3_fp_flags PROPERTIES LABELS "p3;parity")

    if(DRONE_ENABLE_CUDA)
        add_test(
            NAME p3_cuda_scripted_runner
            COMMAND "${CMAKE_COMMAND}"
                -DDRONE_SIM=$<TARGET_FILE:drone-sim>
                -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p3_cuda_runner.cmake"
        )
        set_tests_properties(
            p3_cuda_scripted_runner PROPERTIES
            LABELS "p3;cuda;runner;integration"
            SKIP_RETURN_CODE 77
        )

        add_test(
            NAME p5_benchmark_cuda_end_to_end
            COMMAND "${CMAKE_COMMAND}"
                -DBENCHMARK=$<TARGET_FILE:swarm-benchmark>
                -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/p5-cuda-end-to-end.csv
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p5_benchmark_cuda.cmake"
        )
        set_tests_properties(
            p5_benchmark_cuda_end_to_end PROPERTIES
            LABELS "p5;benchmark;cuda"
            SKIP_RETURN_CODE 77
        )

        add_test(
            NAME p5_benchmark_cuda_end_to_end_speedup
            COMMAND "${CMAKE_COMMAND}"
                -DBENCHMARK=$<TARGET_FILE:swarm-benchmark>
                -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/p5-cuda-end-to-end-speedup.csv
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p5_benchmark_cuda_speedup.cmake"
        )
        set_tests_properties(
            p5_benchmark_cuda_end_to_end_speedup PROPERTIES
            LABELS "p5;benchmark;cuda"
            SKIP_RETURN_CODE 77
        )
    endif()

    add_test(
        NAME phase7_retirement_layout
        COMMAND "${CMAKE_COMMAND}"
            -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_retirement.cmake"
    )
    set_tests_properties(phase7_retirement_layout PROPERTIES LABELS "phase7;acceptance")

    add_test(
        NAME phase7_native_runner
        COMMAND drone-sim
            --backend cpu
            --headless
            --drones 3
            --duration 0.02
            --no-websocket
    )
    set_tests_properties(phase7_native_runner PROPERTIES LABELS "phase7;acceptance")

    add_test(
        NAME p2_deterministic_runner
        COMMAND "${CMAKE_COMMAND}"
            -DDRONE_SIM=$<TARGET_FILE:drone-sim>
            -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p2_runner.cmake"
    )
    set_tests_properties(
        p2_deterministic_runner PROPERTIES LABELS "p2;experiment;integration"
    )

    if(DRONE_POWERSHELL_EXECUTABLE)
        add_test(
            NAME p4_runner_guards
            COMMAND "${CMAKE_COMMAND}"
                -DDRONE_SIM=$<TARGET_FILE:drone-sim>
                -DPOWERSHELL=${DRONE_POWERSHELL_EXECUTABLE}
                -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
                -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p4_runner.cmake"
        )
        set_tests_properties(
            p4_runner_guards PROPERTIES LABELS "p4;experiment;integration"
        )

        add_test(
            NAME p4_campaign_orchestration
            COMMAND "${CMAKE_COMMAND}"
                -DPOWERSHELL=${DRONE_POWERSHELL_EXECUTABLE}
                -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
                -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p4_campaign.cmake"
        )
        set_tests_properties(
            p4_campaign_orchestration PROPERTIES LABELS "p4;experiment;integration"
        )
    endif()

    if(Python3_Interpreter_FOUND)
        add_test(
            NAME p3_divergence_forecast_tool
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_p3_divergence_forecast.py"
        )
        set_tests_properties(
            p3_divergence_forecast_tool PROPERTIES LABELS "p3;parity;tools"
        )

        add_test(
            NAME p2_aggregate_metrics
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_aggregate_metrics.py"
        )
        set_tests_properties(
            p2_aggregate_metrics PROPERTIES LABELS "p2;experiment;tools"
        )

        add_test(
            NAME p4_statistics_tool
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_p4_statistics.py"
        )
        set_tests_properties(
            p4_statistics_tool PROPERTIES LABELS "p4;experiment;tools"
        )

        add_test(
            NAME p4_figures_tool
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_p4_figures.py"
        )
        set_tests_properties(
            p4_figures_tool PROPERTIES LABELS "p4;experiment;tools"
        )

        add_test(
            NAME p5_figures_tool
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_p5_figures.py"
        )
        set_tests_properties(
            p5_figures_tool PROPERTIES LABELS "p5;experiment;tools"
        )
    endif()

    # Windows-only: the gate drives a PowerShell script with .cmd fakes, so it
    # is meaningless where pwsh exists but cmd.exe does not.
    if(DRONE_POWERSHELL_EXECUTABLE AND CMAKE_HOST_WIN32)
        add_test(
            NAME p3_acceptance_orchestration
            COMMAND "${CMAKE_COMMAND}"
                -DPOWERSHELL=${DRONE_POWERSHELL_EXECUTABLE}
                -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
                -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p3_acceptance.cmake"
        )
        set_tests_properties(
            p3_acceptance_orchestration PROPERTIES
            LABELS "p3;parity;tools;integration"
        )
    endif()

    if(DRONE_POWERSHELL_EXECUTABLE)
        add_test(
            NAME p2_batch_runner
            COMMAND "${CMAKE_COMMAND}"
                -DPOWERSHELL=${DRONE_POWERSHELL_EXECUTABLE}
                -DDRONE_SIM=$<TARGET_FILE:drone-sim>
                -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
                -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p2_batch.cmake"
        )
        set_tests_properties(
            p2_batch_runner PROPERTIES LABELS "p2;experiment;tools;integration"
        )
    endif()

    add_test(
        NAME p1_benchmark_cpu_backend_smoke
        COMMAND swarm-benchmark
            --mode backend --backend cpu --search grid --drones 3
            --samples 2 --warmup 1 --repeats 1 --seed 42
    )
    set_tests_properties(
        p1_benchmark_cpu_backend_smoke PROPERTIES LABELS "p1;benchmark;cpu-only"
    )

    add_test(
        NAME p1_benchmark_cpu_end_to_end_smoke
        COMMAND swarm-benchmark
            --mode end-to-end --backend cpu --search grid --drones 3
            --samples 2 --warmup 1 --repeats 1 --seed 42
    )
    set_tests_properties(
        p1_benchmark_cpu_end_to_end_smoke PROPERTIES LABELS "p1;benchmark;cpu-only"
    )
endif()
