cmake_minimum_required(VERSION 3.25)

project(paralleldrone_native VERSION 0.1.0 LANGUAGES CXX)

option(DRONE_BUILD_TESTS "Build the native parity and unit tests" ON)
option(DRONE_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

function(drone_enable_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

function(drone_enable_sanitizers target)
    if(NOT DRONE_ENABLE_SANITIZERS)
        return()
    endif()
    if(MSVC)
        target_compile_options(${target} PRIVATE /fsanitize=address)
        target_link_options(${target} PRIVATE /fsanitize=address)
    else()
        target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE -fsanitize=address,undefined)
    endif()
endfunction()

add_library(
    swarm_core
    src/sim/controller.cpp
    src/sim/physics.cpp
    src/sim/simulation.cpp
)
target_include_directories(swarm_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
drone_enable_warnings(swarm_core)
drone_enable_sanitizers(swarm_core)

add_executable(drone-sim src/app/main.cpp)
target_link_libraries(drone-sim PRIVATE swarm_core)
drone_enable_warnings(drone-sim)
drone_enable_sanitizers(drone-sim)

if(DRONE_BUILD_TESTS)
    include(CTest)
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
        NAME Catch2
        GITHUB_REPOSITORY catchorg/Catch2
        GIT_TAG v3.15.0
        OPTIONS "CATCH_INSTALL_DOCS OFF" "CATCH_INSTALL_EXTRAS OFF"
    )
    CPMAddPackage(
        NAME picojson
        GITHUB_REPOSITORY kazuho/picojson
        GIT_TAG v1.3.0
        DOWNLOAD_ONLY YES
    )

    add_executable(
        swarm_tests
        tests/support/golden_trace.cpp
        tests/support/allocation_probe.cpp
        tests/test_golden_trace.cpp
        tests/test_physics.cpp
        tests/test_controller_trajectory.cpp
        tests/test_step_allocations.cpp
    )
    target_include_directories(
        swarm_tests
        PRIVATE
            "${CMAKE_CURRENT_SOURCE_DIR}/tests"
            "${picojson_SOURCE_DIR}"
    )
    target_compile_definitions(
        swarm_tests
        PRIVATE DRONE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data"
    )
    target_link_libraries(swarm_tests PRIVATE swarm_core Catch2::Catch2WithMain)
    drone_enable_warnings(swarm_tests)
    drone_enable_sanitizers(swarm_tests)

    list(APPEND CMAKE_MODULE_PATH "${Catch2_SOURCE_DIR}/extras")
    include(Catch)
    catch_discover_tests(swarm_tests)
endif()
