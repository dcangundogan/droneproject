# P3 Task 7: the headless CUDA path runs the same full model as CPU.
#
# Before P3 the runner refused every scripted scenario on --backend gpu and
# advanced the simplified backend at 0.004 s. This gate asserts the unified
# 0.020 s end-to-end tick and a successful run manifest instead.
#
# Exits with 77 (registered as SKIP_RETURN_CODE) when no CUDA device is
# present, so a CPU-only machine reports skipped rather than failed.

if(NOT DEFINED DRONE_SIM OR NOT DEFINED TEST_ROOT)
    message(FATAL_ERROR "DRONE_SIM and TEST_ROOT are required")
endif()

set(run_root "${TEST_ROOT}/p3-cuda-runner")
file(REMOVE_RECURSE "${run_root}")
file(MAKE_DIRECTORY "${run_root}")

set(csv "${run_root}/metrics.csv")
set(meta "${csv}.metadata.json")

execute_process(
    COMMAND "${DRONE_SIM}" --backend gpu --headless --drones 32
        --scenario patrol --scenario-no-loop --sim-duration 0.10
        --seed 42 --metrics "${csv}" --metadata "${meta}" --no-websocket
    RESULT_VARIABLE result
    OUTPUT_VARIABLE stdout
    ERROR_VARIABLE stderr
)

if(NOT result EQUAL 0)
    # Match only the CUDA runtime's own device-availability text. A broader
    # pattern would swallow real failures whose message merely mentions CUDA.
    if(stderr MATCHES "no CUDA-capable device|CUDA driver version is insufficient|CUDA_ERROR_NO_DEVICE")
        message(STATUS "skipping: CUDA device unavailable\n${stderr}")
        cmake_language(EXIT 77)
    endif()
    message(FATAL_ERROR "cuda runner failed (${result})\nstdout=${stdout}\nstderr=${stderr}")
endif()

if(NOT EXISTS "${csv}" OR NOT EXISTS "${meta}")
    message(FATAL_ERROR "cuda runner did not create CSV and metadata")
endif()

file(READ "${meta}" metadata)
if(NOT metadata MATCHES "\"run_status\": \"success\"")
    message(FATAL_ERROR "cuda runner did not report success\n${metadata}")
endif()
if(NOT metadata MATCHES "\"failure_reason\": \"\"")
    message(FATAL_ERROR "cuda runner reported a failure reason\n${metadata}")
endif()
if(NOT metadata MATCHES "\"backend\": \"cuda\"")
    message(FATAL_ERROR "cuda runner did not record the CUDA backend\n${metadata}")
endif()
if(NOT metadata MATCHES "\"scenario\": \"patrol\"")
    message(FATAL_ERROR "cuda runner did not run the scripted scenario\n${metadata}")
endif()

# 0.10 simulated seconds at the unified 0.020 s end-to-end tick is exactly five
# full-model ticks. A 0.004 s simplified loop would have produced 25.
if(NOT metadata MATCHES "\"final_simulated_time\": 0\\.1")
    message(FATAL_ERROR "cuda runner did not stop at exactly 0.1 s\n${metadata}")
endif()

file(READ "${csv}" contents)
if(NOT contents MATCHES "p2-v1,")
    message(FATAL_ERROR "cuda runner did not emit the p2-v1 raw schema")
endif()
if(NOT contents MATCHES ",0\\.1,")
    message(FATAL_ERROR "cuda runner has no exact final 0.1-second row")
endif()
