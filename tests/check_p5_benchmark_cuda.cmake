# P5 Task 1. The CUDA end-to-end arm must report a measurement on CUDA
# hardware. A P3-era stub in bench/backend_benchmark.cpp returned
# not_available for end-to-end mode unconditionally, which made every GPU
# throughput row in P4 Block D empty and was invisible in the CSV.
#
# Exits with 77 (registered as SKIP_RETURN_CODE) when no CUDA device is
# present, so a CUDA-toolkit machine without a physical GPU reports skipped
# rather than failed -- matching tests/check_p3_cuda_runner.cmake. A
# not_available row for any other reason is a real regression of the stub
# this check exists to catch, and stays FATAL_ERROR.

if(NOT DEFINED BENCHMARK OR NOT DEFINED OUTPUT)
    message(FATAL_ERROR "BENCHMARK and OUTPUT are required")
endif()

execute_process(
    COMMAND "${BENCHMARK}" --mode end-to-end --backend gpu --search grid
            --drones 100 --samples 20 --warmup 5 --repeats 1 --seed 1001
            --csv "${OUTPUT}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE stdout_text
    ERROR_VARIABLE stderr_text
)
if(NOT status EQUAL 0)
    message(FATAL_ERROR "swarm-benchmark failed: ${status}\nstdout=${stdout_text}\nstderr=${stderr_text}")
endif()
file(READ "${OUTPUT}" csv_text)
if(csv_text MATCHES "not_available")
    if(stderr_text MATCHES "no runtime device" OR stderr_text MATCHES "CPU-only build")
        message(STATUS "skipping: CUDA device unavailable\n${stderr_text}")
        cmake_language(EXIT 77)
    endif()
    message(FATAL_ERROR "CUDA end-to-end reported not_available:\nstdout=${stdout_text}\n${csv_text}")
endif()
if(NOT csv_text MATCHES "end-to-end,gpu,grid,100,")
    message(FATAL_ERROR "no gpu end-to-end row emitted:\nstdout=${stdout_text}\n${csv_text}")
endif()
