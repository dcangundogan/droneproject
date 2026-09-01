# P5 Task 1b regression guard. measure_end_to_end_repeat used to ignore the
# requested drone::BackendKind entirely: the "gpu" row in --mode end-to-end
# was the CPU path measured a second time and relabelled. That bug produces
# CPU and GPU end-to-end means that agree to within a few percent at every N;
# it does NOT produce not_available, so the check in
# check_p5_benchmark_cuda.cmake cannot catch it.
#
# This check runs both backends end-to-end in one process at N=2000 and
# asserts the GPU aggregate mean is meaningfully below the CPU aggregate
# mean (gpu_mean < 0.9 * cpu_mean). A mislabelled/identical measurement
# produces a ratio of about 1.0 and fails this bound.
#
# Exits with 77 (registered as SKIP_RETURN_CODE) when no CUDA device is
# present, matching check_p5_benchmark_cuda.cmake and
# tests/check_p3_cuda_runner.cmake.
#
# Note: CMake's string(REGEX) engine does not support {n} interval
# quantifiers, so digit counts below are spelled out with repeated
# [0-9] classes rather than [0-9]{n}.

if(NOT DEFINED BENCHMARK OR NOT DEFINED OUTPUT)
    message(FATAL_ERROR "BENCHMARK and OUTPUT are required")
endif()

execute_process(
    COMMAND "${BENCHMARK}" --mode end-to-end --backend all --search grid
            --drones 2000 --samples 30 --warmup 5 --repeats 3 --seed 2002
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

if(NOT csv_text MATCHES "end-to-end,cpu,grid,2000,[0-9]+,aggregate,[0-9]+,[0-9]+,[0-9.]+,([0-9]+\\.[0-9]+),")
    message(FATAL_ERROR "no cpu end-to-end aggregate row found:\nstdout=${stdout_text}\n${csv_text}")
endif()
set(cpu_mean "${CMAKE_MATCH_1}")

if(NOT csv_text MATCHES "end-to-end,gpu,grid,2000,[0-9]+,aggregate,[0-9]+,[0-9]+,[0-9.]+,([0-9]+\\.[0-9]+),")
    message(FATAL_ERROR "no gpu end-to-end aggregate row found:\nstdout=${stdout_text}\n${csv_text}")
endif()
set(gpu_mean "${CMAKE_MATCH_1}")

# Truncate each mean to 3 fractional digits (microsecond precision is more
# than enough for a 10% threshold check) and scale to an integer so the
# comparison can use math(EXPR) instead of CMake's limited float support.
string(REGEX REPLACE "^([0-9]+\\.[0-9][0-9][0-9]).*" "\\1" cpu_trunc "${cpu_mean}")
string(REGEX REPLACE "^([0-9]+\\.[0-9][0-9][0-9]).*" "\\1" gpu_trunc "${gpu_mean}")
string(REPLACE "." "" cpu_scaled "${cpu_trunc}")
string(REPLACE "." "" gpu_scaled "${gpu_trunc}")
# Strip leading zeros so math(EXPR) does not mis-parse the literal as octal.
string(REGEX REPLACE "^0+([0-9])" "\\1" cpu_scaled "${cpu_scaled}")
string(REGEX REPLACE "^0+([0-9])" "\\1" gpu_scaled "${gpu_scaled}")

math(EXPR threshold_scaled "(${cpu_scaled} * 9) / 10" OUTPUT_FORMAT DECIMAL)

message(STATUS "p5 end-to-end speedup check: cpu_mean=${cpu_mean} ms gpu_mean=${gpu_mean} ms "
    "(scaled cpu=${cpu_scaled} gpu=${gpu_scaled} threshold=${threshold_scaled})")

if(NOT gpu_scaled LESS threshold_scaled)
    message(FATAL_ERROR
        "GPU end-to-end mean (${gpu_mean} ms) is not below 0.9x the CPU "
        "end-to-end mean (${cpu_mean} ms) at N=2000 -- the backends are not "
        "distinguishable, which is exactly the mislabelling bug this check "
        "exists to catch.\n${csv_text}")
endif()
