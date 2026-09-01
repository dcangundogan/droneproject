# P5 Task 1. The CUDA end-to-end arm must report a measurement on CUDA
# hardware. A P3-era stub in bench/backend_benchmark.cpp returned
# not_available for end-to-end mode unconditionally, which made every GPU
# throughput row in P4 Block D empty and was invisible in the CSV.
execute_process(
    COMMAND "${BENCHMARK}" --mode end-to-end --backend gpu --search grid
            --drones 100 --samples 20 --warmup 5 --repeats 1 --seed 1001
            --csv "${OUTPUT}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE stdout_text
    ERROR_VARIABLE stderr_text
)
if(NOT status EQUAL 0)
    message(FATAL_ERROR "swarm-benchmark failed: ${status}\n${stderr_text}")
endif()
file(READ "${OUTPUT}" csv_text)
if(csv_text MATCHES "not_available")
    message(FATAL_ERROR "CUDA end-to-end reported not_available:\n${csv_text}")
endif()
if(NOT csv_text MATCHES "end-to-end,gpu,grid,100,")
    message(FATAL_ERROR "no gpu end-to-end row emitted:\n${csv_text}")
endif()
