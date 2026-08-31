if(NOT DEFINED POWERSHELL OR NOT DEFINED DRONE_SIM OR
   NOT DEFINED SOURCE_DIR OR NOT DEFINED TEST_ROOT)
    message(FATAL_ERROR "POWERSHELL, DRONE_SIM, SOURCE_DIR, and TEST_ROOT are required")
endif()

set(output_root "${TEST_ROOT}/p2-batch")
file(REMOVE_RECURSE "${output_root}")
execute_process(
    COMMAND "${POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
        -File "${SOURCE_DIR}/scripts/run_experiments.ps1"
        -Executable "${DRONE_SIM}" -OutputRoot "${output_root}"
        -SimDuration 0.10 -MetricsPeriod 0.05
    RESULT_VARIABLE result
    OUTPUT_VARIABLE stdout
    ERROR_VARIABLE stderr
)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "batch failed (${result})\nstdout=${stdout}\nstderr=${stderr}")
endif()

set(index "${output_root}/index.csv")
if(NOT EXISTS "${index}")
    message(FATAL_ERROR "batch did not create index.csv")
endif()
file(STRINGS "${index}" index_lines)
file(READ "${index}" index_contents)
if(NOT index_contents MATCHES "requested_backend")
    message(FATAL_ERROR "P2 index does not distinguish requested and resolved backend")
endif()
list(LENGTH index_lines index_line_count)
if(NOT index_line_count EQUAL 7)
    message(FATAL_ERROR "expected header plus six cells, found ${index_line_count} lines")
endif()
file(GLOB_RECURSE metrics "${output_root}/*.csv")
list(REMOVE_ITEM metrics "${index}" "${output_root}/raw-manifest.csv")
list(LENGTH metrics metrics_count)
if(NOT metrics_count EQUAL 6)
    message(FATAL_ERROR "expected six raw CSV files, found ${metrics_count}")
endif()
file(GLOB_RECURSE manifests "${output_root}/*.metadata.json")
list(LENGTH manifests manifest_count)
if(NOT manifest_count EQUAL 6)
    message(FATAL_ERROR "expected six manifests, found ${manifest_count}")
endif()

set(collision_root "${TEST_ROOT}/p2-batch-resolved-collision")
file(REMOVE_RECURSE "${collision_root}")
execute_process(
    COMMAND "${POWERSHELL}" -NoProfile -ExecutionPolicy Bypass -Command
        "& '${SOURCE_DIR}/scripts/run_experiments.ps1' -Executable '${DRONE_SIM}' -OutputRoot '${collision_root}' -Backends @('cpu','auto') -Seeds 42 -DroneCounts 3 -Scenarios none -SimDuration 0.10 -MetricsPeriod 0.05"
    RESULT_VARIABLE collision_result
    OUTPUT_VARIABLE collision_stdout
    ERROR_VARIABLE collision_stderr
)
if(collision_result EQUAL 0)
    message(FATAL_ERROR "cpu+auto matrix did not reject a resolved run-id collision")
endif()
if(NOT "${collision_stdout}${collision_stderr}" MATCHES "Duplicate resolved run ID")
    message(FATAL_ERROR
        "cpu+auto collision did not report the resolved run ID\n"
        "stdout=${collision_stdout}\nstderr=${collision_stderr}")
endif()
