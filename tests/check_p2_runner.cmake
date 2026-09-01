if(NOT DEFINED DRONE_SIM OR NOT DEFINED TEST_ROOT)
    message(FATAL_ERROR "DRONE_SIM and TEST_ROOT are required")
endif()

set(run_root "${TEST_ROOT}/p2-runner")
file(REMOVE_RECURSE "${run_root}")
file(MAKE_DIRECTORY "${run_root}")

function(run_cell name seed)
    set(csv "${run_root}/${name}.csv")
    set(meta "${csv}.metadata.json")
    execute_process(
        COMMAND "${DRONE_SIM}" --backend cpu --headless --drones 3
            --sim-duration 0.10 --seed "${seed}" --scenario none
            --metrics "${csv}" --no-websocket
        RESULT_VARIABLE result
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr
    )
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "${name} failed (${result})\nstdout=${stdout}\nstderr=${stderr}")
    endif()
    if(NOT EXISTS "${csv}" OR NOT EXISTS "${meta}")
        message(FATAL_ERROR "${name} did not create CSV and metadata")
    endif()
    file(READ "${csv}" contents)
    if(NOT contents MATCHES ",0\\.1,0\\.1,")
        message(FATAL_ERROR "${name} has no exact final 0.1-second row")
    endif()
    if(NOT contents MATCHES "p4-v1,backend-cpu_n-3_scenario-none_seed-${seed},${seed},cpu,grid,3,none,")
        message(FATAL_ERROR "${name} raw identity does not use the canonical run id")
    endif()
    file(READ "${meta}" metadata)
    if(NOT metadata MATCHES "\"run_id\": \"backend-cpu_n-3_scenario-none_seed-${seed}\"")
        message(FATAL_ERROR "${name} manifest has no canonical run id")
    endif()
    set(${name}_contents "${contents}" PARENT_SCOPE)
endfunction()

run_cell(seed42_a 42)
run_cell(seed42_b 42)
run_cell(seed7 7)

if(NOT seed42_a_contents STREQUAL seed42_b_contents)
    message(FATAL_ERROR "equal configuration and seed did not produce byte-identical CSV")
endif()
if(seed42_a_contents STREQUAL seed7_contents)
    message(FATAL_ERROR "non-42 seed did not change raw metrics")
endif()
