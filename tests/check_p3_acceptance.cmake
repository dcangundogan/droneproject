# Orchestration gate for scripts/p3_acceptance.ps1.
#
# Drives the script with fake acceptance and forecast commands so the ordering
# and abort rules are proved without spending a real GPU run: N=25 before
# N=100, both before the forecast, and no large cell reached when a small cell
# or the forecast is red. Also proves raw evidence is not overwritten.

if(NOT DEFINED POWERSHELL OR NOT DEFINED SOURCE_DIR OR NOT DEFINED TEST_ROOT)
    message(FATAL_ERROR "POWERSHELL, SOURCE_DIR and TEST_ROOT are required")
endif()

set(root "${TEST_ROOT}/p3-acceptance")
file(REMOVE_RECURSE "${root}")
file(MAKE_DIRECTORY "${root}")

set(log "${root}/calls.log")

# Fake acceptance command: appends its cell to the call log and writes the two
# artifacts the gate checks for. Fails for the cell named in P3_FAIL_DRONES.
file(WRITE "${root}/fake-acceptance.cmd" "@echo off
set DRONES=
set CSV=
set META=
:parse
if \"%~1\"==\"\" goto done
if \"%~1\"==\"--drones\" set DRONES=%~2
if \"%~1\"==\"--csv\" set CSV=%~2
if \"%~1\"==\"--metadata\" set META=%~2
shift
goto parse
:done
>>\"%P3_CALL_LOG%\" echo acceptance %DRONES%
if \"%P3_FAIL_DRONES%\"==\"%DRONES%\" exit /b 1
>\"%CSV%\" echo raw
>\"%META%\" echo {}
exit /b 0
")

# Fake forecast command: records that it ran and honours P3_FAIL_FORECAST.
file(WRITE "${root}/fake-forecast.cmd" "@echo off
set OUT=
:parse
if \"%~1\"==\"\" goto done
if \"%~1\"==\"--out\" set OUT=%~2
shift
goto parse
:done
>>\"%P3_CALL_LOG%\" echo forecast
if \"%P3_FAIL_FORECAST%\"==\"1\" exit /b 1
>\"%OUT%\" echo # forecast
exit /b 0
")

function(run_gate case_name output_root expect_success)
    set(options)
    set(one_value FAIL_DRONES FAIL_FORECAST CONTINUE_LARGE FORECAST_NAME MAXIMUM_N)
    cmake_parse_arguments(ARG "" "${one_value}" "" ${ARGN})
    set(environment "P3_CALL_LOG=${log}")
    if(DEFINED ARG_FAIL_DRONES)
        list(APPEND environment "P3_FAIL_DRONES=${ARG_FAIL_DRONES}")
    endif()
    if(DEFINED ARG_FAIL_FORECAST)
        list(APPEND environment "P3_FAIL_FORECAST=${ARG_FAIL_FORECAST}")
    endif()
    set(extra_flags)
    if(DEFINED ARG_CONTINUE_LARGE)
        set(extra_flags -ContinueLarge)
    endif()
    if(DEFINED ARG_MAXIMUM_N)
        list(APPEND extra_flags -MaximumN ${ARG_MAXIMUM_N})
    endif()
    set(forecast_name "${case_name}")
    if(DEFINED ARG_FORECAST_NAME)
        set(forecast_name "${ARG_FORECAST_NAME}")
    endif()
    file(WRITE "${log}" "")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E env ${environment}
            "${POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
            -File "${SOURCE_DIR}/scripts/p3_acceptance.ps1"
            -OutputRoot "${output_root}"
            -ForecastOut "${root}/${forecast_name}-forecast.md"
            -AcceptanceCommand "${root}/fake-acceptance.cmd"
            -PythonExe "${root}/fake-forecast.cmd"
            -ForecastScript "unused"
            -SkipBuild -SkipTests ${extra_flags}
        WORKING_DIRECTORY "${SOURCE_DIR}"
        RESULT_VARIABLE result
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr
    )
    file(READ "${log}" calls)
    if(expect_success AND NOT result EQUAL 0)
        message(FATAL_ERROR
            "${case_name}: expected success, got ${result}\n${stdout}${stderr}")
    endif()
    if(NOT expect_success AND result EQUAL 0)
        message(FATAL_ERROR "${case_name}: expected failure\n${stdout}")
    endif()
    set(${case_name}_calls "${calls}" PARENT_SCOPE)
    set(${case_name}_output "${stdout}${stderr}" PARENT_SCOPE)
endfunction()

# 1. Happy path: N=25, then N=100, then the forecast, and no large cell.
run_gate(ordered "${root}/raw-ordered" TRUE)
string(REGEX REPLACE "[ \t\r\n]+" " " ordered_flat "${ordered_calls}")
string(STRIP "${ordered_flat}" ordered_flat)
if(NOT ordered_flat STREQUAL "acceptance 25 acceptance 100 forecast")
    message(FATAL_ERROR
        "ordering is wrong; expected 25 then 100 then forecast, got: ${ordered_flat}")
endif()
if(NOT ordered_output MATCHES "stopping before the large cells")
    message(FATAL_ERROR "the gate did not stop before the large cells")
endif()

# 2. A red N=25 stops everything: no N=100, no forecast, no large cell.
run_gate(first_red "${root}/raw-first-red" FALSE FAIL_DRONES 25)
string(REGEX REPLACE "[ \t\r\n]+" " " first_red_flat "${first_red_calls}")
string(STRIP "${first_red_flat}" first_red_flat)
if(NOT first_red_flat STREQUAL "acceptance 25")
    message(FATAL_ERROR
        "a red N=25 did not stop the run; calls were: ${first_red_flat}")
endif()
if(NOT first_red_output MATCHES "NO-GO")
    message(FATAL_ERROR "a red small cell did not record NO-GO")
endif()

# 3. A red N=100 stops before the forecast.
run_gate(second_red "${root}/raw-second-red" FALSE FAIL_DRONES 100)
string(REGEX REPLACE "[ \t\r\n]+" " " second_red_flat "${second_red_calls}")
string(STRIP "${second_red_flat}" second_red_flat)
if(NOT second_red_flat STREQUAL "acceptance 25 acceptance 100")
    message(FATAL_ERROR
        "a red N=100 did not stop before the forecast: ${second_red_flat}")
endif()

# 4. A red forecast blocks the large cells even with -ContinueLarge.
run_gate(bad_forecast "${root}/raw-bad-forecast" FALSE
    FAIL_FORECAST 1 CONTINUE_LARGE 1)
string(REGEX REPLACE "[ \t\r\n]+" " " bad_forecast_flat "${bad_forecast_calls}")
string(STRIP "${bad_forecast_flat}" bad_forecast_flat)
if(NOT bad_forecast_flat STREQUAL "acceptance 25 acceptance 100 forecast")
    message(FATAL_ERROR
        "a red forecast still reached a large cell: ${bad_forecast_flat}")
endif()

# 5. With -ContinueLarge and a green forecast, both large cells run last.
run_gate(large "${root}/raw-large" TRUE CONTINUE_LARGE 1)
string(REGEX REPLACE "[ \t\r\n]+" " " large_flat "${large_calls}")
string(STRIP "${large_flat}" large_flat)
if(NOT large_flat STREQUAL
   "acceptance 25 acceptance 100 forecast acceptance 2000 acceptance 10000")
    message(FATAL_ERROR "large-cell ordering is wrong: ${large_flat}")
endif()

# 6. Existing raw evidence is never overwritten.
run_gate(immutable "${root}/raw-ordered" FALSE)
if(NOT immutable_output MATCHES "immutable")
    message(FATAL_ERROR
        "rerunning over existing raw evidence was not refused:\n${immutable_output}")
endif()

# 7. A second run with the same forecast output reuses the pinned small cells
#    instead of re-measuring them, and reaches the large cells.
# raw-ordered holds only the two small cells, pinned by case 1's forecast.
run_gate(reuse "${root}/raw-ordered" TRUE CONTINUE_LARGE 1
    FORECAST_NAME ordered)
string(REGEX REPLACE "[ \t\r\n]+" " " reuse_flat "${reuse_calls}")
string(STRIP "${reuse_flat}" reuse_flat)
if(NOT reuse_flat STREQUAL "forecast acceptance 2000 acceptance 10000")
    message(FATAL_ERROR
        "a reused run re-measured a small cell or skipped a large one: ${reuse_flat}")
endif()
if(NOT reuse_output MATCHES "reusing measured N=25")
    message(FATAL_ERROR "the gate did not report reusing the pinned cells")
endif()

# 8. Reuse requires the pin to still describe the file on disk.
file(APPEND "${root}/raw-ordered/n-25/parity.csv" "tampered")
run_gate(tampered "${root}/raw-ordered" FALSE CONTINUE_LARGE 1
    FORECAST_NAME ordered)
if(NOT tampered_output MATCHES "immutable")
    message(FATAL_ERROR
        "tampered raw evidence was reused:
${tampered_output}")
endif()

# 9. -MaximumN takes the large cells one at a time.
run_gate(staged "${root}/raw-staged" TRUE CONTINUE_LARGE 1 MAXIMUM_N 2000)
string(REGEX REPLACE "[ \t\r\n]+" " " staged_flat "${staged_calls}")
string(STRIP "${staged_flat}" staged_flat)
if(NOT staged_flat STREQUAL
   "acceptance 25 acceptance 100 forecast acceptance 2000")
    message(FATAL_ERROR "-MaximumN did not stop after N=2000: ${staged_flat}")
endif()
if(NOT staged_output MATCHES "N=10000 not attempted")
    message(FATAL_ERROR "-MaximumN did not report the skipped cell")
endif()

# 10. A forecast output that aliases a raw path is refused before anything runs.
file(WRITE "${log}" "")
execute_process(
    COMMAND "${CMAKE_COMMAND}" -E env "P3_CALL_LOG=${log}"
        "${POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
        -File "${SOURCE_DIR}/scripts/p3_acceptance.ps1"
        -OutputRoot "${root}/raw-alias"
        -ForecastOut "${root}/raw-alias/n-25/parity.csv"
        -AcceptanceCommand "${root}/fake-acceptance.cmd"
        -PythonExe "${root}/fake-forecast.cmd"
        -ForecastScript "unused"
        -SkipBuild -SkipTests
    WORKING_DIRECTORY "${SOURCE_DIR}"
    RESULT_VARIABLE alias_result
    OUTPUT_VARIABLE alias_stdout
    ERROR_VARIABLE alias_stderr
)
if(alias_result EQUAL 0)
    message(FATAL_ERROR "an aliasing forecast path was accepted")
endif()
if(NOT "${alias_stdout}${alias_stderr}" MATCHES "aliases raw evidence")
    message(FATAL_ERROR
        "aliasing was rejected for the wrong reason:\n${alias_stdout}${alias_stderr}")
endif()
file(READ "${log}" alias_calls)
string(STRIP "${alias_calls}" alias_calls)
if(NOT alias_calls STREQUAL "")
    message(FATAL_ERROR "aliasing was detected only after running: ${alias_calls}")
endif()

message(STATUS "p3 acceptance orchestration gate passed")
