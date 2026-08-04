if(NOT DEFINED SOURCE_DIR)
    message(FATAL_ERROR "SOURCE_DIR is required")
endif()

set(expected_python_files
    "benchmark/plot_results.py"
    "scripts/diff_recordings.py"
    "scripts/export_golden_traces.py"
)

set(python_files)
foreach(directory IN ITEMS benchmark bench scripts src paralleldrone)
    if(EXISTS "${SOURCE_DIR}/${directory}")
        file(GLOB_RECURSE found_python_files
            RELATIVE "${SOURCE_DIR}"
            "${SOURCE_DIR}/${directory}/*.py"
        )
        list(APPEND python_files ${found_python_files})
    endif()
endforeach()
list(SORT python_files)

if(NOT python_files STREQUAL expected_python_files)
    message(FATAL_ERROR
        "Phase 7 permits Python only for plotting, recording comparison, and "
        "golden-trace export. Found: ${python_files}"
    )
endif()

file(READ "${SOURCE_DIR}/scripts/export_golden_traces.py" exporter)
string(FIND "${exporter}"
    "86527bb8e6ab3185ac7fe30a4d0958eef569f313"
    oracle_revision_offset
)
if(oracle_revision_offset EQUAL -1)
    message(FATAL_ERROR "Golden-trace exporter is not pinned to the retired Python oracle")
endif()

foreach(retired_directory IN ITEMS paralleldrone python simulation)
    if(EXISTS "${SOURCE_DIR}/${retired_directory}")
        message(FATAL_ERROR "Retired Python engine directory still exists: ${retired_directory}")
    endif()
endforeach()
