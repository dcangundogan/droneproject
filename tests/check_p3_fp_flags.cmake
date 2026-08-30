file(READ "${SOURCE_DIR}/CMakeLists.txt" cmake_text)

foreach(required
        "p3_parity_core"
        "/fp:strict"
        "--fmad=false"
        "--prec-div=true"
        "--prec-sqrt=true")
    string(FIND "${cmake_text}" "${required}" required_position)
    if(required_position EQUAL -1)
        message(FATAL_ERROR "missing P3 FP contract: ${required}")
    endif()
endforeach()

if(cmake_text MATCHES
        "target_compile_options\\([ \t\r\n]*swarm_core[^)]*/fp:strict")
    message(FATAL_ERROR "P1 production swarm_core must retain its FP flags")
endif()
