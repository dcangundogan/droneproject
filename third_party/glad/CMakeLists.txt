# Pre-generated GL 4.5 core loader. Vendored rather than generated at configure
# time so the build needs no Python, which tests/check_retirement.cmake audits.
add_library(glad STATIC src/gl.c)
target_include_directories(glad PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
if(UNIX)
    target_link_libraries(glad PUBLIC dl)
endif()
