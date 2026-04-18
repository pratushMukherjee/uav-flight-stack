# CompilerWarnings.cmake
# Provides fcs_strict_warnings INTERFACE target — link to project targets only,
# never to FetchContent-imported dependencies (e.g., GoogleTest).

add_library(fcs_strict_warnings INTERFACE)

if(MSVC)
    target_compile_options(fcs_strict_warnings INTERFACE /W4 /WX /permissive-)
else()
    target_compile_options(fcs_strict_warnings INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
        -Wshadow
        -Wnon-virtual-dtor
        -Wcast-align
        -Wunused
        -Woverloaded-virtual
        -Wformat=2
        -Wdouble-promotion
        -Wnull-dereference
    )

    # MinGW: suppress noisy stdlib warnings in <random> and <cmath> headers.
    # Keep these at INTERFACE level; no suppressions leak into dependencies.
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND WIN32)
        target_compile_options(fcs_strict_warnings INTERFACE
            -Wno-redundant-decls
        )
    endif()
endif()
