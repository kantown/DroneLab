cmake_minimum_required(VERSION 3.25)
project(flight_core LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(FLIGHT_CORE_REQUIRE_EMSCRIPTEN AND NOT EMSCRIPTEN)
    message(FATAL_ERROR "wasm preset without the Emscripten toolchain: rm -rf build/wasm, then emcmake cmake --preset wasm")
endif()

set(FLIGHT_CORE_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wdouble-promotion)

add_library(flight_core STATIC src/pid.c src/flight.c src/estimator.c src/geo.c src/mission.c src/position.c src/navigation.c src/frame.c)
target_include_directories(flight_core PUBLIC include)
target_compile_options(flight_core PRIVATE ${FLIGHT_CORE_WARNINGS} -ffp-contract=off)

include(cmake/core_id.cmake)
file(GLOB_RECURSE FLIGHT_CORE_LIBRARY_SOURCES CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
    include/*.c include/*.h src/*.c src/*.h)
# Editors and Finder leave dot-named files and directories beside the sources.
list(FILTER FLIGHT_CORE_LIBRARY_SOURCES EXCLUDE REGEX "(^|/)\\.")
# An edited source changes both ids, so it reconfigures.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${FLIGHT_CORE_LIBRARY_SOURCES})
string(TOUPPER "${CMAKE_BUILD_TYPE}" FLIGHT_CORE_BUILD_TYPE)
get_target_property(FLIGHT_CORE_OPTIONS flight_core COMPILE_OPTIONS)
list(JOIN FLIGHT_CORE_OPTIONS " " FLIGHT_CORE_OPTIONS)
string(STRIP "${CMAKE_C_FLAGS} ${CMAKE_C_FLAGS_${FLIGHT_CORE_BUILD_TYPE}} ${FLIGHT_CORE_OPTIONS}" FLIGHT_CORE_FLAGS)
string(REGEX REPLACE " +" " " FLIGHT_CORE_FLAGS "${FLIGHT_CORE_FLAGS}")
flight_core_id(
    ROOT "${CMAKE_CURRENT_SOURCE_DIR}"
    SOURCES ${FLIGHT_CORE_LIBRARY_SOURCES}
    FLAGS "${FLIGHT_CORE_FLAGS}"
    COMPILER "${CMAKE_C_COMPILER_ID} ${CMAKE_C_COMPILER_VERSION}"
    EMSCRIPTEN "${EMSCRIPTEN_VERSION}"
    TEXT FLIGHT_CORE_ID_TEXT
    CORE_ID FLIGHT_CORE_ID
    SOURCE_ID FLIGHT_CORE_SOURCE_ID
)
# For a firmware that adds flight-core as a subdirectory and names it in its LOG_START.
if(NOT PROJECT_IS_TOP_LEVEL)
    set(FLIGHT_CORE_ID ${FLIGHT_CORE_ID} PARENT_SCOPE)
    set(FLIGHT_CORE_SOURCE_ID ${FLIGHT_CORE_SOURCE_ID} PARENT_SCOPE)
endif()

if(EMSCRIPTEN)
    set(FLIGHT_CORE_WASM_OUT_DIR "${CMAKE_BINARY_DIR}" CACHE PATH "Where flight_core.wasm is written")

    add_executable(flight_core_wasm wasm/bindings.c)
    target_link_libraries(flight_core_wasm PRIVATE flight_core)
    target_compile_options(flight_core_wasm PRIVATE ${FLIGHT_CORE_WARNINGS} -ffp-contract=off)
    target_compile_definitions(flight_core_wasm PRIVATE FLIGHT_CORE_ID=${FLIGHT_CORE_ID}u FLIGHT_CORE_SOURCE_ID=${FLIGHT_CORE_SOURCE_ID}u)
    target_link_options(flight_core_wasm PRIVATE -sSTANDALONE_WASM=1 --no-entry -sFILESYSTEM=0 -sALLOW_MEMORY_GROWTH=0 -sINITIAL_MEMORY=1048576)
    set_target_properties(flight_core_wasm PROPERTIES
        OUTPUT_NAME flight_core
        SUFFIX ".wasm"
        RUNTIME_OUTPUT_DIRECTORY "${FLIGHT_CORE_WASM_OUT_DIR}"
    )
    # Beside the module, so a test can hold it against the sources on disk.
    file(WRITE "${FLIGHT_CORE_WASM_OUT_DIR}/core_id.txt" "${FLIGHT_CORE_ID_TEXT}")
else()
    file(WRITE "${CMAKE_BINARY_DIR}/core_id.txt" "${FLIGHT_CORE_ID_TEXT}")
endif()

option(FLIGHT_CORE_TESTS "Build unit tests" ON)

if(FLIGHT_CORE_TESTS)
    include(FetchContent)
    FetchContent_Declare(unity
        GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
        GIT_TAG v2.6.1
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(unity)

    if(EMSCRIPTEN)
        # Emscripten's test runners are CommonJS; the repo root package.json says "type": "module".
        file(WRITE "${CMAKE_BINARY_DIR}/package.json" "{ \"type\": \"commonjs\" }\n")
    endif()

    enable_testing()
    foreach(name pid flight estimator geo mission navigation position frame)
        add_executable(test_${name} test/test_${name}.c)
        target_link_libraries(test_${name} PRIVATE flight_core unity)
        add_test(NAME ${name} COMMAND test_${name})
    endforeach()

    add_test(NAME core_id COMMAND "${CMAKE_COMMAND}"
        "-DCORE_ID_SCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/cmake/core_id.cmake"
        "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/core_id_test"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/test/test_core_id.cmake")

    # It configures a native copy of the library, which the WASM run would only repeat.
    if(NOT EMSCRIPTEN)
        add_test(NAME core_id_build COMMAND "${CMAKE_COMMAND}"
            "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}"
            "-DC_COMPILER=${CMAKE_C_COMPILER}"
            "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/core_id_build_test"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/test/test_core_id_build.cmake")
    endif()
endif()
