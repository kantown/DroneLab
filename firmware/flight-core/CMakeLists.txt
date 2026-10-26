cmake_minimum_required(VERSION 3.25)
project(flight_core LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(FLIGHT_CORE_REQUIRE_EMSCRIPTEN AND NOT EMSCRIPTEN)
    message(FATAL_ERROR "wasm preset without the Emscripten toolchain: rm -rf build/wasm, then emcmake cmake --preset wasm")
endif()

set(FLIGHT_CORE_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wdouble-promotion)

add_library(flight_core STATIC src/pid.c src/flight.c src/estimator.c src/geo.c src/mission.c src/position.c src/navigation.c)
target_include_directories(flight_core PUBLIC include)
target_compile_options(flight_core PRIVATE ${FLIGHT_CORE_WARNINGS} -ffp-contract=off)

if(EMSCRIPTEN)
    set(FLIGHT_CORE_WASM_OUT_DIR "${CMAKE_BINARY_DIR}" CACHE PATH "Where flight_core.wasm is written")

    add_executable(flight_core_wasm wasm/bindings.c)
    target_link_libraries(flight_core_wasm PRIVATE flight_core)
    target_compile_options(flight_core_wasm PRIVATE ${FLIGHT_CORE_WARNINGS} -ffp-contract=off)
    target_link_options(flight_core_wasm PRIVATE -sSTANDALONE_WASM=1 --no-entry -sFILESYSTEM=0 -sALLOW_MEMORY_GROWTH=0 -sINITIAL_MEMORY=1048576)
    set_target_properties(flight_core_wasm PROPERTIES
        OUTPUT_NAME flight_core
        SUFFIX ".wasm"
        RUNTIME_OUTPUT_DIRECTORY "${FLIGHT_CORE_WASM_OUT_DIR}"
    )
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
    foreach(name pid flight estimator geo mission navigation position)
        add_executable(test_${name} test/test_${name}.c)
        target_link_libraries(test_${name} PRIVATE flight_core unity)
        add_test(NAME ${name} COMMAND test_${name})
    endforeach()
endif()
