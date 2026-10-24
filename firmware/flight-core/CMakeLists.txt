cmake_minimum_required(VERSION 3.25)
project(flight_core LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(FLIGHT_CORE_REQUIRE_EMSCRIPTEN AND NOT EMSCRIPTEN)
    message(FATAL_ERROR "wasm preset without the Emscripten toolchain: rm -rf build/wasm, then emcmake cmake --preset wasm")
endif()

add_library(flight_core STATIC src/pid.c)
target_include_directories(flight_core PUBLIC include)
target_compile_options(flight_core PRIVATE
    -Wall -Wextra -Wpedantic -Werror
    -Wconversion -Wdouble-promotion
    -ffp-contract=off
)

option(FLIGHT_CORE_TESTS "Build unit tests" ON)

if(FLIGHT_CORE_TESTS)
    include(FetchContent)
    FetchContent_Declare(unity
        GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
        GIT_TAG v2.6.1
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(unity)

    enable_testing()
    add_executable(test_pid test/test_pid.c)
    target_link_libraries(test_pid PRIVATE flight_core unity)
    add_test(NAME pid COMMAND test_pid)
endif()
