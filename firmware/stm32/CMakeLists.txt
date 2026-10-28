cmake_minimum_required(VERSION 3.25)
project(dronelab_stm32 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(FIRMWARE_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wdouble-promotion)

set(FLIGHT_CORE_TESTS OFF)
add_subdirectory(../flight-core flight-core)

enable_testing()

if(NOT CMAKE_CROSSCOMPILING)
    include(FetchContent)
    FetchContent_Declare(unity
        GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
        GIT_TAG v2.6.1
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(unity)
endif()

add_subdirectory(safety)
add_subdirectory(diag)
add_subdirectory(hil)
if(CMAKE_CROSSCOMPILING)
    add_subdirectory(board)
else()
    add_subdirectory(board/test)
endif()
