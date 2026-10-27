cmake_minimum_required(VERSION 3.25)
project(dronelab_stm32 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(FIRMWARE_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wdouble-promotion)

set(FLIGHT_CORE_TESTS OFF)
add_subdirectory(../flight-core flight-core)

enable_testing()

add_subdirectory(diag)
if(CMAKE_CROSSCOMPILING)
    add_subdirectory(board)
else()
    add_subdirectory(board/test)
endif()
