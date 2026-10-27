cmake_minimum_required(VERSION 3.25)
project(dronelab_stm32 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(FLIGHT_CORE_TESTS OFF)
add_subdirectory(../flight-core flight-core)

enable_testing()

if(CMAKE_CROSSCOMPILING)
    add_subdirectory(board)
endif()
