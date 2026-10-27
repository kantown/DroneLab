include(FetchContent)
# Headers only: SOURCE_SUBDIR names no CMake project, so nothing in them is configured.
FetchContent_Declare(cmsis_core
    GIT_REPOSITORY https://github.com/ARM-software/CMSIS_6.git
    GIT_TAG v6.4.0
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR headers-only
)
FetchContent_Declare(cmsis_device_f4
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-f4.git
    GIT_TAG v2.6.11
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR headers-only
)
FetchContent_MakeAvailable(cmsis_core cmsis_device_f4)

add_executable(diag startup.c clock.c timers.c uart.c system.c gpio.c main.c)
target_include_directories(diag SYSTEM PRIVATE
    "${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include"
    "${cmsis_device_f4_SOURCE_DIR}/Include"
    # The contract description's bytes, generated beside the WASM glue.
    "${CMAKE_SOURCE_DIR}/../flight-core/wasm"
)
target_compile_definitions(diag PRIVATE STM32F411xE
    FLIGHT_CORE_ID=${FLIGHT_CORE_ID}u FLIGHT_CORE_SOURCE_ID=${FLIGHT_CORE_SOURCE_ID}u)
target_compile_options(diag PRIVATE -Wall -Wextra -Wpedantic -Werror -Wconversion -Wdouble-promotion -ffp-contract=off)
target_link_libraries(diag PRIVATE flight_core)
target_link_options(diag PRIVATE "-T${CMAKE_CURRENT_SOURCE_DIR}/f411.ld" "-Wl,-Map=$<TARGET_FILE_DIR:diag>/diag.map")
set_target_properties(diag PROPERTIES
    SUFFIX ".elf"
    LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/f411.ld"
    # Beside core_id.txt, which flight-core writes at the top of the build.
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
)
add_custom_command(TARGET diag POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:diag>" "$<TARGET_FILE_DIR:diag>/diag.bin"
)
add_custom_target(size COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:diag>" DEPENDS diag VERBATIM)

add_test(NAME elf COMMAND "${CMAKE_COMMAND}"
    "-DNM=${CMAKE_NM}"
    "-DELF=$<TARGET_FILE:diag>"
    "-DBIN=$<TARGET_FILE_DIR:diag>/diag.bin"
    "-DCORE_ID_TEXT=${CMAKE_BINARY_DIR}/core_id.txt"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/check_elf.cmake")
