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

add_executable(diag startup.c clock.c timers.c uart.c system.c gpio.c servo.c i2c.c imu.c main.c)
target_include_directories(diag SYSTEM PRIVATE
    "${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include"
    "${cmsis_device_f4_SOURCE_DIR}/Include"
)
target_compile_options(diag PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)

# DEVICE_INFO's firmware id: core_id.cmake over everything the image is built from, flight-core's sources with the
# board's and the diag core's, and the flags. flight-core's own ids leave out a change to the board.
set(FIRMWARE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
file(GLOB_RECURSE FIRMWARE_SOURCES CONFIGURE_DEPENDS RELATIVE "${FIRMWARE_ROOT}"
    "${FIRMWARE_ROOT}/stm32/board/*.c" "${FIRMWARE_ROOT}/stm32/board/*.h" "${FIRMWARE_ROOT}/stm32/board/*.ld"
    "${FIRMWARE_ROOT}/stm32/diag/include/*.h" "${FIRMWARE_ROOT}/stm32/diag/src/*.c" "${FIRMWARE_ROOT}/stm32/diag/src/*.h"
    "${FIRMWARE_ROOT}/flight-core/include/*.c" "${FIRMWARE_ROOT}/flight-core/include/*.h"
    "${FIRMWARE_ROOT}/flight-core/src/*.c" "${FIRMWARE_ROOT}/flight-core/src/*.h")
list(FILTER FIRMWARE_SOURCES EXCLUDE REGEX "(^|/)\\.")
list(TRANSFORM FIRMWARE_SOURCES PREPEND "${FIRMWARE_ROOT}/" OUTPUT_VARIABLE FIRMWARE_SOURCE_PATHS)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${FIRMWARE_SOURCE_PATHS})
string(TOUPPER "${CMAKE_BUILD_TYPE}" FIRMWARE_BUILD_TYPE)
get_target_property(FIRMWARE_OPTIONS diag COMPILE_OPTIONS)
list(JOIN FIRMWARE_OPTIONS " " FIRMWARE_OPTIONS)
string(STRIP "${CMAKE_C_FLAGS} ${CMAKE_C_FLAGS_${FIRMWARE_BUILD_TYPE}} ${FIRMWARE_OPTIONS} ${CMAKE_EXE_LINKER_FLAGS}"
    FIRMWARE_FLAGS)
string(REGEX REPLACE " +" " " FIRMWARE_FLAGS "${FIRMWARE_FLAGS}")
flight_core_id(
    ROOT "${FIRMWARE_ROOT}"
    SOURCES ${FIRMWARE_SOURCES}
    FLAGS "${FIRMWARE_FLAGS}"
    COMPILER "${CMAKE_C_COMPILER_ID} ${CMAKE_C_COMPILER_VERSION}"
    TEXT FIRMWARE_ID_TEXT
    CORE_ID FIRMWARE_ID
    SOURCE_ID FIRMWARE_SOURCE_ID
)
# Beside the image, for board:smoke to hold DEVICE_INFO against the last build.
file(WRITE "${CMAKE_BINARY_DIR}/firmware_id.txt" "${FIRMWARE_ID_TEXT}")

target_compile_definitions(diag PRIVATE STM32F411xE
    FLIGHT_CORE_ID=${FLIGHT_CORE_ID}u FLIGHT_CORE_SOURCE_ID=${FLIGHT_CORE_SOURCE_ID}u FIRMWARE_ID=${FIRMWARE_ID}u)
target_link_libraries(diag PRIVATE diag_core)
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
    "-DOBJDUMP=${CMAKE_OBJDUMP}"
    "-DELF=$<TARGET_FILE:diag>"
    "-DBIN=$<TARGET_FILE_DIR:diag>/diag.bin"
    "-DCORE_ID_TEXT=${CMAKE_BINARY_DIR}/core_id.txt"
    "-DFIRMWARE_ID_TEXT=${CMAKE_BINARY_DIR}/firmware_id.txt"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/check_elf.cmake")
