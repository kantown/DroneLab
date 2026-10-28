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

# newlib's libm, after flight-core on the link line, for its sinf, atan2f and the rest once an image links
# flight_update.
target_link_libraries(flight_core INTERFACE m)

set(BOARD_GLUE startup.c clock.c timers.c uart.c system.c gpio.c)
set(FIRMWARE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
string(TOUPPER "${CMAKE_BUILD_TYPE}" FIRMWARE_BUILD_TYPE)

# An image from the board glue and its own main, linked with LIBRARIES, the cores under firmware/stm32 it is built
# from named in CORES. DEVICE_INFO's firmware id is core_id.cmake over everything the image is built from: the
# image's own board sources and the board's headers and linker script, its cores' and flight-core's sources, with
# every CMake file that builds them, which pins CMSIS and holds the linker options. The flags are the global ones and
# those of the image and each library linked in. flight-core's own ids leave out a change to the board. The id's text
# goes beside the image as ID_TEXT, for the tools to hold DEVICE_INFO against the last build. NO_PWM adds the checks
# of an image that must never drive PWM (MUST 8).
function(firmware_image image)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "NO_PWM" "ID_TEXT" "CORES;LIBRARIES")
    target_include_directories(${image} SYSTEM PRIVATE
        "${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include"
        "${cmsis_device_f4_SOURCE_DIR}/Include"
    )
    target_compile_options(${image} PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)
    target_compile_definitions(${image} PRIVATE STM32F411xE
        FLIGHT_CORE_ID=${FLIGHT_CORE_ID}u FLIGHT_CORE_SOURCE_ID=${FLIGHT_CORE_SOURCE_ID}u)
    target_link_libraries(${image} PRIVATE ${ARG_LIBRARIES})

    get_target_property(board_sources ${image} SOURCES)
    list(TRANSFORM board_sources PREPEND "${FIRMWARE_ROOT}/stm32/board/")
    set(patterns
        "${FIRMWARE_ROOT}/stm32/CMakeLists.txt" "${FIRMWARE_ROOT}/stm32/CMakePresets.json" "${FIRMWARE_ROOT}/stm32/cmake/*"
        "${FIRMWARE_ROOT}/stm32/board/CMakeLists.txt" "${FIRMWARE_ROOT}/stm32/board/*.h" "${FIRMWARE_ROOT}/stm32/board/*.ld"
        "${FIRMWARE_ROOT}/flight-core/CMakeLists.txt" "${FIRMWARE_ROOT}/flight-core/cmake/*")
    set(tree_patterns
        "${FIRMWARE_ROOT}/flight-core/include/*.c" "${FIRMWARE_ROOT}/flight-core/include/*.h"
        "${FIRMWARE_ROOT}/flight-core/src/*.c" "${FIRMWARE_ROOT}/flight-core/src/*.h")
    foreach(core IN LISTS ARG_CORES)
        list(APPEND patterns "${FIRMWARE_ROOT}/stm32/${core}/CMakeLists.txt")
        list(APPEND tree_patterns "${FIRMWARE_ROOT}/stm32/${core}/include/*.h" "${FIRMWARE_ROOT}/stm32/${core}/src/*.c"
            "${FIRMWARE_ROOT}/stm32/${core}/src/*.h")
    endforeach()
    file(GLOB sources CONFIGURE_DEPENDS RELATIVE "${FIRMWARE_ROOT}" ${patterns} ${board_sources})
    file(GLOB_RECURSE trees CONFIGURE_DEPENDS RELATIVE "${FIRMWARE_ROOT}" ${tree_patterns})
    list(APPEND sources ${trees})
    list(FILTER sources EXCLUDE REGEX "(^|/)\\.")
    list(TRANSFORM sources PREPEND "${FIRMWARE_ROOT}/" OUTPUT_VARIABLE paths)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${paths})
    set(flags "${CMAKE_C_FLAGS} ${CMAKE_C_FLAGS_${FIRMWARE_BUILD_TYPE}} ${CMAKE_EXE_LINKER_FLAGS}")
    foreach(target ${image} ${ARG_LIBRARIES} flight_core)
        string(APPEND flags " ${target}:")
        foreach(property COMPILE_OPTIONS COMPILE_DEFINITIONS INTERFACE_COMPILE_OPTIONS INTERFACE_COMPILE_DEFINITIONS)
            get_target_property(values ${target} ${property})
            if(values)
                list(JOIN values " " values)
                string(APPEND flags " ${values}")
            endif()
        endforeach()
    endforeach()
    string(STRIP "${flags}" flags)
    string(REGEX REPLACE " +" " " flags "${flags}")
    flight_core_id(
        ROOT "${FIRMWARE_ROOT}"
        SOURCES ${sources}
        FLAGS "${flags}"
        COMPILER "${CMAKE_C_COMPILER_ID} ${CMAKE_C_COMPILER_VERSION}"
        TEXT id_text
        CORE_ID firmware_id
        SOURCE_ID firmware_source_id
    )
    file(WRITE "${CMAKE_BINARY_DIR}/${ARG_ID_TEXT}" "${id_text}")
    target_compile_definitions(${image} PRIVATE FIRMWARE_ID=${firmware_id}u)

    target_link_options(${image} PRIVATE "-T${CMAKE_CURRENT_SOURCE_DIR}/f411.ld"
        "-Wl,-Map=$<TARGET_FILE_DIR:${image}>/${image}.map")
    set_target_properties(${image} PROPERTIES
        SUFFIX ".elf"
        LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/f411.ld"
        # Beside core_id.txt, which flight-core writes at the top of the build.
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    )
    add_custom_command(TARGET ${image} POST_BUILD
        COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${image}>" "$<TARGET_FILE_DIR:${image}>/${image}.bin"
    )

    if(ARG_NO_PWM)
        set(no_pwm ON)
    else()
        set(no_pwm OFF)
    endif()
    set(elf_test elf)
    if(NOT image STREQUAL "diag")
        set(elf_test ${image}-elf)
    endif()
    add_test(NAME ${elf_test} COMMAND "${CMAKE_COMMAND}"
        "-DNM=${CMAKE_NM}"
        "-DOBJDUMP=${CMAKE_OBJDUMP}"
        "-DELF=$<TARGET_FILE:${image}>"
        "-DBIN=$<TARGET_FILE_DIR:${image}>/${image}.bin"
        "-DCORE_ID_TEXT=${CMAKE_BINARY_DIR}/core_id.txt"
        "-DFIRMWARE_ID_TEXT=${CMAKE_BINARY_DIR}/${ARG_ID_TEXT}"
        "-DNO_PWM=${no_pwm}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/check_elf.cmake")

    if(ARG_NO_PWM)
        # The C files the image compiles, its libraries' with them, and the board header they share.
        get_target_property(compiled ${image} SOURCES)
        list(APPEND compiled board.h)
        list(TRANSFORM compiled PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/")
        foreach(library ${ARG_LIBRARIES} flight_core)
            get_target_property(library_sources ${library} SOURCES)
            get_target_property(library_dir ${library} SOURCE_DIR)
            list(TRANSFORM library_sources PREPEND "${library_dir}/")
            list(APPEND compiled ${library_sources})
        endforeach()
        list(REMOVE_DUPLICATES compiled)
        list(JOIN compiled "\n" compiled)
        file(WRITE "${CMAKE_BINARY_DIR}/${image}_sources.txt" "${compiled}\n")
        add_test(NAME ${image}-sources COMMAND "${CMAKE_COMMAND}"
            "-DSOURCE_LIST=${CMAKE_BINARY_DIR}/${image}_sources.txt"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/check_sources.cmake")
    endif()
endfunction()

add_executable(diag ${BOARD_GLUE} servo.c i2c.c imu.c main.c)
firmware_image(diag ID_TEXT firmware_id.txt CORES safety diag LIBRARIES diag_core safety_core)

# No servo, I2C or IMU: the board's PWM pin is never configured (MUST 8).
add_executable(hil ${BOARD_GLUE} hil_main.c)
firmware_image(hil NO_PWM ID_TEXT hil_firmware_id.txt CORES safety diag hil LIBRARIES hil_core diag_core safety_core)

add_custom_target(size COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:diag>" "$<TARGET_FILE:hil>" DEPENDS diag hil VERBATIM)
