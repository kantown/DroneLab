# Checks the firmware image without a board: the core boots from the vector table at 0x08000000 (PM0214,
# vector table), whose first two words are the initial stack pointer and the reset vector; LOG_START
# names flight-core by the ids core_id.txt hashes to, and DEVICE_INFO the build by FIRMWARE_ID_TEXT's.
# Then MUST 8: with NO_PWM, the image links none of the servo's code; otherwise the servo's off is main's
# first call, every step applies the core's pulse with nothing that can branch past it, and the apply
# turns the output off through that same call (test_servo checks what the call does). Run with -DNM,
# -DOBJDUMP, -DELF, -DBIN, -DCORE_ID_TEXT, -DFIRMWARE_ID_TEXT and -DNO_PWM.

set(FLASH_START 0x08000000)
set(FLASH_END 0x08080000)

execute_process(COMMAND "${NM}" "${ELF}" OUTPUT_VARIABLE symbols RESULT_VARIABLE status)
if(NOT status EQUAL 0)
    message(FATAL_ERROR "${NM} ${ELF} failed")
endif()

function(symbol name out)
    if(NOT symbols MATCHES "(^|\n)([0-9a-f]+) [A-Za-z] ${name}\n")
        message(FATAL_ERROR "no symbol ${name} in ${ELF}")
    endif()
    set(${out} "0x${CMAKE_MATCH_2}" PARENT_SCOPE)
endfunction()

# The little-endian 32-bit word at `offset` bytes into the image, as 0x-prefixed hex.
function(image_word offset out)
    file(READ "${BIN}" hex OFFSET ${offset} LIMIT 4 HEX)
    string(LENGTH "${hex}" length)
    if(NOT length EQUAL 8)
        message(FATAL_ERROR "${BIN} ends before byte ${offset} + 4")
    endif()
    string(SUBSTRING "${hex}" 0 2 b0)
    string(SUBSTRING "${hex}" 2 2 b1)
    string(SUBSTRING "${hex}" 4 2 b2)
    string(SUBSTRING "${hex}" 6 2 b3)
    set(${out} "0x${b3}${b2}${b1}${b0}" PARENT_SCOPE)
endfunction()

function(expect_equal what actual expected)
    math(EXPR actual "${actual}" OUTPUT_FORMAT HEXADECIMAL)
    math(EXPR expected "${expected}" OUTPUT_FORMAT HEXADECIMAL)
    if(NOT actual STREQUAL expected)
        message(FATAL_ERROR "${what}: ${actual}, expected ${expected}")
    endif()
endfunction()

symbol(vector_table vector_table)
expect_equal("the vector table" ${vector_table} ${FLASH_START})

symbol(_estack stack_top)
image_word(0 initial_sp)
expect_equal("the initial stack pointer" ${initial_sp} ${stack_top})

symbol(Reset_Handler reset_handler)
image_word(4 reset_vector)
# Bit 0 set: the core runs Thumb code only.
math(EXPR thumb_reset_handler "${reset_handler} | 1")
expect_equal("the reset vector" ${reset_vector} ${thumb_reset_handler})
# if() compares decimal numbers.
math(EXPR at "${reset_handler}")
math(EXPR flash_start "${FLASH_START}")
math(EXPR flash_end "${FLASH_END}")
if(at LESS flash_start OR NOT at LESS flash_end)
    message(FATAL_ERROR "the reset handler at ${reset_handler} is not in flash")
endif()

file(READ "${CORE_ID_TEXT}" text)
string(FIND "${text}" "flags " flags_at)
if(flags_at LESS 0)
    message(FATAL_ERROR "${CORE_ID_TEXT} has no flags line")
endif()
string(SUBSTRING "${text}" 0 ${flags_at} lines)
string(SHA256 core_digest "${text}")
string(SHA256 source_digest "${lines}")
string(SUBSTRING "${core_digest}" 0 8 core_id)
string(SUBSTRING "${source_digest}" 0 8 source_id)
file(READ "${FIRMWARE_ID_TEXT}" text)
string(SHA256 firmware_digest "${text}")
string(SUBSTRING "${firmware_digest}" 0 8 firmware_id)

symbol(board_ids board_ids)
math(EXPR ids_offset "${board_ids} - ${FLASH_START}")
math(EXPR source_id_offset "${ids_offset} + 4")
math(EXPR firmware_id_offset "${ids_offset} + 8")
image_word(${ids_offset} image_core_id)
image_word(${source_id_offset} image_source_id)
image_word(${firmware_id_offset} image_firmware_id)
expect_equal("LOG_START's core id" ${image_core_id} 0x${core_id})
expect_equal("LOG_START's source id" ${image_source_id} 0x${source_id})
expect_equal("DEVICE_INFO's firmware id" ${image_firmware_id} 0x${firmware_id})

if(NO_PWM)
    if(symbols MATCHES " [A-Za-z] (board_servo_[A-Za-z0-9_]*)")
        message(FATAL_ERROR "${ELF} links ${CMAKE_MATCH_1}: an image that never drives PWM has no servo code")
    endif()
    message(STATUS "vector table at ${vector_table}, reset vector ${reset_vector}, core id 0x${core_id}, source id 0x${source_id}, firmware id 0x${firmware_id}, no servo code")
    return()
endif()

function(disassembly function out)
    execute_process(COMMAND "${OBJDUMP}" -d --no-show-raw-insn "--disassemble=${function}" "${ELF}"
        OUTPUT_VARIABLE code RESULT_VARIABLE status)
    if(NOT status EQUAL 0)
        message(FATAL_ERROR "${OBJDUMP} --disassemble=${function} ${ELF} failed")
    endif()
    set(${out} "${code}" PARENT_SCOPE)
endfunction()

# The functions `function` calls or branches to, in the order they appear in it.
function(callees function out)
    disassembly(${function} code)
    # A branch within the function names its target as <function+offset>, which this leaves out.
    string(REGEX MATCHALL "\tb[a-z.]*\t[0-9a-f]+ <[A-Za-z_][A-Za-z0-9_]*>" branches "${code}")
    if(NOT branches)
        message(FATAL_ERROR "no calls in ${function}: is it in ${ELF}?")
    endif()
    list(TRANSFORM branches REPLACE ".*<(.*)>" "\\1")
    set(${out} ${branches} PARENT_SCOPE)
endfunction()

callees(main main_calls)
list(GET main_calls 0 first)
if(NOT first STREQUAL "board_servo_off")
    message(FATAL_ERROR "main calls ${first} first, not board_servo_off: PA6 floats until it is driven low")
endif()
foreach(name board_clock_init board_servo_apply)
    if(NOT name IN_LIST main_calls)
        message(FATAL_ERROR "main does not call ${name}")
    endif()
endforeach()
disassembly(main main_code)
string(FIND "${main_code}" "<diag_step>\n" step_at)
string(FIND "${main_code}" "<board_servo_apply>\n" apply_at)
if(step_at LESS 0 OR apply_at LESS step_at)
    message(FATAL_ERROR "main does not apply the servo after diag_step")
endif()
math(EXPR length "${apply_at} - ${step_at}")
string(SUBSTRING "${main_code}" ${step_at} ${length} between)
# A jump, a conditional branch, a compare-and-branch or an IT block; a call (bl) comes back.
string(REGEX MATCH "\t(b(eq|ne|cs|cc|hs|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le|al)?(\\.[nw])?|bx|blx|cbn?z|it[te]*|tb[bh])\t"
    branch "${between}")
if(branch)
    message(FATAL_ERROR "main can skip board_servo_apply in a step:\n${between}")
endif()
callees(board_servo_apply apply_calls)
if(NOT "board_servo_off" IN_LIST apply_calls)
    message(FATAL_ERROR "board_servo_apply does not turn the servo off through board_servo_off")
endif()

message(STATUS "vector table at ${vector_table}, reset vector ${reset_vector}, core id 0x${core_id}, source id 0x${source_id}, firmware id 0x${firmware_id}")
