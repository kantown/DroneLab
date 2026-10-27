# Checks the firmware image without a board: the core boots from the vector table at 0x08000000 (PM0214,
# vector table), whose first two words are the initial stack pointer and the reset vector, and LOG_START
# names flight-core by the ids core_id.txt hashes to. Run with -DNM, -DELF, -DBIN and -DCORE_ID_TEXT.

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

symbol(board_ids board_ids)
math(EXPR ids_offset "${board_ids} - ${FLASH_START}")
math(EXPR source_id_offset "${ids_offset} + 4")
image_word(${ids_offset} image_core_id)
image_word(${source_id_offset} image_source_id)
expect_equal("LOG_START's core id" ${image_core_id} 0x${core_id})
expect_equal("LOG_START's source id" ${image_source_id} 0x${source_id})

message(STATUS "vector table at ${vector_table}, reset vector ${reset_vector}, core id 0x${core_id}, source id 0x${source_id}")
