# Run by CTest: cmake -DCORE_ID_SCRIPT=... -DWORK_DIR=... -P test_core_id.cmake
include("${CORE_ID_SCRIPT}")

file(REMOVE_RECURSE "${WORK_DIR}")
file(WRITE "${WORK_DIR}/src/a.c" "int a(void) { return 1; }\n")
file(WRITE "${WORK_DIR}/include/z/a.h" "int a(void);\n")
set(SOURCES src/a.c include/z/a.h)

function(expect_equal actual expected what)
    if(NOT "${actual}" STREQUAL "${expected}")
        message(FATAL_ERROR "${what}: got\n${actual}\nexpected\n${expected}")
    endif()
endfunction()

function(expect_differ a b what)
    if("${a}" STREQUAL "${b}")
        message(FATAL_ERROR "${what}: both ${a}")
    endif()
endfunction()

function(ids flags compiler emscripten core_out source_out)
    flight_core_id(ROOT "${WORK_DIR}" SOURCES ${SOURCES} FLAGS "${flags}" COMPILER "${compiler}" EMSCRIPTEN "${emscripten}"
        TEXT text CORE_ID core SOURCE_ID source)
    set(${core_out} "${core}" PARENT_SCOPE)
    set(${source_out} "${source}" PARENT_SCOPE)
endfunction()

flight_core_id(ROOT "${WORK_DIR}" SOURCES ${SOURCES} FLAGS "-O3 -ffp-contract=off" COMPILER "Clang 21.0.0" EMSCRIPTEN "6.0.13"
    TEXT text CORE_ID core SOURCE_ID source)
file(SHA256 "${WORK_DIR}/include/z/a.h" header)
file(SHA256 "${WORK_DIR}/src/a.c" body)
set(lines "include/z/a.h ${header}\nsrc/a.c ${body}\n")
expect_equal("${text}" "${lines}flags -O3 -ffp-contract=off\ncompiler Clang 21.0.0\nemscripten 6.0.13\n"
    "the text is the sorted source lines, then the flags, the compiler and Emscripten")
string(SHA256 digest "${text}")
string(SUBSTRING "${digest}" 0 8 digest)
expect_equal("${core}" "0x${digest}" "coreId is the first 32 bits of the text's SHA-256")
string(SHA256 digest "${lines}")
string(SUBSTRING "${digest}" 0 8 digest)
expect_equal("${source}" "0x${digest}" "sourceId is the first 32 bits of the source lines' SHA-256")

flight_core_id(ROOT "${WORK_DIR}" SOURCES ${SOURCES} FLAGS "-O3 -ffp-contract=off" COMPILER "Clang 21.0.0" EMSCRIPTEN ""
    TEXT native_text CORE_ID native_core SOURCE_ID native_source)
expect_equal("${native_text}" "${lines}flags -O3 -ffp-contract=off\ncompiler Clang 21.0.0\n" "a native build's text, with no Emscripten line")
expect_differ("${native_core}" "${core}" "coreId without the Emscripten line")
expect_equal("${native_source}" "${source}" "sourceId without the Emscripten line")
ids("-O3 -ffp-contract=on" "Clang 21.0.0" "6.0.13" flags_core flags_source)
expect_differ("${flags_core}" "${core}" "coreId under another flag string")
expect_equal("${flags_source}" "${source}" "sourceId under another flag string")
ids("-O3 -ffp-contract=off" "Clang 21.0.1" "6.0.13" compiler_core compiler_source)
expect_differ("${compiler_core}" "${core}" "coreId under another compiler version")
expect_equal("${compiler_source}" "${source}" "sourceId under another compiler version")
ids("-O3 -ffp-contract=off" "Clang 21.0.0" "6.0.14" emscripten_core emscripten_source)
expect_differ("${emscripten_core}" "${core}" "coreId under another Emscripten version")
expect_equal("${emscripten_source}" "${source}" "sourceId under another Emscripten version")

file(APPEND "${WORK_DIR}/src/a.c" "\n")
ids("-O3 -ffp-contract=off" "Clang 21.0.0" "6.0.13" edited_core edited_source)
expect_differ("${edited_core}" "${core}" "coreId after a source edit")
expect_differ("${edited_source}" "${source}" "sourceId after a source edit")
