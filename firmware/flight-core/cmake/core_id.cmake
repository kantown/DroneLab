# The two ids a log names its core by, each the first 32 bits of the SHA-256 of a text:
#   sourceId hashes "<path> <sha256-hex of the file>\n" for each SOURCES path, sorted;
#   coreId hashes those lines, then "flags <FLAGS>\n", "compiler <COMPILER>\n" and, with EMSCRIPTEN,
#   "emscripten <EMSCRIPTEN>\n", since the same sources give the same floats only in the same build.
# CMake cannot hash a NUL byte, hence a text and not the bytes of the ids. TEXT receives the text
# coreId hashed, CORE_ID and SOURCE_ID the ids as 0x-prefixed hex.

# A native build passes EMSCRIPTEN empty, which CMake warns of without this policy.
if(POLICY CMP0174)
    cmake_policy(SET CMP0174 NEW)
endif()

function(flight_core_id)
    cmake_parse_arguments(PARSE_ARGV 0 ARG "" "ROOT;FLAGS;COMPILER;EMSCRIPTEN;TEXT;CORE_ID;SOURCE_ID" "SOURCES")
    set(sources ${ARG_SOURCES})
    list(SORT sources)
    set(lines "")
    foreach(path IN LISTS sources)
        file(SHA256 "${ARG_ROOT}/${path}" digest)
        string(APPEND lines "${path} ${digest}\n")
    endforeach()
    set(text "${lines}flags ${ARG_FLAGS}\ncompiler ${ARG_COMPILER}\n")
    if(NOT "${ARG_EMSCRIPTEN}" STREQUAL "")
        string(APPEND text "emscripten ${ARG_EMSCRIPTEN}\n")
    endif()
    string(SHA256 source_digest "${lines}")
    string(SHA256 core_digest "${text}")
    string(SUBSTRING "${source_digest}" 0 8 source_id)
    string(SUBSTRING "${core_digest}" 0 8 core_id)
    set(${ARG_TEXT} "${text}" PARENT_SCOPE)
    set(${ARG_CORE_ID} "0x${core_id}" PARENT_SCOPE)
    set(${ARG_SOURCE_ID} "0x${source_id}" PARENT_SCOPE)
endfunction()
