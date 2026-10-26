# Run by CTest: cmake -DSOURCE_DIR=... -DC_COMPILER=... -DWORK_DIR=... -P test_core_id_build.cmake
# Configures a copy of flight-core, so the flags and sources reach the text through the real
# CMakeLists.txt, and an edit can be made without touching the repository.
file(REMOVE_RECURSE "${WORK_DIR}")
file(COPY "${SOURCE_DIR}/CMakeLists.txt" "${SOURCE_DIR}/cmake" "${SOURCE_DIR}/include" "${SOURCE_DIR}/src"
    DESTINATION "${WORK_DIR}/tree")

function(expect_equal actual expected what)
    if(NOT "${actual}" STREQUAL "${expected}")
        message(FATAL_ERROR "${what}: got\n${actual}\nexpected\n${expected}")
    endif()
endfunction()

function(run what)
    execute_process(COMMAND ${ARGN} RESULT_VARIABLE failed OUTPUT_VARIABLE output ERROR_VARIABLE output)
    if(failed)
        message(FATAL_ERROR "${what} failed:\n${output}")
    endif()
endfunction()

# The text the build hashed, configured with these C flags and Debug flags.
function(configured c_flags debug_flags out)
    run("configuring with \"${c_flags}\" and \"${debug_flags}\"" "${CMAKE_COMMAND}" -S "${WORK_DIR}/tree" -B "${WORK_DIR}/build"
        "-DCMAKE_C_COMPILER=${C_COMPILER}" -DCMAKE_BUILD_TYPE=Debug -DFLIGHT_CORE_TESTS=OFF
        "-DCMAKE_C_FLAGS=${c_flags}" "-DCMAKE_C_FLAGS_DEBUG=${debug_flags}")
    file(READ "${WORK_DIR}/build/core_id.txt" text)
    set(${out} "${text}" PARENT_SCOPE)
endfunction()

configured("" "-O1 -g" debug_only)
foreach(path src/.frame.c.swp src/a.c~ src/.DS_Store include/.DS_Store src/.cache/frame.c src/.hidden.c src/notes.txt)
    file(WRITE "${WORK_DIR}/tree/${path}" "static int leftover;\n")
endforeach()
configured("" "-O1 -g" with_leftovers)
expect_equal("${with_leftovers}" "${debug_only}" "the text with editor and Finder files beside the sources")
string(FIND "${debug_only}" "\nflags -O1 -g -" at)
if(at LESS 0)
    message(FATAL_ERROR "the build type's flags lead the flags line:\n${debug_only}")
endif()
# The same sources, so the same sourceId; only the flags line, and so coreId, differs.
string(REPLACE "\nflags -O1 -g " "\nflags -ffast-math " expected "${debug_only}")
configured("-ffast-math" "" c_only)
expect_equal("${c_only}" "${expected}" "CMAKE_C_FLAGS, with no build type flags")
string(REPLACE "\nflags -O1 -g " "\nflags -ffast-math -O1 -g " expected "${debug_only}")
configured("-ffast-math" "-O1 -g" both)
expect_equal("${both}" "${expected}" "CMAKE_C_FLAGS, then the build type's flags")

# An edited source reconfigures the build, which hashes it again.
configured("" "-O1 -g" before)
run("building" "${CMAKE_COMMAND}" --build "${WORK_DIR}/build" --target flight_core)
file(APPEND "${WORK_DIR}/tree/src/frame.c" "\n")
run("building after an edit" "${CMAKE_COMMAND}" --build "${WORK_DIR}/build" --target flight_core)
file(READ "${WORK_DIR}/build/core_id.txt" after)
file(SHA256 "${WORK_DIR}/tree/src/frame.c" edited)
string(REGEX REPLACE "src/frame.c [0-9a-f]+\n" "src/frame.c ${edited}\n" expected "${before}")
expect_equal("${after}" "${expected}" "the text after src/frame.c was edited")

# Any .c or .h under include/ or src/ is library code, however deep.
file(WRITE "${WORK_DIR}/tree/include/flight_core/inline.c" "\n")
file(WRITE "${WORK_DIR}/tree/src/detail/table.h" "\n")
configured("" "-O1 -g" more)
foreach(path include/flight_core/inline.c src/detail/table.h)
    string(FIND "${more}" "${path} " at)
    if(at LESS 0)
        message(FATAL_ERROR "${path} is not hashed:\n${more}")
    endif()
endforeach()
