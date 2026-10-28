add_library(hil_core STATIC src/hil.c)
target_include_directories(hil_core PUBLIC include)
target_compile_options(hil_core PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)
# diag_core for its loop timing alone.
target_link_libraries(hil_core PUBLIC safety_core diag_core flight_core)

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(test_hil test/test_hil.c)
    target_compile_options(test_hil PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)
    target_link_libraries(test_hil PRIVATE hil_core unity)
    add_test(NAME hil COMMAND test_hil)
endif()
