# servo.c on the host, against the registers in this directory's stm32f4xx.h.
add_executable(test_servo test_servo.c ../servo.c)
target_include_directories(test_servo PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_compile_options(test_servo PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)
target_link_libraries(test_servo PRIVATE diag_core unity)
add_test(NAME servo COMMAND test_servo)
