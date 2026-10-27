add_library(diag_core STATIC src/diag.c src/safety.c src/mpu6050.c src/loop.c src/session.c)
target_include_directories(diag_core PUBLIC include)
target_compile_options(diag_core PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)
target_link_libraries(diag_core PUBLIC flight_core)

if(NOT CMAKE_CROSSCOMPILING)
    include(FetchContent)
    FetchContent_Declare(unity
        GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
        GIT_TAG v2.6.1
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(unity)

    foreach(name safety messages stream mpu6050 loop session)
        add_executable(test_${name} test/test_${name}.c)
        target_compile_options(test_${name} PRIVATE ${FIRMWARE_WARNINGS} -ffp-contract=off)
        target_link_libraries(test_${name} PRIVATE diag_core unity)
        add_test(NAME ${name} COMMAND test_${name})
    endforeach()
endif()
