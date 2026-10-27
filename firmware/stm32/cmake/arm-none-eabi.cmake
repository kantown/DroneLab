# The Arm GNU Toolchain for the STM32F411's Cortex-M4F.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

find_program(ARM_NONE_EABI_GCC arm-none-eabi-gcc)
if(NOT ARM_NONE_EABI_GCC)
    message(FATAL_ERROR "arm-none-eabi-gcc not found. Install the Arm GNU Toolchain: brew install --cask gcc-arm-embedded")
endif()
get_filename_component(ARM_NONE_EABI_BIN "${ARM_NONE_EABI_GCC}" DIRECTORY)

set(CMAKE_C_COMPILER "${ARM_NONE_EABI_GCC}")
set(CMAKE_OBJCOPY "${ARM_NONE_EABI_BIN}/arm-none-eabi-objcopy" CACHE FILEPATH "")
set(CMAKE_SIZE "${ARM_NONE_EABI_BIN}/arm-none-eabi-size" CACHE FILEPATH "")
set(CMAKE_NM "${ARM_NONE_EABI_BIN}/arm-none-eabi-nm" CACHE FILEPATH "")
set(CMAKE_OBJDUMP "${ARM_NONE_EABI_BIN}/arm-none-eabi-objdump" CACHE FILEPATH "")

# A test executable cannot link without the board's startup and linker script.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections")
set(CMAKE_EXE_LINKER_FLAGS_INIT "--specs=nano.specs --specs=nosys.specs -nostartfiles -Wl,--gc-sections")
