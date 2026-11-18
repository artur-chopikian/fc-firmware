cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME fc-firmware)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        Core/Inc/imu.h
        Core/Src/imu.c
        Core/Inc/crsf.h
        Core/Src/crsf.c
        Core/Inc/motors.h
        Core/Src/motors.c
        Core/Inc/arming.h
        Core/Src/arming.c
        Core/Inc/dshot.h
        Core/Src/dshot.c
        Core/Inc/usb_tx.h
        Core/Src/usb_tx.c
        Core/Inc/blackbox.h
        Core/Src/blackbox.c
        Core/Inc/attitude.h
        Core/Src/attitude.c
        Core/Inc/mixer.h
        Core/Src/mixer.c
        Core/Inc/pid.h
        Core/Src/pid.c
        Core/Inc/notch.h
        Core/Src/notch.c
        Core/Inc/angle.h
        Core/Src/angle.c
        Core/Inc/sdcard.h
        Core/Src/sdcard.c
        Core/Inc/sdlog.h
        Core/Src/sdlog.c
        Core/Inc/usb_mode.h
        Core/Src/usb_mode.c
        Core/Inc/battery.h
        Core/Src/battery.c
        lib/usb_msc/usbd_msc.c
        lib/usb_msc/usbd_msc_bot.c
        lib/usb_msc/usbd_msc_data.c
        lib/usb_msc/usbd_msc_scsi.c
        lib/fatfs/ff.c
        lib/fatfs/option/unicode.c
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    lib/fatfs
    lib/usb_msc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    MSC_MEDIA_PACKET=8192 # USB storage: 16 sectors per SD read instead of 1
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

# STM32_Programmer_CLI chokes on the ELF's RAM segments over DFU, so flash a raw image instead
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
                $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
                $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
)
