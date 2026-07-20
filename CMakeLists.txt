cmake_minimum_required(VERSION 3.13)

# Include the Pico SDK
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(stepper C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Initialize the Pico SDK
pico_sdk_init()

## Wiznet Ethernet

# Set ethernet chip
SET(BOARD_NAME BLAH)
set(WIZNET_DIR ${CMAKE_SOURCE_DIR}/libraries/ioLibrary_driver)
set(WIZNET_CHIP W5500)

# Add proper defines
if(${WIZNET_CHIP} STREQUAL W5100S)
    add_definitions(-D_WIZCHIP_=W5100S)
elseif(${WIZNET_CHIP} STREQUAL W5500)
    add_definitions(-D_WIZCHIP_=W5500)
else()
    message(FATAL_ERROR "WIZNET_CHIP is wrong = ${WIZNET_CHIP}")
endif()

# Set the path
if(NOT DEFINED WIZNET_DIR)
    set(WIZNET_DIR ${CMAKE_SOURCE_DIR}/libraries/ioLibrary_driver)
    message(STATUS "WIZNET_DIR = ${WIZNET_DIR}")
endif()

if(NOT DEFINED PORT_DIR)
    set(PORT_DIR ${CMAKE_SOURCE_DIR}/port)
    message(STATUS "PORT_DIR = ${PORT_DIR}")
endif()

add_subdirectory(${CMAKE_SOURCE_DIR}/libraries)
add_subdirectory(${CMAKE_SOURCE_DIR}/port)


# BUILD BINARY 
# Add executable
add_executable(stepper_example
    stepper_example.cpp
    stepgen.cpp
)

# Generate PIO header
pico_generate_pio_header(stepper_example ${CMAKE_CURRENT_LIST_DIR}/stepper.pio)


# Link libraries
target_link_libraries(stepper_example
    pico_stdlib
    hardware_pio
    hardware_clocks
    pico_multicore
    ETHERNET_FILES
    IOLIBRARY_FILES
)

#target_include_directories(stepper_example  port)

# Enable USB output, disable UART output
pico_enable_stdio_usb(stepper_example 0)
pico_enable_stdio_uart(stepper_example 1)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(stepper_example)

