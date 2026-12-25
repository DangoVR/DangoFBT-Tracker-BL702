cmake_minimum_required(VERSION 3.15)

find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

sdk_add_include_directories(./config_file)
sdk_add_include_directories(.)
target_sources(app PRIVATE usb_console.c)
if(DEFINED ENV{M0PROBE_JTAG_SAFE})
    sdk_add_compile_definitions(-DM0PROBE_JTAG_SAFE)
endif()
sdk_set_main_file(main.c)

project(m0probe)
