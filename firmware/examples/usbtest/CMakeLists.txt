cmake_minimum_required(VERSION 3.15)

find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

sdk_add_include_directories(.)
sdk_add_compile_definitions(-DCONFIG_USB_V1_TRACE)
sdk_set_main_file(main.c)

project(usbtest)
