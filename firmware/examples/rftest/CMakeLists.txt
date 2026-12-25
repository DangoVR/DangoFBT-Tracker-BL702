cmake_minimum_required(VERSION 3.15)

find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

get_filename_component(IOT "$ENV{BL_SDK_BASE}/../bl_iot_sdk/components" ABSOLUTE)
sdk_add_include_directories(./config_file)
sdk_add_include_directories(.)
sdk_add_include_directories(${IOT}/network/lmac154/include)
target_sources(app PRIVATE usb_console.c rf_shim.c)
sdk_add_link_libraries(${IOT}/network/lmac154/lib/liblmac154.a ${IOT}/platform/soc/bl702/bl702_rf/lib/libbl702_rf.a)
sdk_set_main_file(main.c)

project(rftest)
