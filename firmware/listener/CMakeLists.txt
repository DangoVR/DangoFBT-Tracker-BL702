cmake_minimum_required(VERSION 3.15)
find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

get_filename_component(IOT "$ENV{BL_SDK_BASE}/../bl_iot_sdk/components" ABSOLUTE)
set(PROBE ${CMAKE_CURRENT_LIST_DIR}/../examples/rftest)
string(TOUPPER "${LISTENER_RECEIVER}" receiver)
string(LENGTH "${receiver}" addr_len)
if(NOT addr_len EQUAL 12 OR NOT receiver MATCHES "^C000[0-9A-F]+$")
  message(FATAL_ERROR "LISTENER_RECEIVER must be a C000-prefixed 12-digit receiver address")
endif()
string(SUBSTRING "${receiver}" 4 8 network)
sdk_add_compile_definitions(-DLISTENER_NETWORK=0x${network}u -DLISTENER_ADDRESS="${receiver}")
sdk_add_include_directories(${PROBE}/config_file ${PROBE} ../platform/include
                            ${IOT}/network/lmac154/include)
target_sources(app PRIVATE ${PROBE}/usb_console.c ../platform/src/rf_shim.c)
target_compile_definitions(app PRIVATE USB_CONSOLE_PRODUCT="DangoFBT Listener BL702")
sdk_add_link_libraries(${IOT}/network/lmac154/lib/liblmac154.a
                       ${IOT}/platform/soc/bl702/bl702_rf/lib/libbl702_rf.a)
sdk_set_main_file(main.c)
project(dangofbt_listener)
add_custom_command(TARGET combine POST_BUILD COMMAND python3
  ${CMAKE_CURRENT_LIST_DIR}/../../tools/uf2.py "${BIN_FILE}" VERBATIM)
