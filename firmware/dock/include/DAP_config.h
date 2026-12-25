#pragma once
#include "cmsis_compiler.h"

#define CPU_CLOCK 150000000u
#define IO_PORT_WRITE_CYCLES 2u
#define DAP_SWD 1
#define DAP_JTAG 0
#define DAP_DEFAULT_PORT 1
#define DAP_DEFAULT_SWJ_CLOCK 100000u
#define DAP_PACKET_SIZE 64
#define DAP_PACKET_COUNT 1
#define SWO_UART 0
#define SWO_MANCHESTER 0
#define SWO_STREAM 0
#define TIMESTAMP_CLOCK 0
#define DAP_UART 0
#define DAP_UART_USB_COM_PORT 0
#define TARGET_FIXED 0

// USB supplies identity. No dedicated reset, JTAG, trace or UART pins.
#define DAP_GetVendorString(s) 0
#define DAP_GetProductString(s) 0
#define DAP_GetSerNumString(s) 0
#define DAP_GetTargetDeviceVendorString(s) 0
#define DAP_GetTargetDeviceNameString(s) 0
#define DAP_GetTargetBoardVendorString(s) 0
#define DAP_GetTargetBoardNameString(s) 0
#define DAP_GetProductFirmwareVersionString(s) 0
#define DAP_SETUP()
#define PORT_SWD_SETUP() wire_connect()
#define PORT_OFF() wire_off()
#define LED_CONNECTED_OUT(v)
#define LED_RUNNING_OUT(v)
#define TIMESTAMP_GET() 0
#define RESET_TARGET() 0
#define PIN_TDI_IN() 0
#define PIN_TDO_IN() 0
#define PIN_nTRST_IN() 1
#define PIN_nRESET_IN() 1
#define PIN_TDI_OUT(v)
#define PIN_nTRST_OUT(v)
#define PIN_nRESET_OUT(v)

// SWJ_Pins is handled directly by the USB adapter. PIO switches direction
// in the preamble of each SWD_Sequence.
#define PIN_SWCLK_TCK_IN() 0
#define PIN_SWCLK_TCK_SET()
#define PIN_SWCLK_TCK_CLR()
#define PIN_SWDIO_TMS_IN() 0
#define PIN_SWDIO_TMS_SET()
#define PIN_SWDIO_TMS_CLR()
#define PIN_SWDIO_OUT_ENABLE()
#define PIN_SWDIO_OUT_DISABLE()
void wire_connect(void);
void wire_off(void);
