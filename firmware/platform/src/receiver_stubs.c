/* Receiver functions whose fork implementations are out of scope on BL702 (filled from link errors). */
#include <zephyr/kernel.h>
#include "connection/rssi_scan.h"

/* Receiver self-update over HID: fork/receiver/src/receiver_ram_ota.c and the receiver RAM engine. */

/* Channel RSSI survey needs raw nRF RADIO access. */
void rssi_scan_run_and_print(void)
{
    printk("rssi scan not supported on BL702\n");
}
