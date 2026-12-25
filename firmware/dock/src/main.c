#include "dock.h"
#include "pico/bootrom.h"
#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "tusb.h"

int main(void) {
    board_init_safe();
    dock_init();
    tusb_init();
    watchdog_enable(1000, true);
    uint64_t reboot_at = 0;
    while (true) {
        tud_task();
        dock_task();
        usb_task();
        if (reboot_request) {
            if (!reboot_at) reboot_at = now_us() + 100000;
            if (now_us() >= reboot_at) {
                dock_release();
                tud_disconnect();
                if (reboot_request == ENTER_UF2) reset_usb_boot(0, 0);
                watchdog_reboot(0, 0, 0);
                while (true) tight_loop_contents();
            }
        }
        watchdog_update();
    }
}
