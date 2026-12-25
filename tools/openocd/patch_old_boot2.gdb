# Repair the endpoint registrations of the OLD boot2 (pre-.sdata fix) in RAM so its USB IAP works.
# Use with /tmp/boot2_old/build/build_out/boot2_isp_bl702.elf. One-off validation aid.
target extended-remote :3333
monitor halt
set var cdc_acm_out_ep.ep_addr = 0x02
set var cdc_acm_out_ep.ep_cb = usbd_cdc_acm_bulk_out
set var cdc_acm_in_ep.ep_addr = 0x81
set var cdc_acm_in_ep.ep_cb = usbd_cdc_acm_bulk_in
set var g_usbd_core[0].rx_msg[2].ep = 0x02
set var g_usbd_core[0].rx_msg[2].cb = usbd_cdc_acm_bulk_out
set var g_usbd_core[0].tx_msg[1].ep = 0x81
set var g_usbd_core[0].tx_msg[1].cb = usbd_cdc_acm_bulk_in
set var acm_rx_busy_flag = 0
p/x g_usbd_core[0].rx_msg[2]
p/x g_usbd_core[0].tx_msg[1]
monitor resume
detach
