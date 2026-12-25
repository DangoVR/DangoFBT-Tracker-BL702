target extended-remote :3333
monitor halt
set pagination off
break bflb_eflash_loader_usb_recv
commands
silent
printf "recv: len=%d idx=%d busy=%d hs=%d rdy=%d b0=%02x%02x%02x%02x b1=%02x%02x%02x%02x out.xl=%d out.ax=%d\n", g_rx_buf_len, g_rx_buf_index, acm_rx_busy_flag, usb_handshake_flag, usb_acm_ready_flag, g_eflash_loader_readbuf[0][0], g_eflash_loader_readbuf[0][1], g_eflash_loader_readbuf[0][2], g_eflash_loader_readbuf[0][3], g_eflash_loader_readbuf[1][0], g_eflash_loader_readbuf[1][1], g_eflash_loader_readbuf[1][2], g_eflash_loader_readbuf[1][3], g_bl_udc.out_ep[2].xfer_len, g_bl_udc.out_ep[2].actual_xfer_len
continue
end
break bflb_eflash_loader_usb.c:503
commands
silent
printf "  got: len=%d idx=%d\n", g_rx_buf_len, g_rx_buf_index
x/16xb g_eflash_loader_readbuf[g_rx_buf_index]
x/16xb usb_out_buff
continue
end
continue
