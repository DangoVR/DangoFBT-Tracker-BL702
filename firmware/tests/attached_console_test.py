"""Exercise both sides of the attached console and the actual CherryUSB layouts on the host."""
import os
from pathlib import Path
import subprocess
import tempfile

port = Path(__file__).resolve().parents[1]
usb = Path(os.environ.get("BL_SDK_BASE", port.parent / "bouffalo_sdk")) / "components/usb/cherryusb"
driver = (port / "platform/src/zc_usb.c").read_text()


def section(start, end):
    a = driver.index(start)
    return driver[a:driver.index(end, a)]


# Compile the production functions without the BL702 register access or FreeRTOS scheduler.
model = r"""
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define __PACKED __attribute__((packed))
#define WBVAL(x) ((x)&255), (((x)>>8)&255)
#include "usb_def.h"
#include "usb_cdc.h"
#include "usb_hid.h"
#define ZC_ROLE_RECEIVER 1
#include "zc_link.h"
static uint32_t now;
static uint32_t k_uptime_get_32(void) {return now;}
static unsigned irq_lock(void) {return 0;}
static void irq_unlock(unsigned key) {(void)key;}
static int commands;
static bool blocked, usb_dtr, hid_ops;
static const uint16_t hid_report_desc_len = 39;
static char command[128];
static bool zc_console_enqueue(const char *s) {
    if (blocked) return false;
    assert(strlen(s)<sizeof(command));
    strcpy(command,s);
    ++commands;
    return true;
}
static void zc_console_new_session(void) {}
static void cdc_kick(void) {}
#define ZC_ROLE_TRACKER 1
""" + (port / "platform/src/receiver_serial.c").read_text().replace('#include <zephyr/kernel.h>', '') + section('#define CDC_IN_EP', '/* devices the fork') + section(
    'static uint8_t device_descriptor[18]', 'static const uint8_t device_quality_descriptor') + section(
    'static void build_descriptors(void)', '/* ------------------------------------------------------------------ state') + section(
    '#define TXR_SIZE', 'static TaskHandle_t cdc_task_handle') + section(
    'static struct zc_serial_input input;', 'static void tracker_terminal_service') + section(
    'void zc_console_write(const char *buf, size_t len)\n{', 'static uint32_t txr_free') + r"""
static void layout(bool hid, bool ota, unsigned count, unsigned mask) {
    hid_ops=hid; ota_mode=ota; build_descriptors();
    unsigned size=zc_le16(config_descriptor+2), used=0, interfaces=0, remaining=0;
    assert(size<=sizeof(config_descriptor) && config_descriptor[4]==count);
    for (unsigned i=0; i<size;) {
        const uint8_t *d=config_descriptor+i;
        assert(d[0]>=2 && i+d[0]<=size);
        if (d[1]==4) {
            assert(!remaining && d[2]==interfaces++);
            remaining=d[4];
            if (d[2]==2) assert(d[5]==3 && remaining==(ota ? 2 : 1));
        } else if (d[1]==5) {
            unsigned ep=d[2]&127;
            assert(remaining && ep && ep<8 && !(used&(1u<<ep)));
            --remaining;
            used |= 1u<<ep;
            if (ep==5) assert(d[2]==(ota?5:0x85));
            if (ep==4) assert(d[2]==0x84);
        } else if (d[1]==11) {
            assert(d[2]==interfaces && d[3]==2 && d[4]==2);
        }
        i+=d[0];
    }
    assert(interfaces==count && used==mask && !remaining);
}
static void exchange(bool drop) {
    uint8_t p[4]={0}, a[4]={0};
    zc_serial_ping(12,p);
    if (!p[2]) p[3]=ZC_POWER_CAP;
    assert(p[1]==12 && !zc_serial_offer(4,p,a));
    assert(zc_serial_offer(3,p,a));
    if (!drop) {
        zc_serial_pong(a);
        zc_serial_pong(a); /* duplicate ACK */
    }
}
static void submit_text(const char *s) { zc_serial_rx((const uint8_t*)s,strlen(s)); }
static unsigned drain(char *s) {
    unsigned n=zc_serial_read((uint8_t*)s,512);
    s[n]=0;
    return n;
}
int main(void) {
    layout(false,false,2,14);
    layout(true,false,5,254);
    layout(true,true,3,62);
    layout(true,false,5,254);
    zc_serial_attach(3);
    zc_serial_dtr(true);
    exchange(true); exchange(false); exchange(false);
    char text[513];
    drain(text);
    assert(strstr(text,"Attached"));
    submit_text("InFX\bo\r\n");
    exchange(true);
    assert(!commands);
    blocked=true; exchange(false);
    assert(!commands);
    blocked=false; exchange(false); exchange(false);
    assert(commands==1 && !strcmp(command,"info"));
    submit_text("wom timeout 25\n");
    for (int i=0;i<10;i++) exchange(false);
    assert(commands==2 && !strcmp(command,"wom timeout 25"));
    memset(text,'a',127); text[127]='\n'; text[128]=0;
    submit_text(text);
    for(int i=0;i<66;i++) exchange(false);
    assert(commands==3 && strlen(command)==127);
    memset(text,'x',128); text[128]='\n'; text[129]=0;
    submit_text(text); exchange(false);
    assert(commands==3);
    for(int i=0;i<140;i++) {
        submit_text("battery\n"); exchange(false); exchange(false);
        assert(commands==4+i && !strcmp(command,"battery"));
        drain(text);
    }
    for(unsigned j=0;j<3000;j++) {
        uint8_t r[ZC_SERIAL_RECORD]={0};
        const char output[]="abcdefghij0123456789xyz";
        zc_console_write(output,23);
        unsigned count=0;
        while(zc_serial_record(r)) {
            zc_serial_sent(r);
            if (++count==2) continue; /* lost middle chunk */
            zc_serial_output(3,r); zc_serial_output(3,r);
        }
        assert(count==3 && drain(text)==10 && !memcmp(text,output,10));
        exchange(false);
        while(zc_serial_record(r)) {
            zc_serial_sent(r);
            zc_serial_output(4,r);
            if (r[3]==10) zc_serial_output(3,r); /* the tail arrived before the gap */
        }
        assert(drain(text)==13 && !strcmp(text,output+10));
        exchange(false);
        assert(!zc_serial_pending());
    }
    /* Lose every fifth fragment on the first pass, then retry under
     * backpressure across several window and wire offset wraparounds. */
    for (unsigned round=0; round<50; ++round) {
        char payload[1703], result[sizeof(payload)];
        for (unsigned i=0; i<sizeof(payload); ++i) payload[i]=(char)(i*31u+round);
        zc_console_write(payload,sizeof(payload));
        unsigned read=0;
        for (unsigned pass=0; pass<20 && read<sizeof(result); ++pass) {
            uint8_t r[ZC_SERIAL_RECORD]={0};
            unsigned chunk=0;
            while(zc_serial_record(r)) {
                zc_serial_sent(r);
                if (pass==0 && chunk++%5==0) continue;
                zc_serial_output(3,r);
                zc_serial_output(3,r);
            }
            if (pass==0) {
                assert(!zc_serial_read((uint8_t*)result,63));
                assert(terminal.received==delivered);
            } else {
                /* Partial USB reads force a retry that straddles the window. */
                for (unsigned i=0; i<4; ++i) {
                    unsigned cap=sizeof(result)-read;
                    read+=zc_serial_read((uint8_t*)result+read,cap<63 ? cap : 63);
                }
            }
            exchange(false);
        }
        assert(read==sizeof(payload) && !memcmp(payload,result,sizeof(payload)));
        assert(!zc_serial_pending() && !drain(text));
    }
    zc_serial_attach(3); exchange(false); exchange(false);
    drain(text);
    uint8_t old[ZC_SERIAL_RECORD]={terminal.session,1,0,2,'X','Y'};
    zc_serial_output(3,old); /* unfilled hole must not leak across sessions */
    submit_text("reboot\n");
    zc_serial_disconnect();
    uint8_t p[4]={0}, a[4]={3,6,48,12};
    zc_serial_ping(12,p);
    p[3]=ZC_POWER_CAP;
    assert(!zc_serial_offer(3,p,a));
    assert(!memcmp(a,(uint8_t[]){3,6,48,12},4));
    assert(commands==143);
    zc_serial_attach(3); exchange(false); exchange(false);
    drain(text);
    zc_put16(old+1,0);
    zc_serial_output(3,old);
    assert(!drain(text));
    old[0]=terminal.session;
    old[3]=ZC_SERIAL_BYTES+1;
    zc_serial_output(3,old);
    assert(!drain(text));
    old[3]=1;
    zc_serial_output(3,old);
    assert(drain(text)==1 && text[0]=='X');
    zc_serial_dtr(false);
    assert(!zc_serial_offer(3,p,a));
    zc_serial_dtr(true); exchange(false); exchange(false);
    now+=7000; zc_serial_tick();
    assert(!zc_serial_offer(3,p,a));
    usb_dtr=true; memset(p,0,sizeof(p)); zc_serial_ping(12,p);
    assert(!p[0]);
    puts("Dual CDC, RAM OTA layout, retries, loss, wrap, backpressure and disconnects passed");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "test"
    includes = [port / "platform/include", usb / "common", usb / "class/cdc", usb / "class/hid"]
    subprocess.run(["cc", "-std=c11", "-O1", "-fsanitize=address,undefined",
                    *(f"-I{d}" for d in includes), "-x", "c", "-", "-o", exe],
                   input=model, text=True, check=True)
    subprocess.run([exe], check=True)
