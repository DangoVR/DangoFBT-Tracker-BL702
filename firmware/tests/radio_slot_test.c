/* cc -std=c11 -Ifirmware/platform/include firmware/tests/radio_slot_test.c -o /tmp/radio-slot */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "zc_wire.h"
#include "zc_slot.h"
#include "zc_link.h"

/* Production scheduling, with a virtual wrapping clock and task notifications. */
#define ZC_SLOT_UNIT 1
#define CONFIG_CONNECTION_TDMA 1
#define TDMA_PING_TXN_TICKS 72
#define PING_INTERVAL_MS 1000
#define ARG_UNUSED(x) (void)(x)
#define MAX(a,b) ((a)>(b)?(a):(b))
#define MIN(a,b) ((a)<(b)?(a):(b))
#define printk(...) (void)0
#define LOG_INF(...) (void)0
#define LOG_WRN(...) (void)0
#define led_request_event(...) (void)0
#define K_USEC(n) (n)
#define pdTRUE 1

typedef unsigned atomic_t, atomic_val_t, TickType_t;
#define atomic_get(p) (*(p))
#define atomic_set(p,v) (*(p)=(v))
static unsigned irq_lock(void) { return 0; }
static void irq_unlock(unsigned k) { (void)k; }
static uint64_t us;
static bool synced = true, notify, cancel_on_block;
static uint32_t offset, age;
static int32_t skew;
static int staged, started;
static uint64_t k_ticks_to_us_floor64(uint64_t n) {return n*15625/512;}
static uint64_t net_ticks_to_us_ceil64(uint32_t n) {return ((uint64_t)n*15625+511)/512;}
static uint32_t net_ticks_to_ms_floor32(uint32_t n) {return n*1000u/32768;}
static uint32_t net_ticks_to_ms_ceil32(uint32_t n) {return (n*1000u+32767)/32768;}
static void k_sleep(uint64_t n) {us+=n;}
static void k_busy_wait(uint32_t n) {us+=n;}
static uint64_t zc_time_us(void) {return us++;}
void connection_tracker_event_wake(void) {notify=true;}
static int ulTaskNotifyTake(int clear,unsigned ticks)
{
    assert(clear);
    if (cancel_on_block && ticks) { cancel_on_block=false; zc_slot_cancel(); }
    if (notify) { notify=false; return 1; }
    us+=100*ticks;
    return 0;
}
struct esb_network_clock { int32_t skew_ppb; uint32_t receiver_ticks; uint64_t local_kernel_ticks; int64_t sync_age_ms; };
static bool esb_get_network_clock(struct esb_network_clock *c)
{
    uint64_t l=us*512/15625;
    *c=(struct esb_network_clock){skew,(uint32_t)l+offset,l,age};
    return synced;
}
static int64_t esb_get_sync_age_ms(void) {return synced?(int64_t)age:-1;}
uint8_t zc_data_id(void) {return 0;}
int zc_radio_stage(uint8_t pipe,const uint8_t *b,uint8_t n) { assert(pipe==1 && b && n); staged++;return 0; }
int zc_radio_kick(uint8_t pipe,uint8_t n,uint32_t latest)
{
    assert(pipe==1 && n);
    if ((int32_t)((uint32_t)us-latest)>0) return -EAGAIN;
    started++;
    return 0;
}
#include "../fork/tracker/src/connection/tdma.c"

static double enumerate(unsigned slots,unsigned width,double expected)
{
    unsigned ft=slots*width,period=32768/ft;
    for (unsigned id=0;id<slots;id++) {
        struct tdma_config c={.slot_index=id,.slot_ticks=width,.total_slots=slots,.frame_ticks=ft};
        unsigned count=0;
        for (unsigned frame=period;frame<2*period;frame++) {
            bool own, reserved=false;
            /* Independent interval enumeration, including guards that cross a frame boundary. */
            int start=frame*ft+id*width;
            for (unsigned f=frame-1;f<=frame;f++) for (unsigned s=0;s<slots;s++) {
                if (f%period!=s*period/slots) continue;
                int ping=f*ft+s*width;
                /* Own slot and following slots up to the 72-tick transaction, at least one. */
                unsigned span=MIN(MAX((72+width-1)/width,2u),slots);
                if (start>=ping && start<ping+(int)(span*width)) reserved=true;
            }
            assert(tdma_data_frame_guarded(frame,&c,&own)==reserved);
            count+=!reserved;
        }
        double rate=count*32768.0/(ft*period);
        assert(expected<0 || (rate>expected-.01 && rate<expected+.01));
        if (!id) printf("%ux%u: %u/%u frames %.3f opportunities/s/member\n",slots,width,count,period,rate);
        if (id==slots-1) return rate;
        assert(!tdma_frame_eligible(0,&c));
        assert(!tdma_frame_eligible(tdma_last_frame(&c),&c));
        assert(tdma_next_frame(tdma_last_frame(&c),&c)==0);
    }
    return 0;
}

/* A1: share of random phases at which the next own slot can carry a frame. */
static unsigned usable(unsigned width)
{
    unsigned ok=0, seed=1;
    assert(tdma_update_config(1,5,width,3));
    for (int i=0;i<1000;i++) {
        seed=seed*1103515245u+12345u;
        us=1000000+seed%100000;
        offset=seed>>8;
        struct zc_tx_plan p;
        ok += !zc_tx_plan(17,&p) && p.cap>=17;
    }
    return ok;
}

/* Part C: the receiver layouts for 5 trackers (receiver connection/esb.c
 * tdma_slot_ticks_for with the BL702 ladder of cfg/autoconf_extra_receiver.h). */
static void five_trackers(void)
{
    static const unsigned ladder[]={112,100,90,80,70};
    for (unsigned level=0;level<5;level++) {
        unsigned sticks=MIN(32768u/(5*ladder[level]), level ? 255u : 64u) & ~1u;
        sticks=MAX(sticks,ZC_MIN_SLOT_TICKS);
        printf("level %u (cap %u): ",level,ladder[level]);
        double rate=enumerate(5,sticks,-1);
        if (level<2) assert(rate>=100);
    }
    printf("test-all: ");
    assert(enumerate(5,ZC_MIN_SLOT_TICKS,-1)>=100);
}

static void slots(void)
{
    assert(local_delta(32768,100000)<1000000 && local_delta(32768,-100000)>1000000);
    tdma_update_config(2,16,20,1);
    us=(uint64_t)UINT32_MAX-700;
    offset=10u*320-(uint32_t)(us*512/15625);
    struct zc_tx_plan p;
    assert(!zc_tx_plan(72,&p) && p.cap>=17 && p.cap<72 && p.target_us<2000);
    assert(zc_slot_wait(&p)==-EAGAIN); /* pending before wait */
    cancel_on_block=true;
    assert(zc_slot_wait(&p)==-EAGAIN); /* clock update during wait */
    uint8_t b[72]={1};
    assert(zc_tx_submit(&p,b,17)==-EAGAIN && !started);
    assert(!zc_tx_plan(72,&p)); assert(!zc_slot_wait(&p));
    assert(zc_tx_submit(&p,b,p.cap+1)==-EMSGSIZE);
    assert(!zc_tx_submit(&p,b,17) && started==1 && staged==1);
    assert(zc_tx_submit(&p,b,17)==-EAGAIN && started==1);
    assert(!zc_tx_plan(17,&p));
    us+=(uint32_t)(p.latest_us-(uint32_t)us)+1;
    assert(zc_tx_submit(&p,b,17)==-EAGAIN && started==1);
    /* The deadline of a plan is for cap bytes; a shorter frame may still start after it. */
    us+=20000;
    assert(!zc_tx_plan(72,&p) && p.cap>17);
    us+=(uint32_t)(p.latest_us-(uint32_t)us)+1;
    assert(zc_tx_submit(&p,b,p.cap)==-EAGAIN && started==1);
    assert(!zc_tx_submit(&p,b,17) && started==2);
    age=10001; assert(zc_tx_plan(17,&p)==-EAGAIN);
    age=0;synced=false;assert(zc_tx_plan(17,&p)==-EAGAIN);synced=true;
    tdma_update_config(0,16,20,2);
    offset=102*320+2+TDMA_PING_LATE_TOLERANCE_TICKS+1-(uint32_t)(us*512/15625); /* one tick past the tolerance */
    assert(tdma_wait_for_ping_window()==TDMA_PING_DEFERRED);
    assert(tdma_wait_for_ping_window()==TDMA_PING_DEFERRED);
    /* Start a frame early. The final clock sample must reach exactly
     * this window. Never claim it twice or launch on a stale schedule. */
    for (unsigned width=34; width<=48; width+=2) {
        assert(tdma_update_config(0,6,width,width));
        unsigned ft=6*width;
        unsigned goal=32768/ft*ft+TDMA_SLOT_TARGET_OFFSET;
        us=5000000;
        offset=goal-ft-(uint32_t)(us*512/15625);
        assert(tdma_wait_for_ping_window()==TDMA_PING_ADMITTED);
        assert((uint32_t)(us*512/15625)+offset==goal);
        assert(tdma_ping_kick_ok());
        tdma_ping_started();
        assert(tdma_wait_for_ping_window()==TDMA_PING_DEFERRED);
        us+=1000000;
        offset=goal-(uint32_t)(us*512/15625);
        assert(tdma_wait_for_ping_window()==TDMA_PING_DEFERRED);
        offset+=goal-TDMA_SLOT_TARGET_OFFSET;
        assert(tdma_wait_for_ping_window()==TDMA_PING_ADMITTED);
        us+=500;
        assert(!tdma_ping_kick_ok());
        zc_slot_cancel();
        assert(!tdma_ping_kick_ok());
    }
}
static void envelopes(void)
{
    uint8_t q[96]={1,0x10,0x25,0x11,1,2,3,4,0},r[96];
    zc_put16(q+9,65535); q[11]=0xf0;q[12]=0;q[13]=44;
    memcpy(r,q,sizeof q); r[2]^=12; r[11]=0xf1;
    assert(zc_frame_ok(q,24,1) && zc_reply_ok(q,24,r,24,1));
    assert(zc_reply_ok(q,24,r,11,1));
    r[8]=7; assert(zc_frame_ok(r,24,1) && !zc_reply_ok(q,24,r,24,1));
    r[8]=0; r[13]--;assert(!zc_reply_ok(q,24,r,24,1));
    /* A lost reply followed by a new request fences the repeated PONG,
     * even when the counter and PID are the same after wrap. */
    r[13]++;zc_put16(q+9,0);assert(!zc_reply_ok(q,24,r,24,1));
    r[1]=0;assert(!zc_frame_ok(r,24,1));r[1]=0x10;r[2]=0x1a;assert(!zc_frame_ok(r,24,1));
    r[2]=0x2c;assert(!zc_frame_ok(r,24,1));r[2]=0x20;assert(!zc_frame_ok(r,81,1));
    q[8]=255;q[17]=9;q[18]=1;memcpy(q+11,"ABCDEF",6);memcpy(r,q,25);r[2]^=12;r[18]=14;
    assert(zc_reply_ok(q,25,r,25,0));r[11]^=8;assert(!zc_reply_ok(q,25,r,25,0));
}
int main(void)
{
    enumerate(3,64,168.66); enumerate(16,20,98.38);
    five_trackers();
    /* Count opportunities after PING guards, including wrap across the
     * frame boundary. Check the on-time capacity for every optional width. */
    enumerate(6,zc_rate_ticks(6,0,0,48),111.765);
    assert(enumerate(6,zc_rate_ticks(6,120,0,48),-1)>=120);
    assert(enumerate(6,zc_rate_ticks(6,150,0,48),-1)>=150);
    for (unsigned n=1;n<=6;n++) {
        unsigned base=MIN(64u,32768u/(112*n)) & ~1u;
        for (unsigned rate=120;rate<=150;rate+=30) {
            unsigned width=zc_rate_ticks(n,rate,0,base);
            assert(width<=base && !(width&1));
            assert((width-TDMA_SLOT_TARGET_OFFSET)*1000000u/32768u >=
                   frame_us(ZC_BODY_MAX)+KICK_SLACK_US);
        }
    }
    assert(!tdma_update_config(0,5,ZC_MIN_SLOT_TICKS-1,1)); /* A1: narrower than the shared floor */
    unsigned u20=usable(ZC_MIN_SLOT_TICKS);
    printf("usable plans: %u ticks %u/1000\n",ZC_MIN_SLOT_TICKS,u20);
    assert(u20>=850);
    /* The trigger lands up to ~100 us after the target; a minimum slot must still take a 17-byte frame then. */
    assert(tdma_update_config(1,5,ZC_MIN_SLOT_TICKS,4));
    us=2000000; offset=0;
    struct zc_tx_plan p;
    assert(!zc_tx_plan(17,&p) && (int32_t)(p.latest_us-p.target_us)>=100);
    /* The schedule goes stale 1 ms from now. A plan cut short by that must not let a shorter frame, which
     * zc_tx_submit allows to start later, start after it. */
    assert(tdma_update_config(1,5,64,5));
    unsigned cut=0;
    age=TDMA_SYNC_STALE_MS-1;
    for (us=3000000; us<3100000; us+=37) {
        if (zc_tx_plan(72,&p)) continue;
        uint32_t expires=(uint32_t)((us*512/15625)*15625/512)+1000;
        assert((int32_t)(p.latest_us+frame_us(p.cap)-frame_us(1)-expires)<=0);
        cut += p.cap>17 && p.latest_us+frame_us(p.cap)-frame_us(1)==expires;
    }
    printf("plans cut short by the stale limit: %u\n",cut);
    assert(cut);
    age=0;
    slots(); envelopes(); puts("ok");
}
