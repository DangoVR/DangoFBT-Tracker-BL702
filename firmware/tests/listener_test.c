#include <assert.h>
#include <stdio.h>
#define LISTENER_NETWORK 0x120055aau
#include "../listener/frame.h"

int main(void)
{
    struct observation o;
    uint8_t f[ZC_HDR + 3 + ZC_BODY_MAX] = {1, 0x10, 0x20, 0xc3, 0xb2, 0x5d, 0x08, 0x12, 1, 2};
    f[24] = 255;
    for (unsigned n = 0; n < 25; ++n) assert(!listener_parse(f, n, &o));
    assert(listener_parse(f, 25, &o));
    assert(o.id == 2 && o.type == 1 && o.seq == 255 && o.bytes == 17 && o.motion == 1);
    f[3] = 0xc4;
    assert(!listener_parse(f, 25, &o));
    f[3] = 0xc3;
    f[4]++;
    assert(!listener_parse(f, 25, &o));
    f[4]--;
    f[2] = 0x10;
    assert(!listener_parse(f, 25, &o));
    f[2] = 0x20;

    uint8_t composite[22] = {0xfe, 2, 2, 1, [18] = 3, [21] = 123};
    memcpy(f + ZC_HDR, composite, sizeof(composite));
    assert(listener_parse(f, 30, &o));
    assert(o.type == 0xfe && o.seq == 123 && o.motion == 1);
    assert(!listener_parse(f, 29, &o));
    assert(!listener_parse(f, 31, &o));
    f[10] = 255;
    assert(!listener_parse(f, 30, &o));
    f[10] = 2;
    f[11] = TRACKER_EVENT_ESB_TYPE;
    assert(!listener_parse(f, 30, &o));

    f[2] |= ZC_REQUEST;
    f[8] = 2;
    f[11] = 0xf0;
    f[12] = 2;
    f[13] = 17;
    assert(listener_parse(f, 24, &o));
    assert(o.type == 0xf0 && o.seq == 17 && !o.motion);
    f[2] = 0x20 | ZC_REPLY;
    assert(!listener_parse(f, 24, &o));
    f[11] = 0xf1;
    assert(listener_parse(f, 24, &o) && o.type == 0xf1);
    f[12] = 9; /* same pipe, wrong exchange */
    assert(!listener_parse(f, 24, &o));
    assert(!listener_parse(f, 11, &o)); /* empty reply */
    puts("listener metadata OK");
}
