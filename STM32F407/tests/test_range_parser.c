#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
static struct { uint32_t bad,frames,range_at,range_seq; uint8_t range_function,range_status; uint8_t function,sta,range_seen,range_valid; uint16_t distance; } state;
static uint8_t frame[8],used;
static uint32_t HAL_GetTick(void) { return 1234; }
#include "range_parser_under_test.c"
static void feed(uint8_t *p) { unsigned i; for(i=0;i<8;++i) consume(p[i]); }
int main(void)
{
    uint8_t valid[]={0x55,0xaa,0x88,1,0xff,0,123,2};
    uint8_t fail[]={0x55,0xaa,0x89,0,0xff,0,0,0x87};
    consume(0); consume(0x55); consume(0x55); feed(valid);
    assert(state.range_valid && state.distance==123 && state.frames==1 && state.range_at==1234);
    valid[7]^=1; feed(valid); assert(state.bad==1 && state.frames==1);
    valid[7]^=1; feed(valid); assert(state.frames==2);
    feed(fail); assert(state.frames==3 && !state.range_valid && state.sta==0);
    puts("PASS: SPD1200N2 checksum, noise resync, valid/failed measurement and distance byte order");
    return 0;
}
