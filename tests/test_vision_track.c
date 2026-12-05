#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "vision_track.h"
#include "vision_track_under_test.c"
/* Encode with an independent, bit-at-a-time CCITT implementation. */
static void send_payload(const char *payload, uint32_t now)
{
    unsigned int c=65535U, i, bit; char line[300];
    for (i=0;payload[i];++i) for (bit=128U;bit;bit>>=1) {
        unsigned int top=(c>>15)^((unsigned char)payload[i]&bit?1U:0U);
        c=((c<<1)^(top?0x1021U:0U))&65535U;
    }
    snprintf(line,sizeof(line),"$%s*%04X\r\n",payload,c);
    for (i=0;line[i];++i) vision_track_feed((uint8_t)line[i],now);
}
static void observation(uint32_t seq, uint32_t age, uint32_t x, uint32_t y, uint32_t now)
{
    char p[240];
    snprintf(p,sizeof(p),"DTRK,1,%lu,34,5678,%lu,1,1,1,%lu,%lu,500000,500000,200000,200000,900000",
        (unsigned long)seq,(unsigned long)age,(unsigned long)x,(unsigned long)y);
    send_payload(p,now);
}
int main(void)
{
    int32_t p,y; unsigned int i; const char *example="$DTRK,1,12,34,5678,24,1,1,1,510000,500000,500000,500000,200000,200000,900000*2134\r\n";
    vision_track_reset(); assert(crc16("123456789",9)==0x29b1);
    assert(speed(VISION_DEADBAND,VISION_PITCH_MAX)==0);
    assert(speed(VISION_DEADBAND+100,VISION_PITCH_P_SCALE)==2);
    assert(speed(-VISION_DEADBAND-100,VISION_PITCH_P_SCALE)==-2);
    for (i=0;example[i];++i) vision_track_feed((uint8_t)example[i],i);
    assert(state.accepted==1 && state.valid && state.seq==12 && state.cx==510000 && state.cy==500000);
    assert(state.width==200000 && state.height==200000 && state.confidence==900000);
    vision_track_command(&p,&y,i); assert(!p && y<0);
    observation(13,20,1000000,1000000,100); vision_track_command(&p,&y,100);
    assert(p==VISION_PITCH_P_SCALE && y==-VISION_YAW_P_SCALE);
    observation(14,20,0,0,110); vision_track_command(&p,&y,110);
    assert(p==-VISION_PITCH_P_SCALE && y==VISION_YAW_P_SCALE);
    observation(14,20,1000000,1000000,120); assert(state.old_packets==1 && state.received_ms==110);
    observation(13,20,1000000,1000000,121); assert(state.old_packets==2);
    observation(15,20,501999,498001,130); vision_track_command(&p,&y,130); assert(!p && !y);
    observation(16,151,800000,800000,140); assert(!state.valid);
    observation(17,20,800000,800000,150); assert(state.valid);
    vision_track_command(&p,&y,300); assert(!state.valid && !p && !y); /* total age */
    observation(1,20,800000,800000,400); assert(state.valid && state.seq==1); /* reconnect */
    send_payload("DTRK,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0",401); assert(!state.valid && state.seq==0);
    observation(1,20,800000,800000,402); assert(state.valid);
    send_payload("DTRK,1,2,1,1,1,2,0,1,0,0,1,0,0,0,0",403); assert(!state.valid); /* invalid must zero */
    send_payload("DTRK,1,2,1,1,1,1,0,1,0,0,0,0,0,0,0",404); assert(state.seq==1);
    send_payload("DTRK,1,2,1,1,1,1,1,1,0,0,1000001,0,1,1,1",405); assert(state.seq==1);
    send_payload("DTRK,1,4294967296,1,1,1,1,1,1,0,0,0,0,1,1,1",406); assert(state.seq==1);
    send_payload("DTRK,2,2,1,1,1,1,1,1,0,0,0,0,1,1,1",407); assert(state.seq==1);
    send_payload("DTRK,1,2,1,1,1,1,1,1,0,0,0,0,1,1,1,0",408); assert(state.seq==1);
    observation(2,0,800000,800000,410); assert(state.valid);
    for (i=0;example[i];++i) vision_track_feed((uint8_t)(i==10?'X':example[i]),411);
    assert(!state.valid); /* corrupted CRC */
    vision_track_feed('$',420); for (i=0;i<257;++i) vision_track_feed('a',420); assert(!used);
    vision_track_feed('$',430); vision_track_feed('D',430); vision_track_poll(531); assert(!used);
    observation(3,0,800000,800000,540); assert(state.valid);
    send_payload("DTRK,1,4,1,1,0,4,0,0,0,0,0,0,0,0,0",541); assert(!state.valid);
    vision_track_reset(); observation(0xffffffffU,0,800000,800000,0xfffffff0U);
    observation(0,0,800000,800000,5); assert(state.seq==0 && state.valid);
    vision_track_command(&p,&y,6); assert(p>0 && y<0);
    puts("PASS: DTRK CRC, strict fields, resync, age, timeout, restart, wrap, deadband and signs");
    return 0;
}
