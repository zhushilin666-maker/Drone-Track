#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
typedef struct { int sout_pin; } Device;
typedef Device *ms41908m_handle_t;
static uint32_t primask, wire_frame, edges, delay_count;
static unsigned int cs, sck, sin_level;
static uint16_t reply;
#define __get_PRIMASK() primask
#define __disable_irq() (primask = 1U)
#define __set_PRIMASK(x) (primask = (x))
static void bb_cs_low(ms41908m_handle_t h)
{ (void)h; if (cs) assert(edges == 24); cs = 0; }
static void bb_cs_high(ms41908m_handle_t h)
{ (void)h; assert(!cs && !sck && primask); cs = 1; edges = wire_frame = 0; }
static void bb_sck_low(ms41908m_handle_t h) { (void)h; sck = 0; }
static void bb_sck_high(ms41908m_handle_t h)
{
    (void)h; assert(cs && !sck && edges < 24 && primask);
    wire_frame |= sin_level << edges++;
    sck = 1;
}
static void bb_sin_high(ms41908m_handle_t h) { (void)h; sin_level = 1; }
static void bb_sin_low(ms41908m_handle_t h) { (void)h; sin_level = 0; }
static uint8_t bb_sout_read(ms41908m_handle_t h)
{
    (void)h; assert(cs && sck && edges);
    return edges > 8 ? (uint8_t)((reply >> (edges - 9U)) & 1U) : 0;
}
static void bb_delay(void) { assert(primask); ++delay_count; }
#include "ms_serial_under_test.c"
int main(void)
{
    Device device = {30};
    uint16_t result;
    bb_send_frame(&device, 0x04, 0xA569, 0, NULL);
    assert(wire_frame == 0xA56904U && edges == 24 && !cs && !sck && !primask);
    assert(delay_count == 52);
    reply = 0x8200;
    bb_send_frame(&device, 0x04, 0, 1, &result);
    assert(wire_frame == 0x44U && result == 0x8200 && !primask);
    primask = 1; reply = 0x3C0A;
    bb_send_frame(&device, 0x20, 0, 1, &result);
    assert(wire_frame == 0x60U && result == 0x3C0A && primask == 1);
    puts("PASS: actual 24-bit serial frame, LSB-first/RW bit/read reconstruction, CS idle, IRQ restoration.");
    return 0;
}
