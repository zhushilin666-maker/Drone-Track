#include <stdio.h>
#include "can_mock.h"
#include "remote_can.h"
#include "vision_track.h"
#include "vision_track_under_test.c"
#include "gimbal_control.h"
#include "target_kf.h"
#include "sensors.h"
static int mock_imu_valid=1;
static uint8_t mock_lens_init;
int sensors_imu_get(sensors_imu_sample_t *s) { memset(s,0,sizeof(*s));s->sampled_ms=tick;s->valid=(uint8_t)mock_imu_valid;return s->valid; }
uint16_t lens_af_zoom_mag_permille(void) { return 1000U; }
uint8_t lens_af_is_initializing(void) { return mock_lens_init; }
#include "target_kf_under_test.c"
#include "gimbal_control_under_test.c"
static struct {uint32_t CYCCNT;} mock_dwt;
#define DWT (&mock_dwt)
static struct {uint32_t BTR,ESR;} mock_can={0x001A0005U,0};
#define CAN1 (&mock_can)
static uint32_t HAL_RCC_GetPCLK1Freq(void) {return 42000000U;}
#define GPIOA 0
#define GPIO_PIN_0 1
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
static int laser_pin,stop_calls,full_stop_calls,lens_commands,motion_calls;
static int32_t pitch_target,yaw_target;
static int16_t lens_target;
static uint8_t focus_mode;
static void HAL_GPIO_WritePin(int p,int b,int v) {(void)p;(void)b;laser_pin=v;}
void lens_remote_motion(int16_t s,uint8_t f) {lens_target=s;focus_mode=f;++motion_calls;}
void lens_remote_stop(uint8_t full) {lens_target=0;++stop_calls;if(full)++full_stop_calls;}
uint8_t lens_remote_command(uint8_t op,int32_t value) {(void)op;(void)value;++lens_commands;return 0;}
uint8_t lens_remote_flags(void) {return 1;}
uint16_t lens_remote_iris(void) {return 200;}
void rs485_remote_set(int32_t p,int32_t y) {pitch_target=p;yaw_target=y;}
void rs485_remote_stop(void) {pitch_target=yaw_target=0;}
uint8_t rs485_remote_faults(void) {return 0;}
void rs485_remote_feedback(uint8_t *d) {memset(d,0,8);}
#include "remote_can_under_test.c"
static void motion(uint8_t flags,int16_t p,int16_t y,int16_t l,uint8_t t)
{uint8_t d[8]={flags,t,(uint8_t)p,(uint8_t)((uint16_t)p>>8),(uint8_t)y,(uint8_t)((uint16_t)y>>8),(uint8_t)l,(uint8_t)((uint16_t)l>>8)};queue_frame(0x210,d);remote_can_poll();}
static void operation(uint8_t seq,uint8_t op,int32_t v,uint8_t t)
{uint8_t d[8]={seq,op,(uint8_t)v,(uint8_t)((uint32_t)v>>8),(uint8_t)((uint32_t)v>>16),(uint8_t)((uint32_t)v>>24),t,2};queue_frame(0x211,d);remote_can_poll();}
int main(void)
{
    uint8_t old_token;int before;
    (void)hcan;
    remote_can_init();assert(!laser_pin && !online && locked);
    /* While lens boot initialization runs, CAN RX is drained silently and 0x280 TX is suppressed. */
    mock_lens_init = 1U;
    old_token = token;
    before = (int)out_count;
    tick = 200;
    motion(0x20, 0, 0, 0, token);
    assert(!online && (int)out_count == before && in_read == in_count);
    mock_lens_init = 0U;
    remote_can_poll();
    assert(token != old_token && (int)out_count > before); /* fresh token & immediate 0x280 on init finish! */
    tick = 0; status_at = 0;
    motion(0x21,100,200,3,token+1);assert(!online && !pitch_target);
    motion(0x21,100,200,3,token);assert(online && !pitch_target && !primed);
    motion(0x20,0,0,0,token);assert(primed && !locked);
    motion(0x23,-1234,2345,-8,token);assert(pitch_target==-12340 && yaw_target==23450 && lens_target==-8 && focus_mode);
    operation(1,1,1,token);assert(laser_pin);
    operation(2,4,1,token);before=lens_commands;operation(2,4,1,token);assert(lens_commands==before);
    operation(3,1,2,token);assert(laser_pin && ack[2]==1);
    motion(0x24,0,0,0,token);assert(locked && !laser_pin && !pitch_target && !lens_target);
    operation(4,1,1,token);assert(!laser_pin && ack[2]==3);
    motion(0x20,0,0,0,token);operation(5,1,1,token);assert(laser_pin);
    old_token=token;tick=251;remote_can_poll();assert(!online && !laser_pin && locked && token!=old_token);
    operation(6,1,1,old_token);motion(0x21,100,200,3,old_token);assert(!online && !laser_pin && !pitch_target);
    motion(0x21,100,200,3,token);assert(!pitch_target); /* held PA2 cannot rearm after reconnect */
    motion(0x20,0,0,0,token);motion(0x21,100,200,3,token);assert(pitch_target==1000);
    remote_can_emergency();motion(0x21,100,200,3,token);assert(!pitch_target && !laser_pin);
    motion(0x20,0,0,0,token);operation(7,1,1,token);assert(laser_pin);
    motion(0x21,3000,-6000,0,token);
    assert(pitch_target==30000 && yaw_target==-60000);
    motion(0x21,-3000,6000,0,token);
    assert(pitch_target==-30000 && yaw_target==60000);
    motion(0x21,3001,0,0,token);assert(pitch_target==-30000 && yaw_target==60000);
    motion(0x21,0,6001,0,token);assert(pitch_target==-30000 && yaw_target==60000);
    motion(0x11,0,0,0,token);assert(pitch_target==-30000); /* v1 is rejected */
    overflow_flag=1;remote_can_poll();assert(!online && !laser_pin && full_stop_calls>=4);
    /* A valid observation cannot bypass the existing remote enable interlock. */
    vision_track_reset();
    {
        const char *obs="$DTRK,1,12,34,5678,24,1,1,1,510000,500000,500000,500000,200000,200000,900000*2134\r\n";
        unsigned int i;
        for (i=0;obs[i];++i) vision_track_feed((uint8_t)obs[i],tick);
    }
    motion(0x20,0,0,0,token);motion(0x21,0,0,0,token);
    assert(!pitch_target && !yaw_target); /* manual neutral never starts tracking */
    remote_can_emergency();
    /* Inject a verified target off centre after exercising real CRC decoding. */
    assert(state.valid); state.cx=1000000U; state.cy=1000000U;
    motion(0x29,0,0,0,token);assert(!pitch_target && !yaw_target); /* still locked */
    motion(0x20,0,0,0,token); /* unlock while manual */
    motion(0x28,0,0,0,token);assert(pitch_target>0 && yaw_target<0 && remote_can_motion_enabled()); /* F2 starts without PA2 */
    motion(0x29,0,0,0,token);assert(pitch_target==GIMBAL_PITCH_ACCEL/50 && yaw_target==-GIMBAL_YAW_ACCEL/50);
    motion(0x29,3000,-6000,5,token);assert(pitch_target==GIMBAL_PITCH_ACCEL/50 && yaw_target==-GIMBAL_YAW_ACCEL/50 && lens_target==5 && running); /* automatic ignores sticks; lens remains independent */
    motion(0x29,0,0,0,token);assert(pitch_target==GIMBAL_PITCH_ACCEL/50 && yaw_target==-GIMBAL_YAW_ACCEL/50);
    mock_imu_valid=0; tick+=5;
    motion(0x29,0,0,0,token);assert(!pitch_target && !yaw_target); /* configured IMU unavailable */
    tick+=5; motion(0x29,3000,-6000,0,token);assert(!pitch_target && !yaw_target); /* no manual fallback in automatic mode */
    mock_imu_valid=1; tick+=5;
    motion(0x29,0,0,0,token);assert(pitch_target==GIMBAL_PITCH_ACCEL/50 && yaw_target==-GIMBAL_YAW_ACCEL/50);
    motion(0x21,123,0,0,token);assert(!primed && !pitch_target && !yaw_target && !lens_target); /* mode change while enabled */
    motion(0x20,0,0,0,token);motion(0x21,123,0,0,token);assert(pitch_target==1230);
    motion(0x28,0,0,0,token);assert(pitch_target>0 && yaw_target<0); /* automatic starts without enable */
    motion(0x28,0,0,0,token);motion(0x29,0,0,0,token);assert(pitch_target>0 && yaw_target<0);
    motion(0x28,0,0,0,token);assert(pitch_target>0 && yaw_target<0 && !lens_target); /* releasing PA2 does not stop auto */
    tick+=160;motion(0x29,3000,-6000,0,token);assert(!pitch_target && !yaw_target); /* stale vision */
    motion(0x24,0,0,0,token);assert(!pitch_target && !yaw_target);
    puts("PASS: CAN token, neutral interlock, axis mapping, command deduplication, laser range, lock, timeout, reconnect, FIFO overflow");
    return 0;
}
