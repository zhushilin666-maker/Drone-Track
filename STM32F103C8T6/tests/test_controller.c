#include <stdio.h>
#include <stdlib.h>
#include "can_mock.h"
#include "ui_font.h"
typedef int GPIO_TypeDef;
typedef int ADC_HandleTypeDef;
static GPIO_TypeDef gpio_a,gpio_b;
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define GPIO_PIN_2 4
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define ROW1_Pin 1024
#define ROW2_Pin 2048
#define ROW3_Pin 4096
#define ROW4_Pin 8192
#define COL1_Pin 16384
#define COL2_Pin 32768
#define COL3_Pin 1
#define COL4_Pin 2
#define COL5_Pin 256
#define __NOP() ((void)0)
#define FLASH_TYPEERASE_PAGES 0
#define FLASH_TYPEPROGRAM_HALFWORD 0
typedef struct {uint32_t TypeErase,NbPages;uintptr_t PageAddress;} FLASH_EraseInitTypeDef;
static uint8_t flash_memory[1024];
static int hadc1,htim3,pa2_high=1;
static unsigned int driven_row=4;
static uint32_t pressed_keys;
static char drawn[4][128];
static int HAL_GPIO_ReadPin(GPIO_TypeDef *port,int pin)
{
    unsigned int c;
    if(port==GPIOA && pin==GPIO_PIN_2) return pa2_high;
    for(c=0;c<5;++c) {
        const int pins[5]={COL1_Pin,COL2_Pin,COL3_Pin,COL4_Pin,COL5_Pin};
        if(pin==pins[c] && driven_row<4 && (pressed_keys&(1U<<(driven_row*5+c)))) return 0;
    }
    return 1;
}
static void HAL_GPIO_WritePin(GPIO_TypeDef *p,int pin,int state)
{(void)p;if(state)driven_row=4;else driven_row=pin==ROW1_Pin?0:pin==ROW2_Pin?1:pin==ROW3_Pin?2:3;}
static int HAL_FLASH_Unlock(void) {return 0;}
static int HAL_FLASH_Lock(void) {return 0;}
static int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e,uint32_t *err) {(void)e;(void)err;memset(flash_memory,255,sizeof(flash_memory));return 0;}
static int HAL_FLASH_Program(int type,uintptr_t address,uint16_t value) {(void)type;memcpy((void *)address,&value,2);return 0;}
static void HAL_ADCEx_Calibration_Start(int *a) {(void)a;}
static int HAL_ADC_Start_DMA(int *a,uint32_t *d,int n) {(void)a;(void)d;(void)n;return 0;}
static int HAL_TIM_Base_Start(int *t) {(void)t;return 0;}
static void HAL_Delay(int n) {tick+=(uint32_t)n;}
static void Error_Handler(void) {assert(0);}
void oled_init(void) {}
void oled_clear(void) {memset(drawn,0,sizeof(drawn));}
void oled_poll(void) {}
void oled_text(uint8_t row,const char *s)
{
    unsigned int width=0;const char *p=s;
    assert(row<4);
    while(*p) {
        unsigned int cp=(uint8_t)*p++,i;
        if(cp>=0xe0) {cp=((cp&15)<<12)|(((uint8_t)p[0]&63)<<6)|((uint8_t)p[1]&63);p+=2;width+=16;}
        else width+=8;
        for(i=0;i<UI_FONT_COUNT && ui_font_codes[i]!=cp;++i) {}
        if(i==UI_FONT_COUNT) {fprintf(stderr,"Missing glyph: %s\n",s);assert(0);}
    }
    if(width>128) {fprintf(stderr,"OLED overflow (%u): %s\n",width,s);assert(0);}
    snprintf(drawn[row],128,"%s",s);
}
#include "controller_under_test.c"
static void neutral(void)
{unsigned int i;for(i=0;i<3;++i)raw[i]=settings.center[i];adc_at=tick;inputs();}
static void press(void)
{pa2_high=0;inputs();tick+=21;adc_at=tick;inputs();}
static void release(void)
{pa2_high=1;adc_at=tick;inputs();}
int main(void)
{
    unsigned int i,j;uint8_t status[8]={2,33,42,0,200,0,0,0};
    (void)hcan1;(void)overflow_flag;
    memset(flash_memory,255,sizeof(flash_memory));controller_init();
    assert(settings.max_speed[0]==3000 && settings.max_speed[1]==6000);
    settings.magic=LEGACY_SETTINGS_MAGIC;settings.center[0]=2123;
    settings.max_speed[0]=1000;settings.max_speed[1]=2000;settings.crc=checksum(&settings);
    memcpy(flash_memory,&settings,sizeof(settings));controller_init();
    assert(settings.magic==SETTINGS_MAGIC && settings.center[0]==2123);
    assert(settings.max_speed[0]==3000 && settings.max_speed[1]==6000);
    adc_samples=16;adc_at=tick;
    queue_frame(0x280,status);rx_poll();assert(online && token==42);
    neutral();release();press();assert(armed);
    raw[0]=4095;raw[1]=0;raw[2]=4095;inputs();motion_tx();
    assert(axis[0]==1000 && axis[1]==-1000 && axis[2]==1000);
    assert(out_frames[out_count-1].data[0]&1);
    assert((int16_t)(out_frames[out_count-1].data[2]|out_frames[out_count-1].data[3]<<8)==750);
    assert((int16_t)(out_frames[out_count-1].data[4]|out_frames[out_count-1].data[5]<<8)==-1500);
    settings.gear=2;motion_tx();
    assert((int16_t)(out_frames[out_count-1].data[2]|out_frames[out_count-1].data[3]<<8)==3000);
    assert((int16_t)(out_frames[out_count-1].data[4]|out_frames[out_count-1].data[5]<<8)==-6000);
    assert((out_frames[out_count-1].data[0]&0xf0)==0x20);settings.gear=0;
    release();assert(!armed);motion_tx();assert(!(out_frames[out_count-1].data[0]&1));
    press();assert(!armed);neutral();assert(!armed); /* centering while held never arms */
    release();press();assert(armed);
    key_event('A');assert(focus && !armed);release();press();assert(armed);
    key_event('B');assert(auto_mode && !armed);motion_tx();assert(out_frames[out_count-1].data[0]&8U);
    assert(!(out_frames[out_count-1].data[0]&1U)); /* F2 auto request is sent with PA2 released */
    release();press();assert(armed);
    axis[0]=1000;axis[1]=-1000;axis[2]=1000;motion_tx();
    assert(out_frames[out_count-1].data[0]&1U);
    assert(!out_frames[out_count-1].data[2] && !out_frames[out_count-1].data[3] &&
           !out_frames[out_count-1].data[4] && !out_frames[out_count-1].data[5]);
    assert(out_frames[out_count-1].data[6]==settings.lens_max);
    neutral();key_event('B');assert(!auto_mode && !armed);
    motion_tx();assert(!(out_frames[out_count-1].data[0]&8U));
    status[6]=1;queue_frame(0x280,status);rx_poll();assert(auto_reported);
    status[6]=0;queue_frame(0x280,status);rx_poll();assert(!auto_reported);
    key_event('*');assert(screen==1 && !armed);key_event('E');assert(!screen);
    /* Entering menu while in auto tracking must exit auto mode immediately. */
    key_event('B');assert(auto_mode);
    key_event('*');assert(screen==1 && !auto_mode && !(out_frames[out_count-1].data[0]&8U));
    assert(last_abort_mask==CAN_TX_MAILBOX0); /* only motion mailbox aborted */
    key_event('E');assert(!screen);
    neutral();release();press();assert(armed);
    /* ADC DMA ISR advancing adc_at to tick+1 must not underflow and disarm. */
    adc_at=tick+1;inputs();assert(adc_valid && armed);adc_at=tick;
    key_event('#');assert(locked && !armed && pending && command_data[1]==8);
    key_event('B');assert(!auto_mode); /* F2 rejected while locked */
    key_event('#');assert(!locked && !pending);
    /* F2 also rejected if F407 reports locked (bit 4 in status_flags). */
    status[1]=33|16;queue_frame(0x280,status);rx_poll();
    key_event('B');assert(!auto_mode);
    status[1]=33;queue_frame(0x280,status);rx_poll();
    neutral();release();press();assert(armed);
    auto_mode=1;tick+=351;rx_poll();assert(!online && !armed && !auto_mode);
    key_event('B');assert(!auto_mode); /* F2 rejected while offline */
    screen=6;selection=0;activate();edit_value=100;apply_value();assert(!strcmp(message,"通信离线"));screen=0;
    queue_frame(0x280,status);rx_poll();neutral();assert(!armed); /* PA2 still held */
    release();press();assert(armed);
    adc_at=tick-51;inputs();assert(!armed && !adc_valid);
    /* Correct key-map rotation and suppression of chords. */
    pressed_keys=1U<<(1*5+4);assert(scan_key()=='B'); /* physical F2 */
    pressed_keys=1U<<(2*5+4);assert(scan_key()=='#');
    pressed_keys=1U<<(3*5);assert(scan_key()=='N');
    pressed_keys|=1;assert(scan_key()==0x7f);pressed_keys=0;
    screen=8;selection=1;activate();edit_value=59;apply_value();assert(editing);
    edit_value=123;key_event('B');assert(!edit_value && !auto_mode);
    edit_value=180;apply_value();assert(!editing && settings.deadzone==180);
    screen=2;selection=1;activate();edit_value=3001;apply_value();assert(editing);
    edit_value=3000;apply_value();assert(!editing && settings.max_speed[0]==3000);
    selection=2;activate();edit_value=6001;apply_value();assert(editing);
    edit_value=6000;apply_value();assert(!editing && settings.max_speed[1]==6000);
    save_settings();assert(settings_valid((Settings *)flash_memory));
    flash_memory[7]^=1;assert(!settings_valid((Settings *)flash_memory));
    /* Check every menu and numeric editor fits the 128x64 display and has glyphs. */
    pending=0;message_at=tick-2000;online=1;status_flags=1;axis[0]=-1000;axis[1]=1000;
    for(i=0;i<=14;++i) {
        screen=(uint8_t)i;editing=0;selection=0;
        if(i>=2 && i<=9) {
            for(j=0;j<item_count();++j) {
                selection=(uint8_t)j;draw();
                if(numeric_item()) {editing=1;edit_value=current_value();draw();editing=0;}
            }
        } else {if(i>=13) {feedback_valid[i-13]=1;feedback_at[i-13]=tick;feedback_speed[i-13]=-300;feedback_encoder[i-13]=65535;}draw();}
    }
    puts("PASS: PA2 deadman, neutral/release rearm, joystick scaling, focus switch, menu inhibit, lock, link timeout, ADC timeout, key map, settings CRC, all menu glyphs/layout");
    return 0;
}
