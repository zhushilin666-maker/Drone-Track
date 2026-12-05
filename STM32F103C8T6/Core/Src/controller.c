#include "controller.h"
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "can.h"
#include "oled_ui.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define SETTINGS_ADDRESS 0x0800FC00U
#define SETTINGS_MAGIC 0x474D4232U
#define LEGACY_SETTINGS_MAGIC 0x474D4231U
typedef struct {
    uint32_t magic;
    uint16_t center[3], deadzone, max_speed[2], lens_max;
    uint8_t reverse, gear;
    uint32_t crc;
} Settings;
static Settings settings;
static volatile uint16_t adc_dma[3];
static volatile uint16_t raw[3];
static int16_t axis[3];
static uint8_t adc_valid;
static volatile uint8_t adc_samples;
static volatile uint32_t adc_at;
static uint8_t focus,locked,armed,release_seen,button,button_raw,token,token_known,online;
static uint8_t status_flags,status_faults=3, pending,command_seq,command_data[8],attempts;
static uint8_t auto_mode,auto_reported,can_started;
static uint32_t can_retry_at;
static uint32_t motion_mailbox;
static uint8_t feedback_valid[2];
static int16_t feedback_speed[2];
static uint16_t feedback_encoder[2];
static uint32_t feedback_at[2],rx_at,tx_at,command_at,scan_at,display_at,button_at;
static uint8_t screen,selection,editing,cursor,new_input,calibrating;
static uint16_t iris_target=600;
static int32_t values[32],edit_value;
static uint32_t calibration_sum[3];
static uint8_t calibration_count;
static const char *message="准备就绪";
static uint32_t message_at;
/* Physical 4 column conductors ROW1..4, five horizontal COL1..5.
 * If membrane wiring differs, change only this table after the key test. */
static const char keymap[4][5]={{'L','7','4','1','A'},{'0','8','5','2','B'},
    {'R','9','6','3','#'},{'N','E','D','U','*'}};
static const uint16_t scan_pins[4]={ROW1_Pin,ROW2_Pin,ROW3_Pin,ROW4_Pin};
static const uint16_t read_pins[5]={COL1_Pin,COL2_Pin,COL3_Pin,COL4_Pin,COL5_Pin};
static GPIO_TypeDef *const read_ports[5]={GPIOB,GPIOB,GPIOB,GPIOB,GPIOA};
static const char *const categories[]={"云台设置","镜头设置","光圈控制","滤光片","振镜输出","激光控制","摇杆校准","设备状态"};
static const char *const items[][7]={
    {"速度档位","俯仰上限","水平上限","俯仰反向","水平反向","保存设置",0},
    {"选择变焦","选择对焦","镜头速度","镜头反向","保存设置",0},
    {"目标数值","启用光圈","关闭光圈",0},
    {"打开滤片","关闭滤片",0},
    {"振镜X毫伏","振镜Y毫伏","双路毫伏",0},
    {"关闭激光","打开激光",0},
    {"采集中点","摇杆死区","保存设置","原始数值","键盘测试",0},
    {"通信状态","俯仰反馈","水平反馈",0}
};

static uint32_t checksum(const Settings *s)
{
    uint32_t hash=2166136261U; unsigned int i;
    for (i=0;i<sizeof(Settings)-4;++i) hash=(hash^((const uint8_t *)s)[i])*16777619U;
    return hash;
}
static int settings_valid(const Settings *s)
{
    unsigned int i;
    if (s->magic!=SETTINGS_MAGIC || s->crc!=checksum(s) || s->gear>2 || s->reverse>7 ||
        s->deadzone<60 || s->deadzone>500 || !s->lens_max || s->lens_max>24) return 0;
    for(i=0;i<3;++i) if(s->center[i]<700 || s->center[i]>3400) return 0;
    for(i=0;i<2;++i) if(!s->max_speed[i] || s->max_speed[i]>(i==0?3000:6000)) return 0;
    return 1;
}
static void note(const char *s) { message=s;message_at=HAL_GetTick(); }
static void save_settings(void)
{
    FLASH_EraseInitTypeDef e={0}; uint32_t error,i; int ok=1;
    settings.magic=SETTINGS_MAGIC;settings.crc=checksum(&settings);
    if (HAL_FLASH_Unlock()!=HAL_OK) {note("保存失败");return;}
    e.TypeErase=FLASH_TYPEERASE_PAGES;e.PageAddress=SETTINGS_ADDRESS;e.NbPages=1;
    if (HAL_FLASHEx_Erase(&e,&error)!=HAL_OK) ok=0;
    for(i=0;ok && i<sizeof(settings);i+=2)
        if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,SETTINGS_ADDRESS+i,
            *(const uint16_t *)((const uint8_t *)&settings+i))!=HAL_OK) ok=0;
    HAL_FLASH_Lock();
    if(memcmp(&settings,(void *)SETTINGS_ADDRESS,sizeof(settings))) ok=0;
    note(ok?"已保存":"保存失败");
}
static void disarm(void) {armed=0;release_seen=0;}
static int centered(void) { return !axis[0] && !axis[1] && !axis[2]; }
static int can_tx_mb(uint16_t id,uint8_t *d,uint32_t *out_mb)
{
    CAN_TxHeaderTypeDef h={0};uint32_t mailbox=0;
    if(!HAL_CAN_GetTxMailboxesFreeLevel(&hcan)) return 0;
    h.StdId=id;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8;
    if(HAL_CAN_AddTxMessage(&hcan,&h,d,&mailbox)!=HAL_OK) return 0;
    if(out_mb) *out_mb=mailbox;
    return 1;
}
static int can_tx(uint16_t id,uint8_t *d) { return can_tx_mb(id,d,0); }
static void motion_tx(void)
{
    uint8_t d[8]={0};int16_t v[3]={0};unsigned int i;
    if(!token_known) return;
    d[0]=(uint8_t)(0x20|(focus?2:0)|(locked?4:0)|(auto_mode?8:0));d[1]=token;
    if(armed && online && adc_valid && !screen && !locked) {
        d[0]|=1;
        if(!auto_mode) for(i=0;i<2;++i) v[i]=(int16_t)((int32_t)axis[i]*settings.max_speed[i]/1000/(settings.gear==0?4:settings.gear==1?2:1));
        v[2]=(int16_t)((int32_t)axis[2]*settings.lens_max/1000);
    }
    for(i=0;i<3;++i) {d[2+i*2]=(uint8_t)v[i];d[3+i*2]=(uint8_t)((uint16_t)v[i]>>8);}
    /* Cancel only the previous motion mailbox so 0x211 command frames are never aborted. */
    if(motion_mailbox) {HAL_CAN_AbortTxRequest(&hcan,motion_mailbox);motion_mailbox=0;}
    can_tx_mb(0x210,d,&motion_mailbox);
}
static void issue(uint8_t op,int32_t value)
{
    unsigned int i;
    auto_mode=0;disarm();motion_tx();
    if(!online) {note("通信离线");return;}
    if(pending) {note("等待应答");return;}
    command_data[0]=++command_seq;command_data[1]=op;
    for(i=0;i<4;++i) command_data[2+i]=(uint8_t)((uint32_t)value>>(i*8));
    command_data[6]=token;command_data[7]=2;pending=1;attempts=0;command_at=HAL_GetTick()-120U;
    note("等待应答");
}
static void rx_poll(void)
{
    CAN_RxHeaderTypeDef h;uint8_t d[8],n=0;uint32_t now=HAL_GetTick();
    if(__HAL_CAN_GET_FLAG(&hcan,CAN_FLAG_FOV0)) __HAL_CAN_CLEAR_FLAG(&hcan,CAN_FLAG_FOV0);
    while(n++<8 && HAL_CAN_GetRxFifoFillLevel(&hcan,CAN_RX_FIFO0)) {
        if(HAL_CAN_GetRxMessage(&hcan,CAN_RX_FIFO0,&h,d)!=HAL_OK) break;
        if(h.IDE!=CAN_ID_STD || h.RTR!=CAN_RTR_DATA || h.DLC!=8) continue;
        if(h.StdId==0x280 && d[0]==2) {
            if(!online || !token_known || token!=d[2]) {
                if(pending) note("结果未知");
                disarm();auto_mode=0;pending=0;token=d[2];token_known=1;
            }
            rx_at=now;online=1;auto_reported=d[6]&1U;status_flags=d[1];status_faults=d[3];
        } else if(h.StdId==0x281 && pending && d[0]==command_data[0] && d[1]==command_data[1] && d[3]==token) {
            pending=0;
            note(d[2]==0?"执行成功":d[2]==1?"参数错误":d[2]==2?"镜组离线":d[2]==3?"设备忙碌":"执行失败");
        } else if(h.StdId==0x282 && d[0]>=1 && d[0]<=2) {
            unsigned int i=d[0]-1;
            feedback_valid[i]=d[1];feedback_at[i]=now;
            feedback_speed[i]=(int16_t)(d[2]|d[3]<<8);feedback_encoder[i]=(uint16_t)(d[4]|d[5]<<8);
        }
    }
    if(online && (uint32_t)(now-rx_at)>350U) {online=0;auto_mode=auto_reported=0;pending=0;disarm();note("通信离线");}
    if(pending && (uint32_t)(now-command_at)>=120U) {
        if(attempts>=3) {pending=0;note("结果未知");}
        else if(can_tx(0x211,command_data)) {++attempts;command_at=now;}
    }
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
    unsigned int i;
    if(h!=&hadc1) return;
    for(i=0;i<3;++i) raw[i]=(uint16_t)((raw[i]*3U+adc_dma[i]+2U)/4U);
    adc_at=HAL_GetTick(); if(adc_samples<16) ++adc_samples;
}
static void inputs(void)
{
    unsigned int i;uint32_t at=adc_at,now=HAL_GetTick();uint8_t b;
    adc_valid=adc_samples>=16 && (int32_t)(now-at)<50;
    for(i=0;i<3;++i) {
        int32_t delta=(int32_t)raw[i]-settings.center[i],v=0;
        if(delta>(int32_t)settings.deadzone) v=(delta-settings.deadzone)*1000/(4095-settings.center[i]-settings.deadzone);
        else if(delta<-(int32_t)settings.deadzone) v=(delta+settings.deadzone)*1000/(settings.center[i]-settings.deadzone);
        if(v>1000) v=1000;
        if(v< -1000) v= -1000;
        axis[i]=(int16_t)((settings.reverse&(1U<<i))?-v:v);
    }
    b=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_2)==GPIO_PIN_RESET;
    if(b!=button_raw) {button_raw=b;button_at=now;}
    /* Release is immediate; only the press requires 20ms debounce. */
    if(!b) {button=0;armed=0;if(centered() && adc_valid && !screen && !locked && online && !pending) release_seen=1;}
    else if((uint32_t)(now-button_at)>=20U) {
        if(!button && release_seen && centered() && !screen && !locked && online && !pending) armed=1;
        button=1;release_seen=0;
    }
    if(!adc_valid || screen || locked || !online || pending) armed=0;
}
static char scan_key(void)
{
    unsigned int r,c,count=0;char found=0;
    for(r=0;r<4;++r) {
        HAL_GPIO_WritePin(GPIOB,scan_pins[r],GPIO_PIN_RESET);
        for(c=0;c<100;++c) __NOP();
        for(c=0;c<5;++c) if(HAL_GPIO_ReadPin(read_ports[c],read_pins[c])==GPIO_PIN_RESET) {found=keymap[r][c];++count;}
        HAL_GPIO_WritePin(GPIOB,scan_pins[r],GPIO_PIN_SET);
    }
    return count==1?found:count?0x7f:0;
}
static unsigned int item_count(void)
{
    unsigned int n=0;while(n<7 && items[screen-2][n]) ++n;return n;
}
static int numeric_item(void)
{
    return (screen==2 && selection<3) || (screen==3 && selection==2) ||
        (screen==4 && selection==0) || screen==6 || (screen==8 && selection==1);
}
static int32_t current_value(void)
{
    if(screen==2) return selection==0?settings.gear:settings.max_speed[selection-1];
    if(screen==3) return settings.lens_max;
    if(screen==4) return iris_target;
    if(screen==8) return settings.deadzone;
    return values[selection];
}
static void apply_value(void)
{
    int32_t low=0,high=0;
    if(screen==2) {low=selection?1:0;high=selection==1?3000:selection==2?6000:2;}
    else if(screen==3) {low=1;high=24;}
    else if(screen==4) high=1023;
    else if(screen==6) {low= -10000;high=10000;}
    else if(screen==8) {low=60;high=500;}
    if(edit_value<low || edit_value>high) {note("参数超限");return;}
    if(screen==2) {if(selection==0)settings.gear=(uint8_t)edit_value;else settings.max_speed[selection-1]=(uint16_t)edit_value;}
    else if(screen==3) settings.lens_max=(uint16_t)edit_value;
    else if(screen==4) iris_target=(uint16_t)edit_value;
    else if(screen==8) settings.deadzone=(uint16_t)edit_value;
    else if(screen==6) {values[selection]=edit_value;issue((uint8_t)(5+selection),edit_value);editing=0;return;}
    editing=0;note("已修改待保存");
}
static void activate(void)
{
    if(numeric_item()) {editing=1;cursor=0;new_input=1;edit_value=current_value();return;}
    if(screen==2) {
        if(selection==3 || selection==4) {settings.reverse^=(uint8_t)(1U<<(selection-3));note(settings.reverse&(1U<<(selection-3))?"反向已开":"反向已关");}
        else save_settings();
    } else if(screen==3) {
        if(selection<2) {focus=selection==1;note(focus?"已选对焦":"已选变焦");}
        else if(selection==3) {settings.reverse^=4;note(settings.reverse&4?"反向已开":"反向已关");}else save_settings();
    } else if(screen==4) issue(selection==1?2:3,selection==1?iris_target:0);
    else if(screen==5) issue(4,selection==0);
    else if(screen==7) issue(1,selection==1);
    else if(screen==8) {
        if(selection==0) {calibrating=1;calibration_count=0;memset(calibration_sum,0,sizeof(calibration_sum));note("松开摇杆采集");}
        else if(selection==2) save_settings();
        else if(selection==3) screen=10;
        else if(selection==4) screen=11;
    } else if(screen==9) screen=(uint8_t)(12+selection);
}
static void key_event(char k)
{
    static char key_label[18];
    if(k=='#') {auto_mode=0;locked^=1;disarm();screen=0;editing=0;calibrating=0;pending=0;if(locked)issue(8,0);else motion_tx();note(locked?"停止并锁定":"已解除锁定");return;}
    if(screen==11 && k!='E') {snprintf(key_label,sizeof(key_label),"按键:%c",k);note(key_label);return;}
    if(k=='E') {
        disarm();calibrating=0;
        if(editing) {editing=0;return;}
        screen=screen>=12?9:screen>9?8:screen>1?1:0;selection=0;return;
    }
    if(!screen) {
        if(k=='B') {
            if(!auto_mode && (!online || locked || (status_flags&16U))) {
                note(!online?"通信离线":"停止并锁定");
                return;
            }
            auto_mode^=1;disarm();motion_tx();note(auto_mode?"自动追踪已开启":"手动 请重新使能");
        }
        if(k=='A') {focus^=1;disarm();motion_tx();note(focus?"已选对焦":"已选变焦");}
        if(k=='*') {auto_mode=0;screen=1;selection=0;disarm();motion_tx();}
        return;
    }
    if(editing) {
        int32_t step=1;unsigned int i;for(i=0;i<cursor;++i)step*=10;
        if(k=='L' && cursor<4)++cursor;
        if(k=='R' && cursor>0)--cursor;
        if(k=='U' && edit_value<100000)edit_value+=step;
        if(k=='D' && edit_value> -100000)edit_value-=step;
        if(k=='A' && screen==6)edit_value= -edit_value;
        if(k=='B') {edit_value=0;new_input=1;}
        if(k>='0' && k<='9') {
            int sign=edit_value<0?-1:1;int32_t v=edit_value<0?-edit_value:edit_value;
            if(new_input) {v=0;new_input=0;}
            if(v<10000)edit_value=sign*(v*10+k-'0');
        }
        if(k=='N') apply_value();
        return;
    }
    if(screen==1) {
        if(k=='U')selection=(uint8_t)((selection+7)%8);
        if(k=='D')selection=(uint8_t)((selection+1)%8);
        if(k=='N') {screen=(uint8_t)(selection+2);selection=0;}
    } else if(screen<10) {
        unsigned int n=item_count();
        if(k=='U')selection=(uint8_t)((selection+n-1)%n);
        if(k=='D')selection=(uint8_t)((selection+1)%n);
        if(k=='N')activate();
    }
}
static void keyboard_poll(void)
{
    static char previous,stable;static uint32_t changed;static uint8_t blocked;
    char k=scan_key();uint32_t now=HAL_GetTick();
    if(k==0x7f) blocked=1;
    if(blocked && k) return;
    if(!k) blocked=0;
    if(k!=previous) {previous=k;changed=now;}
    if((uint32_t)(now-changed)>=25U && k!=stable) {
        stable=k;if(k && k!=0x7f)key_event(k);
    }
    /* Any multi-key combination suppresses input until a clean release. */
}
static void draw(void)
{
    char line[64];unsigned int i;
    oled_clear();
    if(!screen) {
        oled_text(0,!online?"云台 CAN离线":auto_mode!=auto_reported?"模式切换中":auto_reported?"自动 CAN在线":"手动 CAN在线");
        snprintf(line,sizeof(line),"俯仰%+d 水平%+d",axis[0]/100,axis[1]/100);oled_text(1,line);
        snprintf(line,sizeof(line),"%s %s",focus?"对焦":"变焦",locked?"锁定":auto_mode?"免使能":armed?"使能":"禁用");oled_text(2,line);
        snprintf(line,sizeof(line),"激光%s 镜组%s",online?(status_flags&2?"开":"关"):"?",online?(status_flags&1?"就绪":"离线"):"?");oled_text(3,line);
    } else if(editing) {
        oled_text(0,items[screen-2][selection]);
        if(screen==2 && selection==0 && edit_value>=0 && edit_value<=2)
            snprintf(line,sizeof(line),"%ld %s",(long)edit_value,edit_value==0?"低速":edit_value==1?"中速":"高速");
        else snprintf(line,sizeof(line),"%+ld 位%u",(long)edit_value,cursor);
        oled_text(1,line);
        oled_text(2,screen==6?"F1正负 F2清零":screen==2 && selection?"输出0.01度/秒":"上下调整数字");oled_text(3,"确认执行 退取消");
    } else if(screen==1 || screen<10) {
        unsigned int total=screen==1?8:item_count(),start=(selection/3)*3;
        oled_text(0,screen==1?"功能菜单":categories[screen-2]);
        for(i=0;i<3 && start+i<total;++i) {
            snprintf(line,sizeof(line),"%c%s",start+i==selection?'>':' ',screen==1?categories[start+i]:items[screen-2][start+i]);oled_text((uint8_t)(i+1),line);
        }
    } else if(screen==10) {
        oled_text(0,"摇杆原始数值");
        for(i=0;i<3;++i) {snprintf(line,sizeof(line),"PA%u:%u C:%u",i==2?3:i,raw[i],settings.center[i]);oled_text((uint8_t)(i+1),line);}
    } else if(screen==11) {oled_text(0,"键盘测试");oled_text(1,"逐个按键测试");oled_text(2,message);oled_text(3,"Esc返回");}
    else if(screen==12) {
        oled_text(0,online?"CAN连接正常":"CAN通信离线");
        snprintf(line,sizeof(line),"轴应答异常:%u",status_faults);oled_text(1,line);
        oled_text(2,adc_valid?"摇杆采集正常":"摇杆采集异常");
        snprintf(line,sizeof(line),"反向:%u 档位:%u",settings.reverse,settings.gear);oled_text(3,line);
    } else {
        i=screen-13;oled_text(0,i?"水平轴反馈":"俯仰轴反馈");
        if(!online || !feedback_valid[i] || (uint32_t)(HAL_GetTick()-feedback_at[i])>500U)oled_text(1,"反馈未知");
        else {snprintf(line,sizeof(line),"速度:%d度/秒",feedback_speed[i]);oled_text(1,line);snprintf(line,sizeof(line),"编码器:%u",feedback_encoder[i]);oled_text(2,line);}
        oled_text(3,"电机轴原始反馈");
    }
    if((uint32_t)(HAL_GetTick()-message_at)<1500U && screen!=11)oled_text(3,message);
}
static int try_start_can(void)
{
    CAN_FilterTypeDef f={0};
    f.FilterBank=0;f.FilterMode=CAN_FILTERMODE_IDMASK;f.FilterScale=CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh=0x280U<<5;f.FilterMaskIdHigh=0x7FCU<<5;f.FilterMaskIdLow=6;
    f.FilterFIFOAssignment=CAN_FILTER_FIFO0;f.FilterActivation=ENABLE;
    if(HAL_CAN_ConfigFilter(&hcan,&f)==HAL_OK && HAL_CAN_Start(&hcan)==HAL_OK) return 1;
    MX_CAN_Init();
    return HAL_CAN_ConfigFilter(&hcan,&f)==HAL_OK && HAL_CAN_Start(&hcan)==HAL_OK;
}
void controller_init(void)
{
    unsigned int i;
    memcpy(&settings,(void *)SETTINGS_ADDRESS,sizeof(settings));
    /* Migrate old motor-axis speed settings while preserving calibration,
     * directions and gear. Apply the newly requested output-axis maxima. */
    if(settings.magic==LEGACY_SETTINGS_MAGIC && settings.crc==checksum(&settings)) {
        settings.magic=SETTINGS_MAGIC;
        settings.max_speed[0]=3000;settings.max_speed[1]=6000;
        settings.crc=checksum(&settings);
    }
    if(!settings_valid(&settings)) {
        memset(&settings,0,sizeof(settings));for(i=0;i<3;++i)settings.center[i]=2048;
        settings.deadzone=120;settings.max_speed[0]=3000;settings.max_speed[1]=6000;settings.lens_max=8;
    }
    HAL_ADCEx_Calibration_Start(&hadc1);
    if(HAL_ADC_Start_DMA(&hadc1,(uint32_t *)adc_dma,3)!=HAL_OK || HAL_TIM_Base_Start(&htim3)!=HAL_OK) Error_Handler();
    can_retry_at=HAL_GetTick();
    can_started=(uint8_t)try_start_can();
    HAL_Delay(100);oled_init();note("请回中再按使能");
}
void controller_poll(void)
{
    uint32_t now=HAL_GetTick();
    if(!can_started && (uint32_t)(now-can_retry_at)>=200U) {
        can_retry_at=now;can_started=(uint8_t)try_start_can();
    }
    inputs();rx_poll();
    if((uint32_t)(now-scan_at)>=5U) {scan_at=now;keyboard_poll();}
    if((uint32_t)(now-tx_at)>=20U) {
        unsigned int i;tx_at=now;if(token_known)motion_tx();
        if(calibrating && adc_valid && !button_raw) {
            for(i=0;i<3;++i)calibration_sum[i]+=raw[i];
            if(++calibration_count>=32) {
                uint8_t ok=1;for(i=0;i<3;++i)if(calibration_sum[i]/32<700 || calibration_sum[i]/32>3400)ok=0;
                if(ok)for(i=0;i<3;++i)settings.center[i]=(uint16_t)(calibration_sum[i]/32);
                calibrating=0;note(ok?"校准完成请保存":"校准失败");
            }
        }
    }
    if((uint32_t)(now-display_at)>=200U) {display_at=now;draw();}
    /* A single 16-byte transfer per pass keeps PA2 and CAN service responsive. */
    oled_poll();
}
