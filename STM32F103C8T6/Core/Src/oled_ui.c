#include "oled_ui.h"
#include "i2c.h"
#include "ui_font.h"
#include <string.h>

static uint8_t screen[1024], sending[1024], address, part;
static uint32_t retry_at;
static uint8_t present;
int oled_ready(void) { return present; }
void oled_clear(void) { memset(screen,0,sizeof(screen)); }
void oled_init(void)
{
    /* Vendor 1.29-inch IIC example: page mode, column offset zero, 0x3C.
     * Four-pin module has onboard reset. Also probe alternative 0x3D. */
    static const uint8_t init[]={0x00,0xae,0x00,0x10,0x40,0x81,0xcf,0xa1,0xc8,
        0xa6,0xa8,0x3f,0xd3,0x00,0xd5,0x80,0xd9,0xf1,0xda,0x12,0xdb,0x30,
        0x20,0x02,0x8d,0x14,0xaf};
    address=0x78; present=0;
    if (HAL_I2C_IsDeviceReady(&hi2c1,address,1,2)!=HAL_OK) address=0x7a;
    if (HAL_I2C_IsDeviceReady(&hi2c1,address,1,2)==HAL_OK &&
        HAL_I2C_Master_Transmit(&hi2c1,address,(uint8_t *)init,sizeof(init),3)==HAL_OK) present=1;
    retry_at=HAL_GetTick(); part=0;
}
void oled_text(uint8_t row,const char *text)
{
    unsigned int x=0;
    if (row>3) return;
    memset(screen+row*256,0,256);
    while (*text && x<128) {
        uint32_t cp=(uint8_t)*text++; unsigned int i,w=8,j; const uint8_t *bitmap=0;
        if ((cp&0xe0U)==0xe0U && text[0] && text[1]) {
            cp=((cp&15U)<<12)|(((uint8_t)text[0]&63U)<<6)|((uint8_t)text[1]&63U);text+=2;w=16;
        }
        for (i=0;i<UI_FONT_COUNT;++i) if (ui_font_codes[i]==cp) {bitmap=ui_font_bits[i];break;}
        if (!bitmap || x+w>128) break;
        for (j=0;j<w;++j) {
            screen[row*256+x+j]=bitmap[j];
            screen[row*256+128+x+j]=bitmap[16+j];
        }
        x+=w;
    }
}
void oled_poll(void)
{
    uint8_t packet[17],cmd[4]; unsigned int page,col;
    if (!present) { if ((uint32_t)(HAL_GetTick()-retry_at)>2000U) oled_init(); return; }
    if (!part) memcpy(sending,screen,1024);
    page=part/8; col=(part%8)*16;
    cmd[0]=0;cmd[1]=(uint8_t)(0xb0+page);cmd[2]=(uint8_t)(col&15);cmd[3]=(uint8_t)(0x10+(col>>4));
    packet[0]=0x40;memcpy(packet+1,sending+page*128+col,16);
    if (HAL_I2C_Master_Transmit(&hi2c1,address,cmd,4,2)!=HAL_OK ||
        HAL_I2C_Master_Transmit(&hi2c1,address,packet,17,2)!=HAL_OK) {
        present=0;retry_at=HAL_GetTick();return;
    }
    part=(uint8_t)((part+1)%64);
}
