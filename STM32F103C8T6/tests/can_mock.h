#include <stdint.h>
#include <string.h>
#include <assert.h>
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC,TransmitGlobalTime;} CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct {uint32_t FilterBank,FilterMode,FilterScale,FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow,FilterFIFOAssignment,FilterActivation,SlaveStartFilterBank;} CAN_FilterTypeDef;
typedef struct {uint32_t StdId; uint8_t data[8];} MockFrame;
static MockFrame in_frames[32],out_frames[128];
static unsigned int in_count,in_read,out_count;
static uint32_t tick;
static uint8_t overflow_flag;
static int hcan,hcan1;
#define HAL_OK 0
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
#define CAN_RX_FIFO0 0
#define CAN_FILTERMODE_IDMASK 0
#define CAN_FILTERSCALE_32BIT 0
#define CAN_FILTER_FIFO0 0
#define CAN_TX_MAILBOX0 1
#define CAN_TX_MAILBOX1 2
#define CAN_TX_MAILBOX2 4
#define CAN_FLAG_FOV0 1
#define ENABLE 1
#define __HAL_CAN_GET_FLAG(h,f) (overflow_flag)
#define __HAL_CAN_CLEAR_FLAG(h,f) (overflow_flag=0)
static uint32_t HAL_GetTick(void) {return tick;}
static int HAL_CAN_GetTxMailboxesFreeLevel(int *h) {(void)h;return 3;}
static uint32_t last_abort_mask;
static int HAL_CAN_AddTxMessage(int *c,CAN_TxHeaderTypeDef *h,uint8_t *d,uint32_t *m)
{(void)c;*m=(h->StdId==0x210)?CAN_TX_MAILBOX0:CAN_TX_MAILBOX1;assert(out_count<128);out_frames[out_count].StdId=h->StdId;memcpy(out_frames[out_count++].data,d,8);return 0;}
static int HAL_CAN_AbortTxRequest(int *h,int masks) {(void)h;last_abort_mask=(uint32_t)masks;return 0;}
static int HAL_CAN_GetRxFifoFillLevel(int *h,int fifo) {(void)h;(void)fifo;return in_count-in_read;}
static int HAL_CAN_GetRxMessage(int *c,int fifo,CAN_RxHeaderTypeDef *h,uint8_t *d)
{(void)c;(void)fifo;memset(h,0,sizeof(*h));h->DLC=8;h->StdId=in_frames[in_read].StdId;memcpy(d,in_frames[in_read++].data,8);return 0;}
static int HAL_CAN_ConfigFilter(int *c,CAN_FilterTypeDef *f) {(void)c;(void)f;return 0;}
static int HAL_CAN_Start(int *c) {(void)c;return 0;}
static void MX_CAN_Init(void) {}
static void queue_frame(uint16_t id,const uint8_t *d)
{assert(in_count<32);in_frames[in_count].StdId=id;memcpy(in_frames[in_count++].data,d,8);}
