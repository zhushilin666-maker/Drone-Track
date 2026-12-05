/* 解析 Jetson 的 DTRK v1 视觉 ASCII 报文，只发布观测与比例速度，不直接操作电机。 */
#include "vision_track.h"
#include <string.h>

/* 保存最近一条通过格式、CRC 和序号检查的目标观测。 */
static vision_track_state_t state;
/* 帧缓存最多 256 字节，额外一个字节供字符串结束符使用。 */
static char packet[257];
/* 记录正在组装的报文长度。 */
static uint16_t used;
/* 记录当前报文首字节在 F407 的到达时间。 */
static uint32_t packet_at;

/* 报文不合法时累计拒绝数、撤销观测有效性并清空组帧长度。 */
static void reject(void) { ++state.rejected; state.valid=0; used=0; }
/* 串口接收错误调用此接口，使当前观测和半包失效。 */
void vision_track_fault(void) { reject(); }
/* 初始化整个解析状态和报文缓存长度。 */
void vision_track_reset(void) { memset(&state,0,sizeof(state)); used=0; }
/* 供同一任务读取最近的视觉解析状态。 */
const vision_track_state_t *vision_track_state(void) { return &state; }

/* CRC-16/CCITT-FALSE：覆盖 DTRK 到最后一个数值，不包括美元符号、星号和帧尾。 */
static uint16_t crc16(const char *s, unsigned int n)
{
    /* 设置 CCITT-FALSE 初始值并准备字节、位循环变量。 */
    uint16_t crc=0xffffU; unsigned int i,j;
    for (i=0;i<n;++i) {
        /* 将当前字节异或到 CRC 高字节。 */
        crc^=(uint16_t)((uint16_t)(uint8_t)s[i]<<8);
        /* 逐位左移；原最高位为 1 时异或多项式 0x1021。 */
        for (j=0;j<8;++j) crc=(uint16_t)((crc&0x8000U)?((uint32_t)crc<<1)^0x1021U:(uint32_t)crc<<1);
    }
    /* 返回 16 位 CRC 校验结果。 */
    return crc;
}
static int hex(char c)
{
    /* 将十六进制数字字符转成 0 到 9。 */
    if (c>='0' && c<='9') return c-'0';
    /* 将大写十六进制字符转成 10 到 15。 */
    if (c>='A' && c<='F') return c-'A'+10;
    /* 同时接受小写十六进制 CRC 字符。 */
    if (c>='a' && c<='f') return c-'a'+10;
    /* 非法十六进制字符返回错误。 */
    return -1;
}
/* 完整帧依次验证名称、长度、CRC、15 个十进制字段、范围及状态一致性。
 * 字段包含版本、序号、帧号、主机时间、年龄、状态、目标编号、原始/平滑中心、宽高和置信度。 */
static int decode(uint32_t now)
{
    /* 准备解析指针、15 个数字字段、临时数字和序号差。 */
    char *s,*star; uint32_t v[15], n, delta; unsigned int i;
    /* 准备报文 CRC、单个十六进制字符及会话启动标志。 */
    uint16_t crc=0; int h; uint8_t startup;
    /* 拒绝长度不足或未以实际 CRLF 结束的报文。 */
    if (used<14U || packet[used-2]!='\r' || packet[used-1]!='\n') return 0;
    /* 添加字符串结束符，并查找 CRC 前的星号。 */
    packet[used]=0; star=strchr(packet,'*');
    /* 检查报文名称、星号位置以及四位 CRC 与帧尾长度。 */
    if (!star || star!=packet+used-7 || strncmp(packet,"$DTRK,",6)) return 0;
    /* 逐位解析星号后的四个十六进制字符。 */
    for (i=1;i<=4;++i) { h=hex(star[i]); if (h<0) return 0; crc=(uint16_t)((crc<<4)|(unsigned int)h); }
    /* 校验载荷 CRC，失败时整帧不能参与控制。 */
    if (crc16(packet+1,(unsigned int)(star-packet-1))!=crc) return 0;
    /* 跳过美元符号、消息名和逗号，指向版本字段。 */
    s=packet+6;
    /* 依协议顺序解析 15 个无符号十进制字段。 */
    for (i=0;i<15;++i) {
        /* 每个字段必须至少有一个数字，不接受符号或空字段。 */
        n=0; if (*s<'0' || *s>'9') return 0;
        do {
            /* 取得当前字符对应的十进制数字。 */
            uint32_t digit=(uint32_t)(*s-'0');
            /* 在乘十相加之前检查 uint32 是否会溢出。 */
            if (n>(0xffffffffU-digit)/10U) return 0;
            /* 累积当前字段并向下一个字符移动。 */
            n=n*10U+digit; ++s;
        } while (*s>='0' && *s<='9');
        /* 保存完整解析出的第 i 个字段。 */
        v[i]=n;
        /* 前 14 个字段后必须恰好有逗号分隔。 */
        if (i<14U) { if (*s++!=',') return 0; }
        /* 最后一个数字之后必须立即是星号，禁止多余字段。 */
        else if (s!=star) return 0;
    }
    /* 仅接受版本 1、定义过的状态，以及与 TRACKING 对应的有效位。 */
    if (v[0]!=1U || v[5]>5U || v[6]!=(uint32_t)(v[5]==1U)) return 0;
    /* 坐标、宽高、置信度必须在范围内；无效观测的七个数值必须为零。 */
    for (i=8;i<15;++i) if (v[i]>1000000U || (!v[6] && v[i])) return 0;
    /* 按 uint32 模运算拒绝重复或旧 seq；断线超时或 SEARCHING 启动帧允许建立新会话。 */
    /* 识别启动 SEARCHING 帧，用于允许 Jetson 重新启动后的序号归零。 */
    startup=v[5]==0U && v[1]==0U && v[2]==0U && v[7]==0U;
    /* 使用无符号差值判断序号是否前进，兼容 uint32 回绕。 */
    delta=v[1]-state.seq;
    /* 尚未断线且不是启动帧时继续检查序号，下一行用模运算拒绝重复和旧报文。 */
    if (state.have_seq && (uint32_t)(now-state.received_ms)<=VISION_TIMEOUT_MS && !startup &&
        (!delta || delta>=0x80000000U)) { ++state.old_packets; return 1; }
    /* 保存已接受帧的序号、目标编号和状态。 */
    state.have_seq=1; state.seq=v[1]; state.track_id=v[7]; state.status=(uint8_t)v[5];
    /* 保存 F407 接收时刻及 Jetson 报文提供的编码前观测年龄。 */
    state.received_ms=now; state.age_ms=v[4];
    /* Rounded-up 8N1 wire time, conservatively added to the host age. */
    /* 依据 USART1 8N1 和帧长估算串口线传输时间并向上取整。 */
    state.wire_ms=((uint32_t)used*10000U+VISION_UART_BAUD-1U)/VISION_UART_BAUD;
    /* 使用未平滑的原始检测中心 (raw_cx, raw_cy)，避免与 F407 端 Singer-KF 叠加产生双重相位滞后；同时保存目标框宽高与置信度。 */
    state.cx=v[8]; state.cy=v[9];
    state.width=v[12]; state.height=v[13]; state.confidence=v[14];
    /* 仅正确且未过期的有效观测参与控制；不直接相减 Jetson 与 MCU 的不同本地时钟。 */
    /* 只有协议标记有效且 Jetson 编码年龄未超限时，才继续检查线传输时间。 */
    state.valid=(uint8_t)(v[6] && v[4]<=VISION_MAX_AGE_MS &&
        state.wire_ms<=VISION_MAX_AGE_MS-v[4]);
    /* 累计通过完整协议及序号检查的报文数。 */
    ++state.accepted;
    return 1;
}
/* 美元符号开始组帧并可重同步；CRLF 结束；半包超时或超过 256 字节会丢弃。 */
void vision_track_feed(uint8_t byte, uint32_t now)
{
    /* 已有半包超时则丢弃，避免把不同时刻的字节拼成一帧。 */
    if (used && (uint32_t)(now-packet_at)>VISION_PACKET_TIMEOUT_MS) reject();
    /* 遇到帧头立即从当前位置重新组帧，并记录本地开始时间。 */
    if (byte=='$') { used=0; packet_at=now; }
    /* 尚未遇到帧头时忽略前导噪声。 */
    else if (!used) return;
    /* 超出协议长度上限则拒绝该帧。 */
    if (used>=256U) { reject(); return; }
    /* 把本字节追加到组帧缓存。 */
    packet[used++]=(char)byte;
    /* 收到换行时尝试解码；CR、CRC 等仍需在解码中验证。 */
    if (byte=='\n') { if (!decode(now)) reject(); used=0; }
}
void vision_track_poll(uint32_t now)
{
    /* 已有半包超时则丢弃，避免把不同时刻的字节拼成一帧。 */
    if (used && (uint32_t)(now-packet_at)>VISION_PACKET_TIMEOUT_MS) reject();
    /* 已有有效目标若本地通信超时或总年龄超限，撤销有效状态。 */
    if (state.valid && ((uint32_t)(now-state.received_ms)>VISION_TIMEOUT_MS ||
        (uint32_t)(now-state.received_ms)>VISION_MAX_AGE_MS-state.age_ms-state.wire_ms)) state.valid=0;
}
static int32_t speed(int32_t error, int32_t max)
{
    /* 中心容差范围内比例项置零，减小小偏差引起的抖动。 */
    if (error>=-VISION_DEADBAND && error<=VISION_DEADBAND) return 0;
    /* 64-bit intermediate: 500000 * 20000 exceeds signed 32-bit. */
    /* Continuous deadband: no velocity jump at its boundary. */
    /* 容差外扣除死区宽度，使比例输出在死区边界连续。 */
    error=error>0?error-VISION_DEADBAND:error+VISION_DEADBAND;
    /* 将中心误差映射成电机轴比例速度，采用 64 位中间值避免溢出。 */
    return (int32_t)((int64_t)error*max/(500000L-VISION_DEADBAND));
}
/* 使用平滑中心与连续死区计算比例速度；现场方向为下偏正俯仰、右偏负水平。 */
void vision_track_command(int32_t *pitch, int32_t *yaw, uint32_t now)
{
    /* 计算速度前先更新观测时效，默认两个轴均输出零。 */
    vision_track_poll(now); *pitch=*yaw=0;
    /* 视觉无效时不根据旧中心计算运动。 */
    if (!state.valid) return;
    /* Axis signs corrected from hardware tracking feedback: down +pitch, right -yaw. */
    /* 下方目标对应正俯仰比例速度。 */
    *pitch=speed((int32_t)state.cy-500000L,VISION_PITCH_P_SCALE);
    /* 右侧目标对应负水平比例速度，使用独立水平比例基准。 */
    *yaw=-speed((int32_t)state.cx-500000L,VISION_YAW_P_SCALE);
}

