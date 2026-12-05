/* 变焦(M1)/对焦(M2)步数追踪、两段式光耦限位回零(PA12/PA11)、运行限位保护、
 * 换向回差补偿及二维(变焦×测距)内置标定表自动对焦。仅 LensTask 调用。 */
#ifndef LENS_AUTOFOCUS_H
#define LENS_AUTOFOCUS_H
#include <stdint.h>

#define LENS_AF_MAX_ZOOM_PTS 16U
#define LENS_AF_MAX_DIST_PTS 5U

/* 自动变焦外部运行门控位（传入 lens_af_poll 的 az_gate）。 */
#define LENS_AZ_GATE_TRACK  1U /* 允许根据 $DTRK 目标框大小自动变焦 */
#define LENS_AZ_GATE_SEARCH 2U /* 自动跟踪模式下连续无目标超时允许退回广角重捕 */

typedef int (*lens_move_fn_t)(unsigned int motor, int32_t signed_steps);

/* 上电初始化：直接加载代码内置的双列实测标定表与回差参数，换新芯片烧录即用。 */
void lens_af_init(void);

/* 通知某电机实际完成了一批步数（CCW 为正，CW 为负），更新逻辑步数坐标。 */
void lens_af_on_steps(unsigned int motor, int32_t signed_steps);

/* 通知正常运动中触发限位开关(0V)：重锚定该轴逻辑坐标为 0（限位点）。 */
void lens_af_on_limit_hit(unsigned int motor);

/* 通知发生 MOTOR_TIMING 等丢步故障：清零 homed 标志并中止回零/自动对焦。 */
void lens_af_on_fault(void);

/* 通知操作员手动推动了变焦轴(M1)：立即暂停自动变焦 2.5 秒，保证手动优先且不影响 M2 跟焦。 */
void lens_af_on_manual_zoom(uint32_t now);

/* 通知操作员手动推动了对焦轴(M2)：立即暂停自动对焦 2 秒，保证手动优先。 */
void lens_af_on_manual_focus(uint32_t now);

/* 通知光圈开闭状态与目标值：开启光圈时按光学倍率自动补偿球差焦点漂移，关闭时撤除偏置。 */
void lens_af_set_iris(uint8_t enabled, uint16_t target);

/* 通知发生了 STOP / 急停：中止进行中的回零或绝对定位任务。 */
void lens_af_on_stop(void);

/* 判断当前限位状态是否禁止该电机向 signed_steps 方向继续运动（非回零状态下防超程）。
 * lim_mask: bit0=M1变焦限位(PA12==0V), bit1=M2对焦限位(PA11==0V)。 */
int lens_af_limit_blocks(unsigned int motor, int32_t signed_steps, uint8_t lim_mask);

/* 已回零后按 max_steps 软限位裁剪远离限位方向的步数，防止摇杆顶死远端机械限位导致失步。 */
int32_t lens_af_clamp_move(unsigned int motor, int32_t signed_steps);

/* 自动对焦启用时，按当前变焦×距离曲线局部斜率动态约束单拍 M1 步数，保证 M2 同一 VD 周期内 1:1 跟上不虚焦。 */
int32_t lens_af_limit_zoom_step(int32_t signed_steps, uint8_t chunk_cap);

/* 通知当前 VD 周期 M1 正在排队/执行的有符号步数，供 M2 前馈预判同帧启动跟焦（消除一拍滞后）。 */
void lens_af_set_zoom_inflight(int32_t signed_motor_steps);

/* 查询某轴指向限位开关的电机方向：-1=CW(负), +1=CCW(正)。 */
int8_t lens_af_home_dir(unsigned int motor);

/* 在 LensTask 轮询调用：推进两段式光耦回零、绝对定位、目标大小自动变焦及二维自动对焦。
 * busy_mask: bit0=M1忙, bit1=M2忙；lim_mask: bit0=PA12触发, bit1=PA11触发。 */
void lens_af_poll(uint32_t now, uint8_t connected, uint8_t busy_mask, uint8_t lim_mask,
                  uint8_t inhibit, uint8_t az_gate, lens_move_fn_t move_fn);

/* 查询当前状态（供诊断/遥测/云台自适应增益/开机初始化隔离使用）。 */
uint8_t lens_af_is_homed(void);
uint8_t lens_af_is_homing(void);
uint8_t lens_af_is_initializing(void);
uint8_t lens_af_init_failed(void);
uint8_t lens_af_is_enabled(void);
uint8_t lens_af_wants_range(void);
int32_t lens_af_pos(unsigned int motor);

/* 返回当前变焦位置相对最广角端的等效光学放大倍率（千分值，1000=1.00x；未回零时返回 1000）。 */
uint16_t lens_af_zoom_mag_permille(void);

/* 给定变焦步数与距离(0.1m单位 dm)，通过二维(非均匀四点三次平滑曲线 × 1/距离)插值计算目标对焦步数。 */
int32_t lens_af_lookup(int32_t zoom_pos, uint16_t dist_dm);

/* 处理 USART6 的 LENS 控制台命令。allow_config=0 时仅允许 LENS STATUS/TABLE 只读查询。
 * 返回 1 表示已识别并处理，返回 0 表示非 LENS 命令。 */
int lens_af_console(const char *line, int allow_config, uint8_t connected, uint8_t busy_mask,
                    uint8_t lim_mask, lens_move_fn_t move_fn);

#endif
