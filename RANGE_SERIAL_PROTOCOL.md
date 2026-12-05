# F407 → Jetson 激光测距上报（DRNG v1）

仅修改 F407；Jetson 的接收解析需按本协议另行对接。现有 Jetson → F407 DTRK 视觉报文保持不变，两方向全双工独立运行。

## 接线与调度

USART1：115200、8N1、无流控。F407 PA9 TX → Jetson RX；Jetson TX → F407 PA10 RX；共地。不要将 PA9 与对端 TX 相接。

LensTask 的 vision_uart_poll 每 100ms 尝试发送一帧（约 10Hz）。USART1 TXE 中断逐字节发出，不在控制任务等待线传输，也不调用 HAL_UART_Transmit。最多保留一条正在发送的报文；忙时不积压，空闲后重新获取最新快照。测距数据由 SensorTask 发布一致快照，测距传感器仍接 USART2。

## 报文

```text
$DRNG,1,seq,mcu_ms,sample_seq,age_ms,enabled,seen,valid,distance_mm,function,status*CRC16\r\n
```

| 字段 | 定义 |
| --- | --- |
| 1 | 协议版本 |
| seq | F407 已排入发送的报文序号，从 0 开始，uint32 回绕 |
| mcu_ms | 报文生成时 MCU HAL 毫秒时钟，uint32 回绕；不是 Jetson 时钟 |
| sample_seq | 每收到一帧校验通过的 0x88/0x89 测距结果递增，包括失败结果；相同值表示重复上报同一次测量 |
| age_ms | 最近测距结果在 F407 解析后经过的时间；从未收到或重新开启后尚无结果为 4294967295 |
| enabled | 1=测距模块已通过 RANGE ON 使能；0=关闭 |
| seen | 1=已有测距结果；重新 RANGE ON 会清零，关闭后可能保留历史 seen |
| valid | 1=已使能、已收到结果、状态成功且年龄不超过 1000ms；否则为 0 |
| distance_mm | 毫米，原始 distance_dm×100；valid=0 时强制为 0，不能当作零距离使用 |
| function | 最近一次测距结果的功能码，十进制 136=0x88（单次）、137=0x89（连续）；未收到结果时为 0 |
| status | 最近一次测距结果的原始状态码；1=成功；其余值结合传感器协议解释 |

所有字段为无符号十进制整数。CRC 文本为四位大写十六进制。末尾为实际 CR LF 两字节。上报 heartbeat 不代表传感器每 100ms 产生新测量，应根据 sample_seq 和 age_ms 判断新鲜度。失效超时定义在 Core/Inc/sensors.h 的 SENSORS_RANGE_TIMEOUT_MS（默认 1000ms）。原始距离为 uint16 的 0.1m，换算最大值 6553500mm。

## CRC

CRC-16/CCITT-FALSE：多项式 0x1021，初值 0xFFFF，不反射，最终异或 0。覆盖 DRNG 的 D 到 status 最后一个数字，不含 $、*、CRC 文本和 CR LF，与 DTRK 的 CRC 参数一致。标准向量 ASCII 123456789 → 29B1。

例：

```text
$DRNG,1,0,1000,7,24,1,1,1,12300,137,1*959B
```

实际发送还带 CR LF。例中距离为 12300mm=12.3m、数据年龄 24ms、连续测距成功。

## 启动采集与验证

r19 固件上电即上报 DRNG 状态；收到有效 DTRK 目标后自动使能测距模块，等待至少 250ms 后启动连续测距。无需手动发送开启命令。仍可通过 USART6 PC6/PC7（115200）手动调试：

1. 发送 `RANGE ON`，使能模块。
2. 等待至少 250ms 后发送 `RANGE START`；或发送 `RANGE SINGLE` 获取一次结果。
3. Jetson RX 应持续收到 DRNG；发送 `RANGE STATUS` 核对原始 distance_dm。
4. 发送 `VISIONSTAT` 或 `TRACKSTAT`，查看新增 RANGE_TX queued/bytes/busy 计数。queued 表示报文已排入，bytes 表示已写入 USART 数据寄存器，不保证对端收到。
5. 超过 1s 没有新结果、模块失败或关闭时应看到 valid=0、distance_mm=0。开启后未收到结果时 seen=0。

主机测试覆盖 CRC 完整字节串、mm 换算、无效距离清零、10Hz 限频、发送忙时不积压、RX 与 TX 并行、时钟回绕以及快照过期/关闭。Keil 编译链接通过后产物为 Output/Remote_Control/F407_Remote.hex；尚需实机检查串口电平、接线和 Jetson 接收。

## r19 识别到目标后自动测距

vision_uart_poll 在解析、CRC/序号/年龄检查后，将视觉 valid 状态传给 SensorTask。只有有效、未过期的 TRACKING 观测触发自动测距；无需 F2 自动云台模式或 PA2，也不依赖 IMU 有效性。SensorTask 独占测距 GPIO 和 USART2：目标出现后拉高 PE2，等待 250ms 预热，再发 0x89 连续测距。USART1 的 DRNG 格式和 10Hz 调度不变。

目标连续无效超过约 500ms 时，仅关闭由自动逻辑接管的测距模块并使距离无效；恢复有效目标后重新预热并启动。LensTask 若超过 100ms 没有更新目标状态，也按目标失效处理。发送连续测距命令发生本地 UART 错误时最多每 500ms 重试一次；发送成功不保证模块应答。

手动测距命令优先。手动 RANGE OFF/STOP 不会被同一段持续有效目标立即重新打开；目标丢失至少 500ms 后再次出现，才恢复自动接管。手动启动的测距不会被自动丢目标逻辑关闭。此逻辑不操作独立的 PA0 激光开关，也没有修改 Jetson/F103 代码。
