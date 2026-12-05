# Jetson ↔ STM32F407 串口协议 v1

USART1，115200 baud，8 个数据位，1 个停止位，无校验，无流控，全双工。Jetson TX 接 F407 PA10（RX），Jetson RX 接 F407 PA9（TX），两端共地。Jetson 默认设备为 `/dev/ttyTHS1`。

Jetson 启动参数加 `--baudrate 115200`。8N1 每个方向的理论容量为 11520 字节/秒；100 Hz 时每周期平均预算为 115.2 字节，回传方向的 DIMU 与 DRNG 共享这一预算。实际帧率取决于报文长度和调度。

| 方向 | 帧名 | 用途与频率 |
| --- | --- | --- |
| Jetson → F407 | DTRK | 每次处理完图像发送一帧视觉观测，当前约 100 FPS |
| F407 → Jetson | DIMU | 正常每 10 ms 发起一次 IMU 读取，每个新快照发送一次，目标 100 Hz |
| F407 → Jetson | DRNG | 约每 100 ms 上报测距状态，10 Hz |

## 公共帧格式

ASCII，逗号分隔，整帧以 `$` 开始，以 `*HHHH` 和实际 CR LF（0x0D 0x0A）结束。HHHH 是四位大写十六进制 CRC-16/CCITT-FALSE，初值 0xFFFF，多项式 0x1021，不反射，最终异或 0。校验范围从帧名首字母至最后一个字段末尾。测试向量 `123456789` → `29B1`。接收端按帧名分流，校验失败丢弃，新的 `$` 可用于重新同步。下文其余数值均采用十进制。序号和毫秒时钟按 uint32 回绕，设备重启后重新建立时间和序号基准。

## DTRK v1 · 视觉观测

```text
$DTRK,1,seq,frame_id,host_ms,age_ms,status,valid,track_id,raw_cx,raw_cy,cx,cy,width,height,confidence*HHHH\r\n
```

- `seq` 为每帧递增的报文序号，`frame_id` 为相机帧号，`track_id` 为本次锁定编号。启动时发送 SEARCHING 帧，三个编号均为 0。
- `host_ms` 为 Jetson 取帧完成时刻相对进程启动的单调毫秒数，`age_ms` 为取帧完成到编码前经过的毫秒数。
- `status` 取 0 搜索、1 跟踪、2 暂时丢失、3 等待、4 停止、5 过期。仅 status=1 时 valid=1，其余状态 valid=0。
- `raw_cx/raw_cy` 为原始中心，`cx/cy` 为平滑中心，`width/height` 为框宽高。横纵方向分别按画面宽、高归一化，原点在左上，中心为 500000。上述六项及置信度均在 0 至 1000000 范围内。valid=0 时七项全部填 0。
- 整帧最长 256 字节。重复和旧序号不刷新接收时间。有效观测总年龄上限 150 ms，包含 age_ms、估计线传输时间及 F407 收齐后的等待时间。

## DIMU v1 · 惯导回传

```text
$DIMU,1,report_seq,have_echo,dtrk_seq,dtrk_rx_ms,sampled_ms,tx_ms,valid,ax,ay,az,gx,gy,gz,roll,pitch,yaw*HHHH\r\n
```

| 字段 | 含义 |
| --- | --- |
| report_seq | 已排入发送的 DIMU 序号，从 0 开始，包含无效报告。 |
| have_echo, dtrk_seq, dtrk_rx_ms | have_echo=1 表示有已接受的 DTRK。后两项是最近发布的 DTRK 序号和该帧末字节到达 F407 的毫秒时刻。一个序号可被多次回显。 |
| sampled_ms, tx_ms | F407 本地毫秒时刻，依次为最近成功 I²C 读取完成、当前 DIMU 开始组帧。 |
| valid | 1 表示最近读取成功，且数据年龄不超过 100 ms。0 表示忽略九轴数值，sampled_ms 可能仍是上次成功时刻。 |
| ax, ay, az | 模块 X/Y/Z 轴加速度，有符号整数，单位 mg，1000 mg = 1 g。 |
| gx, gy, gz | 模块 X/Y/Z 轴角速度，有符号整数，单位毫度/秒。 |
| roll, pitch, yaw | 模块欧拉角，有符号整数，单位毫度。 |

无需 Jetson 先发请求。尚无 DTRK 时仍回传 IMU，have_echo=0。I²C 读取失败时约 100 ms 后重试，期间周期报告 valid=0。串口忙时发送最新快照，跳过错过的采样周期。评估实际采集节拍应看有效帧的 sampled_ms 差值。模块内部刷新率由 JY901S 配置决定。

### 与图像配对

Jetson 用单调时钟记录 DTRK 写入前时刻 T1 及该帧长度，并按 seq 保存。收齐 DIMU 时记录 T4，用回显的 dtrk_seq 找到 T1。F407 端 T2=dtrk_rx_ms、T3=tx_ms。取 T3−T2 和 T3−sampled_ms 时使用 uint32 模减。只有 have_echo=1、序号匹配且 valid=1 时才配对。

8N1 线时长（ms）为字节数 × 10000 / 115200。把 T3 映射到 Jetson 时钟，其估计窗口下沿为 T1 + DTRK 线时长 + (T3−T2)，上沿为 T4 − DIMU 线时长；考虑 MCU 毫秒量化为两端留出余量。取窗口中点再减去 (T3−sampled_ms)，得到 Jetson 时钟上的估计采样时刻。按与图像取帧时刻的距离选最近样本。窗口过宽、样本过旧或跨重启时放弃该配对。时钟估计不包含相机曝光、USB 缓冲或 IMU 内部延迟。

## DRNG v1 · 测距状态

```text
$DRNG,1,seq,mcu_ms,sample_seq,age_ms,enabled,seen,valid,distance_mm,function,status*HHHH\r\n
```

seq 是独立的测距上报序号，mcu_ms 为组帧时刻。sample_seq 是传感器测量结果序号，重复表示同一次测量。age_ms 是测量年龄，尚无结果时为 4294967295。enabled 和 seen 分别表示模块已开启和已收到测量。valid=1 要求已开启、已收到、测量成功且年龄不超过 1000 ms。distance_mm 的单位为毫米，无效时填 0。function 为 0（尚无结果）、136（单次）或 137（连续）；status=1 表示成功。

## 可用于联调的完整示例

每行末尾均须发送实际 CR LF。

```text
$DTRK,1,12,34,5678,24,1,1,1,510000,500000,500000,500000,200000,200000,900000*2134
$DIMU,1,42,1,12,1000,1002,1003,1,0,0,1000,-42,0,0,0,0,0*9E37
$DRNG,1,0,1000,7,24,1,1,1,12300,137,1*959B
```
