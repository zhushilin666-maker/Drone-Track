# r24 视觉云台与陀螺仪

JY901S：PB6=SCL、PB7=SDA，I2C1 100kHz，默认7位地址0x50；模块必须启用I2C模式。使用原理图中的3.3V上拉，共地。成功后间隔约20ms读取加速度、角速度及欧拉角，失败后退避100ms；不自动校准或更改模块配置。

USART1 新增 10Hz DRNG v1 测距上报（距离毫米、CRC16、有效性和年龄），接线与格式见 [RANGE_SERIAL_PROTOCOL.md](RANGE_SERIAL_PROTOCOL.md)。仅更新 F407。有效视觉目标出现后自动启动连续测距，目标丢失约500ms后停止自动测距。

SPD1200N2：PA2(TX)接模块RXD、PA3(RX)接模块TXD，共地，USART2 115200 8N1；PE2接SW-SHOT，高有效。上电保持禁用。模块使能后等待至少250ms再发测距命令。

云台新增 ±0.2% 中心容差、受限积分、自动速度斜坡和可配置角速度阻尼；控制器 F2 选择手动/自动，自动无需 PA2 即可追踪、切回手动即停止，两端需要同步更新。按相机端安装和用户反馈的角度方向，默认启用俯仰 -X、水平 +Z 反馈；IMU 无效时自动追踪停止。配置命令、安装要求及测试步骤见 [VISION_CONTROL.md](VISION_CONTROL.md)。

USART6命令（115200 8N1，逐条换行发送）：

- `IMU STATUS`：查看采样是否成功、最近成功数据年龄；ACC_mg为毫g，GYRO_mdps为毫度/秒，ANGLE_mdeg为毫度，依次为roll/pitch/yaw。seen=0表示尚无成功数据；ERR时保留的历史数据不可作为当前测量。
- `RANGE ON`：使能PE2；等待约0.3秒。
- `RANGE SINGLE`：单次测距；稍后用`RANGE STATUS`查询。
- `RANGE START`：连续测距。
- `RANGE STOP`：发送停止测距指令；`RANGE OFF`拉低PE2禁用模块。
- `RANGE STATUS`：valid表示最近测量成功；distance_dm单位0.1m（123表示12.3m），age_ms为数据年龄。没有新帧时历史数据会保留，必须结合enabled、valid、seen和age_ms判断；func/sta为最近校验通过帧的功能/状态，frames/bad/drops为累计统计。STOP成功回复应为func=8E、sta=01。

SENSOR QUEUED仅表示命令进入队列，tx_ok仅表示串口发送成功；均不表示模块完成动作。默认不主动测距；本版未将传感器结果添加到CAN遥控帧。HAL采集和串口发送在独立SensorTask中执行；USART2中断接收，LensTask负责输出快照。

本版已编译并通过现有主机回归及测距解析测试，尚未进行传感器实机验证。固件：`Output/Remote_Control/F407_Remote.hex`；启动标识为`FW F407 r24 GYRO+VISION`。

# r8 云台遥控集成

已加入 C8T6 CAN 遥控、ID1 俯仰 / ID2 水平、M1 变焦 / M2 对焦、光圈、IR-CUT、DAC A=X / B=Y，以及 PA0 高有效激光开关。激光上电、CAN 超时、# 停止锁定时关闭。固件位于 `Output/Remote_Control/F407_Remote.hex`；协议和互锁说明见 [REMOTE_PROTOCOL.md](REMOTE_PROTOCOL.md)，操作说明在 C8T6 `Gimbal_Controller/README.md`。

已完成软件编译、链接和主机模拟测试。本次新增的 CAN 遥控、OLED、键盘及激光尚未上板验证。两端原始源码各保存在 `Output/before_remote_controller.zip`。

# F407 镜组和 DAC 调试工程

## 工程和固件

- Keil 工程：`MDK-ARM/F407_Rtos_Bench.uvprojx`，目标 `F407_Rtos_Bench`，使用 ARM Compiler 5。
- 本次编译固件：`Output/Remote_Control/F407_Remote.hex`；该目录还保留对应 AXF、MAP 和编译日志。
- F407 镜组代码已重新整理，参考桌面 `stm32f103zet6` 和 `镜组资料/镜组控制芯片` 中的 MS41908M 代码；参考目录未修改。
- 已完成全工程编译、链接和主机模拟测试。用户反馈 DAC、M1、M2、光圈及 PC13 LED 已正常工作；此前通信不稳定是 RSTB 误接 PC13，改接 PE5 后恢复正常。IR-CUT、实际波形及电机行程尚未确认。

在工程目录下执行：

```powershell
python tools/build_keil.py
python tools/test_host.py
```

脚本默认使用本机 `E:/Keil5/ARM/ARMCC/bin` 及 `D:/Sofwarwe/Tool/ClionWithSTM32/STM32/MinGW/bin/gcc.exe`；第一个参数可指定对应工具路径。Keil 自行构建的文件输出到 `MDK-ARM/F407_Rtos_Bench/`。

## 引脚

| 接口 | F407 引脚 | 功能 |
|---|---|---|
| DAC U4 | PA4 | CS1 / A 路，低有效 |
| DAC U4 | PE3 | CS2 / B 路，低有效 |
| DAC U4 | PA5、PA7 | SPI1 SCK、MOSI |
| 镜组 CN1 | PB13、PB15 | SCK、SIN |
| 镜组 CN1 | PB14、PB12 | SOUT、CS（高有效） |
| 镜组 CN1 | PE5 | RSTB |
| 镜组 CN1 | PB0 / TIM3_CH3 | VD；驱动板 VD_IS、VD_FZ 需按原接法连接 |
| 调试 H1 | PC6、PC7 | USART6 TX、RX；USB-TTL 接收/发送交叉，双方共地 |
| RS485 | PD8、PD9、PD10 | USART3 TX、RX；PD10 高电平发送、低电平接收 |

沿用 F103 的同一套 DAC、MS41908M 驱动板、镜头及驱动板原有 27MHz 时钟和供电。F407 不向驱动板输出 OSCIN。CN1 信号名称以 F407 原理图为准；驱动模块插针编号请以驱动板实际丝印和电路为准。

## 串口命令

USART6 为 115200、8N1，3.3V TTL。每次发送一条命令并以换行结束，等待回复后再发下一条。复位日志以 `BOOT r2` 开头；本版标识为 `FW F407 r8 CANv2+LENS+RS485+LASER`。

| 命令 | 说明 |
|---|---|
| `HELP`、`STATUS` | 命令列表、软件状态和 ADC 状态 |
| `CONNECT`、`DIAG` | 重新初始化并检查通信、打印寄存器和引脚诊断 |
| `LINKTEST` | 光圈关闭且动作空闲时测试 0x04 写入及回读；完成后需 CONNECT |
| `IRIS 200`、`IRIS OFF` | 设定光圈闭环目标 0～1023、关闭光圈 |
| `IRISDIAG` | 回读光圈配置及 ADC；不自动打开光圈 |
| `M1 20`、`M1 -20` | Alpha / AB 电机正反方向相对微步，范围 ±4096、不能为 0 |
| `M2 20`、`M2 -20` | Beta / CD 电机，范围同上 |
| `IRCUT OPEN`、`IRCUT CLOSE` | 滤光片方向控制，约 1 秒后断电 |
| `STOP` | 停止镜组与双轴 RS485、禁用光圈、结束滤光片脉冲、关闭激光；DAC 保持 |
| `DAC A 1000`、`DAC B -1000`、`DAC AB 0` | DAC 电压设定，单位 mV，范围 -10000～10000 |
| `READ 0x20` | 读取 0x00～0x2B 寄存器 |
| `HEALTH`、`LED LOW`、`LED HIGH`、`LED AUTO` | 任务及 PC13 GPIO 诊断 |
| `RS 1 STATUS`、`RS 2 STATUS1` | 查询 ID 1 / 2 的状态 2、状态 1（含电压和故障标志） |
| `RS 1 ANGLE` | 查询多圈角度，回显原始数据字节 |
| `RS 1 POS 9000 1000` | 多圈绝对位置 90°，速度上限 10°/s |
| `RS 2 SPEED -500` | 速度 -5°/s；`RS 2 SPEED 0` 目标速度为零 |
| `RS 1 STOP`、`RS 1 OFF`、`RS 1 RUN` | 对指定 ID 停止、关闭、重新运行 |

RS485 为 115200、8N1，支持 ID 1、2。位置及速度参数使用整数，单位分别为 0.01° 和 0.01°/s；ID1 电机轴速度范围 ±30000、ID2 为 ±60000；位置模式速度上限分别为 30000 和 60000。多圈位置使用绝对目标，数值范围为 -2147483647～2147483647（单位 0.01°）。按用户提供的信息，参数以电机轴角度和速度理解，10:1 减速后的输出轴约为其十分之一；实际控制器协议的角度参考轴仍需低速实测确认。设备回复会先显示原始数据，状态 1/2 还显示常用字段；`RS SENT` 只表示已发送，只有校验通过的 `RS REPLY` 表示收到匹配回应，回应不表示动作已到位。超时后命令可能已经执行，不要盲目重复位置命令。一次只处理一个 RS485 请求，镜组电机或滤光片动作期间会返回 BUSY。`STOP` 现为镜组、双轴 RS485 和激光的统一停止；DAC 保持。CAN 在线期间仅接受 STOP/STATUS/HEALTH/CANSTAT，避免本地运动命令争抢。

M1/M2 是芯片 Alpha/AB、Beta/CD 两个通道；用户已确认 M1 为变焦、M2 为对焦。`STEP1/STEP2` 为参考工程兼容参数，本版没有按键界面，不改变 M1/M2 命令中显式提供的步数。

上电完成镜组通信检查后，光圈以默认目标值 200 自动启用闭环；若驱动离线或启用失败则保持关闭，失败时输出 `IRIS STARTUP FAILED`。变焦和对焦电机上电不自动运动、不归零。镜组通讯检查三次，0x20=3C0A 且 0x04=8200 全部匹配才报告 READY；OFFLINE 时禁止运动、光圈目标及 IR-CUT。READY 是通信检查，不代表实际电机、光圈、位置反馈或线缆全部正常。`OK` 表示命令已接受，不代表机械动作完成。ADC_STATE=OFF 时 ADC=0 是占位值；ADC_STATE=ERR 时读取失败。

`LINKTEST` 会发送停止/禁用命令并对霍尔偏移寄存器写测试值，末次尝试写回 8200；需根据实际回读判断是否成功。测试结束后先 CONNECT，再进行动作。首次实机调试从少量步数及已知正常的光圈目标开始；无位置/限位传感器，步数不代表已确认位置。

## 实现与验证范围

- `Core/Src/MS41908.c`、`Core/Inc/MS41908.h`：固定 F407 原理图引脚，24 位 LSB-first GPIO 串行，高有效 CS，目标值、光圈、双电机、滤光片及读取诊断。一个 LensTask 持有驱动。保留针对 F407 的必要 API，F103 和 ESP32 平台的辅助包装不在本工程中。
- `Core/Src/lens_app.c`：串口命令、通信检查、双路运动状态机；每批最多 24 步，采用保守 VD 帧内完成时间，任务服务间隔超过 4ms 时停止并报告位置未知。时序须在真实硬件确认。
- ADC 寄存器按手册要求在 VD_IS 低电平窗口读取；仅观察 MCU 定时器不能证明信号到达驱动芯片。串行写入没有硬件应答，需靠回读和实际输出验证。
- `Core/Src/debug_console.c`：USART6 中断收发缓存；`Core/Src/dac8830.c`：SPI1 发送和双片选；`Core/Src/lens_port.c`：DWT 微秒及 RTOS 毫秒延时。
- 本版启动使用内部 HSI 经 PLL 产生 168MHz。`.ioc` 保留原 HSE 配置，部分初始化和引脚模式由用户代码覆盖；使用 CubeMX 重新生成前，应先核对时钟、USART6 IRQ、TIM3 和镜组 GPIO，否则可能覆盖本版行为。
- 主机测试覆盖离线拒绝动作、串口分帧及溢出、DAC 片选与超时、IRIS 初始化寄存器和 ADC 时序、真实驱动的电机/IR-CUT 共享寄存器字段、24 位串行帧、双路运动调度和超时停止。模拟无法验证实际接线、模拟电压、27MHz、霍尔反馈和电机机械行程。


CAN v2 使用输出轴速度，俯仰上限 30°/s、水平上限 60°/s；F407 按 10:1 乘以 10 后发送电机指令。CAN v1/v2 不互通，两端必须一起更新。
