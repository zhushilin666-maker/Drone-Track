# Drone-Track

本仓库包含光电转台的两套 STM32 固件。F407 主控负责镜头、传感器和云台控制，F103 手持控制器通过 CAN 与主控通信。

| 工程 | 工程说明 | Keil 工程 |
| --- | --- | --- |
| STM32F407 主控 | [硬件、接线与调试](STM32F407/README.md) | [F407_Rtos_Bench.uvprojx](STM32F407/MDK-ARM/F407_Rtos_Bench.uvprojx) |
| STM32F103C8T6 手持控制器 | [摇杆、按键与显示](STM32F103C8T6/README.md) | [Gimbal_Controller.uvprojx](STM32F103C8T6/MDK-ARM/Gimbal_Controller.uvprojx) |

## 主控接口

- [Jetson 与 F407 串口协议](STM32F407/JETSON_F407_PROTOCOL.md)
- [F103 遥控器 CAN 协议](STM32F407/REMOTE_PROTOCOL.md)
- [测距串口协议](STM32F407/RANGE_SERIAL_PROTOCOL.md)
- [视觉控制说明](STM32F407/VISION_CONTROL.md)

## 编译与测试

用 Keil µVision 打开对应的工程文件编译。每个工程的 `tools/build_keil.py` 也支持指定本机 ARM Compiler 5 工具目录，`tools/test_host.py` 支持指定本机 GCC 路径运行主机测试。

[firmware](firmware/) 保存整理前仓库已有的 F407 HEX 和 AXF 文件。需要与当前源码对应的固件时，请从相应工程重新编译。
