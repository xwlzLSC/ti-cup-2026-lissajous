# 硬件、按键与启动

## 板卡

- FPGA：Mizar Z7，`xc7z020clg400-2`，50 MHz，顶层 `top_ad_da_uart`。
- STM32：Apollo LCD，STM32F429IG，HSE 25 MHz，当前 SYSCLK 180 MHz。
- ADC：3PA1030 双通道 10 bit；DAC：3PD5651E 双通道 10 bit。
- 树莓派：固定摄像头，OpenCV 摄像头后端和现场 ROI/像素时间映射。

引脚最终以 `fpga/PhasedArrayUltrasonic.srcs/constrs_1/new/ADDA_Loopback.xdc`、STM32 IOC 和实物原理图为准。

## UART

全部 115200 baud、8N1、3.3 V TTL，共地，TX/RX 交叉连接。

| 方向 | 发端 | 收端 |
| --- | --- | --- |
| STM32 → FPGA | PA9 / USART1_TX | U14 / GPIO1_13P（JP1 pin 31） |
| FPGA → STM32 | V15（JP1 pin 25） | PA10 / USART1_RX |
| Pi → STM32 | GPIO14 / TXD | PA3 / USART2_RX |
| STM32 → Pi | PA2 / USART2_TX | GPIO15 / RXD |

Pi 的 `/dev/serial0` 需要映射到已启用的硬件串口，关闭占用该口的登录终端；不要同时让串口监听程序和控制程序独占同一个设备。

## Task5 按键

- STM32 长按 UP：进入/退出 Task5。
- LEFT：目标 1（对角线）；DOWN：目标 2（圆）；RIGHT：目标 3（∞）。
- 在 Task5 页面重新选择目标时，现行代码先 CANCEL 上一个会话，再 START 新目标。
- FPGA K4：手动 10 kHz DDS 诊断输出，不再是复位键。
- FPGA K5/K6/K7：分别选择探测持续时间 0.1/0.5/2 ms。
- FPGA 待机初始宽度为 0.1 ms；远端探测命令可覆盖档位。

K4/K5/K6/K7 分别约束为 R19/T19/J15/B19，按键低有效。调试时先确认硬件接线和当前下载位流对应本份约束。

## 输出与标定

Task5 输出在 DA1，顶层做 `~auto_dac_code` 极性映射，不能绕过顶层直接用内部 DAC 码推断外部正负电压。DA2 保留前四问数据通路。

保留现有锯齿有效段约 ±2 V 与空闲段约 ±3 V 的现场映射。内部锯齿码 307～717、空闲码 205/819 及其输出反相关系均原样保留；最终电压取决于实际 DAC 模块增益与偏置。Task5 初始幅度码 103 为该硬件既有约 ±2 V 标定值，不适用于任意 DAC。

先完成第一问 4 Vpp、0.5 V/div 标定，再核对第二到第四问。摄像头固定后重新确认屏幕四角、可视扫描高度与每档实际持续时间；换相机位置、分辨率或模拟增益后，原标定不再自动有效。

## 声光提示

STM32 `task5_indicators.h` 定义忙状态 LED0 闪烁；LOCKED 时 LED1 闪烁并在入锁时双鸣；ERROR 状态交替闪灯并短鸣。蜂鸣器驱动由 `auto_control.c` 的板级 PCF8574 通路实现，单元测试只验证时序逻辑，实际响度和 GPIO/I2C 接线仍要实测。

## 排错顺序

先看 Pi 打印的 UART 命令，再对照 LCD 上 U2 RX、U1 TX、U1 RX 的完整帧。`STANDBY=01`、`PROBE_SINGLE=10`、`TARGET=20` 是不同命令。观察到了本地 TX 或简化桥接 ACK 只能证明发送动作，必须同时核实 FPGA 回复状态与 DAC 实际波形。
