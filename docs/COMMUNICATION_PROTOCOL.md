# 当前串口协议（CV-R24 + STM32 简化桥接）

本说明按实际源码整理，区别于工作区此前“强制等待 FPGA ACK、周期心跳”的旧文档。帧字段与 CRC 沿用 v2，现行主流程不依赖端到端 ACK。

全部链路为 115200、8N1、3.3 V TTL，共地；具体引脚见 [HARDWARE.md](HARDWARE.md)。

## 1. 要求 1～4 的控制帧

```text
55 AA SEQ MODE PHASE AMP CHECK
```

七字节无符号和模 256 为零。MODE=0/1/2/3 对应直线、圆、∞、四档幅度；PHASE 为 int8，AMP 的低两位选择 25%/50%/75%/100%。该帧不能用 Task5 格式代替。

## 2. Task5 固定 16 字节帧

```text
A5 5A 51 FLAGS SEQ CMD P0 P1 P2 P3 P4 P5 P6 P7 CRC_LO CRC_HI
```

| 偏移 | 含义 |
| --- | --- |
| 0/1 | 帧头 A5 5A |
| 2 | 协议标识 51（不是 SEQ） |
| 3/4/5 | FLAGS / SEQ / CMD |
| 6～13 | 八字节负载 |
| 14/15 | CRC16 低字节/高字节 |

CRC-16/CCITT-FALSE：poly=0x1021，init=0xFFFF，无反射、xorout=0，计算前 14 字节。旧 Task5 `C3 3C` 十三字节格式不接受。

FLAGS：bit0=ACK_REQUEST，bit1=RETRY，bit6=NACK，bit7=ACK。重发应保持序号/命令/负载，仅增加 RETRY；序号为 uint8，允许正常回卷。解析器校验失败后重新寻找帧头。

## 3. 命令

| CMD | 名称 | 方向 | 负载 |
| --- | --- | --- | --- |
| 00 | DISABLE / STOP | Pi/STM32 → FPGA | 全 0 |
| 01 | STANDBY / ARM | STM32 → FPGA | 全 0 |
| 10 | PROBE_SINGLE | Pi → STM32 → FPGA | P0 宽度；余 0 |
| 11 | PROBE_DUAL | Pi → STM32 → FPGA | P0 宽度、P1 间隔；余 0 |
| 20 | TARGET | Pi → STM32 → FPGA | 下表 |
| 40 | EVENT_START | STM32 → Pi | P0=目标 1/2/3 |
| 41 | EVENT_CANCEL | STM32 → Pi | P0=上一目标 |
| 70 / 71 | ACK / NACK | 接收端 → 发端 | 原序号、原命令、结果、诊断字段 |
| 80 | STATUS_PROGRESS | Pi → STM32 | 阶段、质量、稳定频率 |
| 81 | STATUS_LOCKED | Pi → STM32 | 目标、质量、粗测档、0、频率 mHz LE32 |
| 82 | STATUS_ERROR | Pi → STM32 | 错误、目标、余 0 |
| 83 | STATUS_HEARTBEAT | Pi → STM32 | 全 0，现行主程序不周期发送 |

宽度 P0=0/1/2/3 分别是 100/500/2000/5000 us，在 50 MHz 下为 5000/25000/100000/250000 个时钟。双细条 P1=0/1 分别表示起点间隔 3/7 ms，即 150000/350000 个时钟。

TARGET：

| 字段 | 含义 |
| --- | --- |
| P0 | 1=对角线，2=圆，3=∞，须与当前按键目标一致 |
| P1 | 幅度 1～255，现场常用初始值 103 |
| P2 | 相位 0～255，对应一周；圆初始常用 64 |
| P3 | 保留，必须 0 |
| P4～P7 | uint32 DDS 调谐字，小端序 |

`TW = round(f_base_hz * 2^32 / 50000000)`，有效输入基频 1～100 kHz；∞ 的二倍频由 FPGA 内部完成。合法参数在完整帧校验后原子更新，Pi 不能在 TARGET 内再把基频乘 2。

## 4. 现行简化桥接的确认语义

1. STM32 进入 Task5/选目标后尽力发送 ARM，随后立即 START，不等待 FPGA 回复。
2. Pi `_send_acknowledged()` 虽保留历史函数名，实际 flags=0，不等待确认再开始消隐/采集。
3. STM32 校验负载后，通过 USART1 以自身序号并附 ACK_REQUEST 转发；若 Pi 请求确认，STM32 可在本地发送成功后直接回复。
4. FPGA 仍有 ACK/NACK/诊断返回，LCD 可以观察；它与 Pi 当前流程不构成严格端到端确认。
5. Pi 默认不周期发送心跳，常规进度默认关闭，但仍会发送 LOCKED/ERROR。STM32 收到过有效帧后显示在线，不执行此前文档描述的 2 秒心跳掉线取消。

因此不能将 Pi 写串口成功、STM32 本地 ACK 或 LCD TX 单独作为 FPGA DAC 参数已改变的证据。

## 5. 状态与错误

PROGRESS：`P0=状态、P1=阶段、P2=质量0～100、P3=每帧点数中位数、P4～P7=频率mHz`。
状态 0～6 为 IDLE、WAIT_PI、COARSE、FINE_PHASE、TRACK、LOCKED、ERROR。

Pi 错误 1～7：视觉超范围、粗测失败、相位不稳、超时、取消、相机、Pi 离线；STM32 另定义 8=FPGA 超时、9=FPGA NACK。当前主流程是否产生某错误取决于简化桥接分支，不能仅从宏定义推断已启用。

FPGA 波形遥测另用 `A5 5A 03` 的固定 255 字节帧，不能与 `51` 的 Task5 帧混淆。USART1 收到的 LCD 控制器启动提示也不是 Task5 帧。

## 6. 与赛题的关系

赛题约束是输入频点以 100 Hz 为步进，并未禁止装置内部用更细 DDS 调谐抵消晶振频差。视觉扫频定位采用 100 Hz 网格，锁后频差补偿可使用小于 1 Hz 的调整。频率显示舍入和真实 DDS 调谐精度是两件事。
