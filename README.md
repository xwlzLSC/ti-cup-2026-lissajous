# 李萨如图形显示控制装置

2026 年全国大学生电子设计竞赛江苏赛区赛（TI 杯）F 题项目，采用 **FPGA + STM32 + 树莓派**，控制示波器在 X-Y 模式下显示对角线、圆和水平“∞”形。

FPGA 负责采样、波形处理与 DDS 输出，STM32 负责按键、LCD 和串口通信，树莓派通过摄像头识别示波器图形，完成视觉测频与自动调整。

![实物调试平台与示波器圆形显示](docs/images/hardware-circle.jpg)

## 功能

| 任务 | 功能 | 主要指标 |
| --- | --- | --- |
| 第一问 | 输入、输出直通 | 8×8 div 对角线，建立幅度基准 |
| 第二问 | 同频、等幅、正交输出 | 直径 8 div 的圆，幅度误差 ≤0.2 div |
| 第三问 | 二倍频、等幅输出 | 上下左右对称的水平 ∞，幅度误差 ≤0.2 div |
| 第四问 | 输出幅度四档切换 | Y 轴峰峰幅度 2、4、6、8 div |
| 第五问 | 摄像头自动测频与图形控制 | 三个目标独立启动，锁定后声光提示 |

输入频率范围为 **1～100 kHz**，信号源步进 **100 Hz**；示波器 X、Y 通道灵敏度均为 **0.5 V/div**。第一问标定完成后，信号源幅度和示波器灵敏度保持不变。

完整要求见 [赛题 PDF](docs/problem-statement.pdf) 和 [任务说明](docs/REQUIREMENTS.md)。

## 系统结构

```mermaid
flowchart LR
    G[信号源] --> X[示波器 X 轴]
    G -. 第一至第四问 .-> F[FPGA 采样与波形处理]
    F --> D[DAC 输出]
    D --> Y[示波器 Y 轴]
    S[STM32 / LCD] <-->|USART1| F
    S <-->|USART2| P[树莓派 / OpenCV]
    X --> C[摄像头]
    Y --> C
    C --> P
```

第五问断开信号源与装置的电气连接，仅通过摄像头观察屏幕。树莓派先使用探测锯齿估计频率，再扫描邻近频点，根据目标图形调整 DDS 频率、相位和幅度。

| 模块 | 硬件与职责 |
| --- | --- |
| FPGA | Mizar Z7，XC7Z020，50 MHz；ADC/DAC 数据通路、相位补偿、二倍频、探测锯齿、DDS |
| STM32 | STM32F429；LCD 显示、任务选择、串口转发、LED 与蜂鸣器 |
| 树莓派 | OpenCV；固定相机标定、拐点检测、测频、图形识别与锁定控制 |

三端串口均为 **115200 baud、8N1、3.3 V TTL**。接线和模拟输出标定见 [硬件说明](docs/HARDWARE.md)。

## 代码结构

```text
stm32/                         STM32 工程与驱动
fpga/                          FPGA RTL、管脚约束、Vivado 工程与仿真
raspberry_pi_vision/
  task5_cv_single.py            树莓派主程序（CV-R24）
  config.yaml                  摄像头、串口与控制参数
  tests/                       Python 回归测试
docs/                          赛题、接线、协议与测试记录
tools/                         编译、仿真与离线回放工具
extras/virtual_scope/          浏览器虚拟示波器
```

树莓派部署入口为 `raspberry_pi_vision/task5_cv_single.py`。目录中的模块化实现及 `versions/` 用于参考和回归测试。

## 树莓派运行

使用 Python 3.10 及以上版本，确认摄像头可被 OpenCV 打开，并启用硬件串口、关闭串口登录终端。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r raspberry_pi_vision/requirements.txt

python raspberry_pi_vision/task5_cv_single.py \
  --port /dev/serial0 --source 0 --preview
```

程序默认使用内置参数。需要加载配置文件时，添加 `--config raspberry_pi_vision/config.yaml`。更换摄像头位置或分辨率后，需要重新校准屏幕区域。

锁定后的控制方式由 `target.freeze_after_lock` 决定：`False` 继续跟踪调整，`True` 保持当前输出。内置参数为 `False`，附带的 YAML 为 `True`。

### Task5 按键

- STM32 长按 UP：进入或退出 Task5。
- LEFT / DOWN / RIGHT：分别启动对角线、圆、∞ 自动模式。
- FPGA K4：手动 10 kHz 正弦诊断输出。
- FPGA K5 / K6 / K7：分别选择 0.1 / 0.5 / 2 ms 探测持续时间。

## 编译与验证

### STM32

可使用 EIDE 工程配置，或将 Arm GNU 工具链加入 PATH 后执行：

```bash
python tools/build_stm32.py
```

生成的 ELF、HEX 和 BIN 位于 `build/stm32/`。工具链不在 PATH 中时，可通过 `--gcc-bin` 指定目录。

### FPGA

Vivado 工程为 `fpga/PhasedArrayUltrasonic.xpr`，也可通过脚本综合或生成比特流：

```bash
vivado -mode batch -source fpga/build.tcl -tclargs synth
vivado -mode batch -source fpga/build.tcl -tclargs bit
```

产物位于 `build/fpga/`。运行 RTL 仿真：

```bash
python tools/simulate_fpga.py --vivado-bin "<Vivado 安装目录>/bin"
```

### Python 测试

```bash
python -m pip install -r requirements-dev.txt -c constraints-tested.txt
python -m pytest -q
```

离线回放采集图像时，指定实际使用的扫描档位：

```bash
python tools/replay_current_cv.py /path/to/captured_events --width-code 1
```

`width-code` 的 0、1、2、3 分别对应 0.1、0.5、2、5 ms。

## 通信协议

第一至第四问使用七字节控制帧：

```text
55 AA SEQ MODE PHASE AMP CHECK
```

第五问使用十六字节 CRC16 帧：

```text
A5 5A 51 FLAGS SEQ CMD P0 P1 P2 P3 P4 P5 P6 P7 CRC_LO CRC_HI
```

命令、参数、DDS 调谐字与转发流程见 [通信协议](docs/COMMUNICATION_PROTOCOL.md)。

## 测试状态

| 项目 | 结果 |
| --- | --- |
| Python 回归测试 | 219 项通过 |
| FPGA RTL 仿真 | 11 组通过 |
| STM32 编译与链接 | 通过 |
| FPGA 综合 | 通过 |

第五问仍在实机调试，当前控制程序采用 75 s 搜索预算；赛题要求的 10 s 控制时间、≥5 s 稳定时间及全频段效果尚需验证。详细环境和结果见 [测试记录](docs/VALIDATION.md)。
