# Logic.Signal.Core · 李萨如图形显示控制装置

2026 年全国大学生电子设计竞赛江苏赛区赛（TI 杯）F 题工程整理。系统由 Mizar Z7 FPGA、STM32F429 LCD 控制端和树莓派 OpenCV 视觉端组成。

本仓库归档的是现有工程的 **CV-R24 源码快照**，整理日期为 2026-11-04。三端运行源码保持原样；增加了便携构建、测试入口、来源校验和赛题对照说明。第五问的全频段锁定、10 秒控制时间和 5 秒稳定时间仍需实机验收，不把程序发出 `LOCKED` 等同于赛题全部达标。

![实际调试平台及示波器圆形画面](docs/images/hardware-circle.jpg)

*历史调试截图，用于说明硬件结构；单张图片不能证明连续稳定时间。*

## 赛题与实现

信号源范围为 **1 kHz～100 kHz**，步进 **100 Hz**；示波器 X/Y 通道灵敏度为 **0.5 V/div**。要求 1 标定完成后，信号源幅度和示波器灵敏度保持不变。

| 要求 | 赛题指标 | 对应实现 |
| --- | --- | --- |
| 1（5 分） | 输入/输出直通，8×8 div 矩形对角线 | FPGA `adda_data_path.v`，STM32 `lissajous_control.c` |
| 2（15 分） | 等幅、相位正交，直径 8 div 的圆或受屏幕比例影响的椭圆；幅度误差 ≤0.2 div | 采样延时、自动相位标定与 LCD 控制 |
| 3（25 分） | Y 为输入二倍频，等幅，水平 ∞，上下左右对称；幅度误差 ≤0.2 div | FPGA 二倍频数据通路、相位及中心补偿 |
| 4（15 分） | Y 轴峰峰幅度 2/4/6/8 div；误差 ≤0.2 div | 幅度索引 0/1/2/3，对应 1/2/3/4 Vpp |
| 5（40 分） | 断开输入电气耦合，以摄像头自动显示三种图形；声光提示；控制 ≤10 s，稳定 ≥5 s | FPGA 探测/DDS、STM32 转发及提示、Pi 测频/扫频/跟踪 |

另有 20 分设计报告。完整题目在 [problem-statement.pdf](docs/problem-statement.pdf)，测试判据与现有差距见 [赛题对照](docs/REQUIREMENTS.md)。

## 系统结构

```mermaid
flowchart LR
    G[信号源] --> X[示波器 X]
    G -. 仅要求 1 至 4 接入 .-> A[FPGA ADC 与数据通路]
    A --> D[DAC 输出]
    D --> Y[示波器 Y]
    S[STM32 F429 与 LCD] <-->|USART1| A
    S <-->|USART2| P[树莓派 CV-R24]
    X --> C[固定摄像头]
    Y --> C
    C --> P
```

第五问中，信号源只接示波器 X，不接 FPGA/STM32/树莓派；摄像头观察屏幕，装置输出接 Y。FPGA 的 Task5 自动输出位于 **DA1**，DA2 保留原数据通路，具体线缆接法以现场已标定硬件为准。

## 目录与入口

```text
stm32/                         STM32F429 原工程、HAL/CMSIS、CubeMX 与 EIDE 配置
fpga/                          Vivado 原工程、RTL、约束、仿真及便携构建脚本
raspberry_pi_vision/
  task5_cv_single.py            当前树莓派部署入口（CV-R24）
  config.yaml                  可选现场配置，部分值与内置默认值不同
  tests/                       视觉、协议、状态机等回归测试
  versions/                    仅供测试对照的 5 份旧版本，不用于部署
docs/                          赛题、接线、协议、验证结果、源码来源清单
diagnostics/                   仅保留测试必需的一张现场掩膜
tools/                         STM32 构建、XSim、离线回放和完整性检查
extras/virtual_scope/          可独立打开的浏览器虚拟示波器
```

Pi 的 `main.py/controller.py` 等模块作为原工程参考和既有测试依赖保留。它们与 CV-R24 单文件并非完全同步，现场部署请选择 `task5_cv_single.py`。不要用旧 `bundle_task5_cv.py` 重新生成并覆盖这一单文件。

## 树莓派运行

建议 Python 3.10 以上，摄像头须能通过当前系统的 OpenCV 后端打开。先按实物配置摄像头与固定 ROI，再运行：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r raspberry_pi_vision/requirements.txt
python raspberry_pi_vision/task5_cv_single.py --port /dev/serial0 --source 0 --preview
```

上面使用单文件内置参数。需要应用保存的 YAML 时显式添加：

```bash
python raspberry_pi_vision/task5_cv_single.py --config raspberry_pi_vision/config.yaml --preview
```

内置 `freeze_after_lock=False`，现存 YAML 则为 `True`：前者继续维护锁定，后者锁定后保持输出。请按实际测试目的选择。部分高频扫描参数会被 `enforce_r17_runtime_contract()` 强制回到 R24 约定，程序启动日志会列出覆盖项。

串口启用硬件 UART 并关闭串口登录终端，波特率 115200、8N1、3.3 V TTL，所有板卡共地。具体引脚见 [HARDWARE.md](docs/HARDWARE.md)。

## 编译与测试

所有便携脚本把产物写入仓库根目录 `build/`，不覆盖原工作区固件。

```bash
python -m pip install -r requirements-dev.txt -c constraints-tested.txt
python -m pytest -q
python tools/verify_snapshot.py
```

STM32 可使用原 EIDE/CubeMX 工程配置，也可将 Arm GNU 工具链加入 PATH 后：

```bash
python tools/build_stm32.py
# Windows 示例：python tools/build_stm32.py --gcc-bin "D:/path/to/arm-none-eabi/bin"
```

FPGA 原 XPR 保存于 Vivado 2025.1，含原开发机路径。移植到其他电脑时优先使用只读取有效 RTL 的脚本：

```bash
vivado -mode batch -source fpga/build.tcl -tclargs synth
vivado -mode batch -source fpga/build.tcl -tclargs bit
python tools/simulate_fpga.py --vivado-bin "E:/path/to/Vivado/bin"
```

`bit` 模式会检查布线后的 setup/hold slack；本次整理只做综合和仿真，不附带新生成或来历不明的烧录文件。

离线回放已有外部诊断帧：

```bash
python tools/replay_current_cv.py /path/to/captured_events --width-code 1
```

必须明确指定实际扫描档位，不能根据图片猜时间。`--source video.mp4` 仍会启动串口控制，不适合无硬件回放。

验证记录和限制见 [VALIDATION.md](docs/VALIDATION.md)。

## 现行通信与控制流程

要求 1～4 保持 `55 AA` 七字节控制帧。Task5 使用 `A5 5A 51` 十六字节 CRC16 帧，旧 `C3 3C` 十三字节格式不适用于此快照。

当前 Task5 为简化桥接：Pi 不等待 FPGA 确认即开始相机消隐/采集；STM32 转发有效命令并在 LCD 显示收发详情。**STM32 的本地发送成功不能证明 FPGA 已应用命令**。完整说明在 [COMMUNICATION_PROTOCOL.md](docs/COMMUNICATION_PROTOCOL.md)。

典型视觉流程为 `START → 分档粗测 → 100 Hz 网格扫频 → 候选图形确认 → 相位/幅度/频差微调 → LOCKED`。代码保留了 3/7 ms 双细条精测接口与数学求解，但当前粗测成功后直接进入扫频，不能把它描述成默认必经的精测阶段。

## 来源与维护

导出自 `E:/TI_Cup` 的现有有效工程。可通过 [SOURCE_MANIFEST.csv](docs/SOURCE_MANIFEST.csv) 校验文件来源；[EXPORT_CHANGES.md](docs/EXPORT_CHANGES.md) 列出整理中新增内容和仅涉及旧测试断言的调整。

本仓库不包含本地登录凭据、编译缓存、大量视频、板卡手册或整套历史发布包。STM32 HAL/CMSIS 等第三方代码保留原授权文件，见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。没有为原作者工程擅自追加新的开源许可证。
