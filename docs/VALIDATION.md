# 本次整理的验证记录

日期：2026-11-04。验证在独立上传副本中完成，原工作区运行源码保持不变。

## 环境

- Windows，Python 3.13.5。
- NumPy 2.2.6，OpenCV Python 4.12.0.88，pyserial 3.5，PyYAML 6.0.3，pytest 9.1.1。
- Arm GNU Toolchain 13.3.Rel1，GCC 13.3.1。
- 本机实际可定位的 Vivado/XSim 为 **2018.3**。原 XPR 元数据保存于 2025.1；本次没有冒称用 2025.1 验证，综合使用新增相对路径脚本。

## Python 与快照

```text
python -m pytest -q
219 passed

python raspberry_pi_vision/task5_cv_single.py --help
exit 0

python tools/verify_snapshot.py --source-root E:/TI_Cup
207 files; 4 documented test-only adjustments; 0 mismatches
```

覆盖协议 CRC/重同步/重试、同侧周期、漏点整数倍剔除、候选消歧、低频跨档选择、高频扫频、图像伪影、圆/线/∞ 跟踪及 STM32 声光时序。四个过期测试文件的调整详见 `EXPORT_CHANGES.md`，没有删除失败测试、增加 skip 或 xfail，也未修改运行算法。

## STM32 完整编译链接

命令：`python tools/build_stm32.py --gcc-bin <Arm GNU bin>`。

```text
CCMRAM:       0 B / 64 KB
RAM:       6528 B / 192 KB
FLASH:    48220 B / 1 MB
text=48180, data=36, bss=6492
```

生成 `build/stm32/Apollo_LCD.elf/.hex/.bin/.map`。使用原 Debug 宏、优化、unsigned-char、hard-float 和链接脚本；新增独立构建入口便于脱离开发机 IDE 路径。新构建固件与历史 HEX 的 SHA 不同，不能视为历史已烧录固件的二进制复制，本次也没有执行烧录。

## FPGA 综合

命令：`vivado -mode batch -source fpga/build.tcl -tclargs synth`。

- `top_ad_da_uart`，`xc7z020clg400-2`，50 MHz。
- 综合通过，0 Errors、0 Critical Warnings；存在原有端口和约束提示。
- 综合资源：5927 LUT、7541 寄存器、0 latch。
- 综合时关于 hold multicycle 约束的提示是实现专用约束阶段提示；本次未执行 place/route，不能据此声明布线时序或 DRC 已达标。
- 未生成新 bit，也未覆盖原项目 bit 文件。`bit` 构建入口供后续实现使用，本次仅验证了 `synth` 路径。

## FPGA 仿真

命令：`python tools/simulate_fpga.py --vivado-bin <Vivado bin>`。
脚本对每组测试独立编译/展开/运行，要求出现明确 `PASS:` 且不存在 `FAIL`/`FATAL`，不会把 `$finish` 返回码 0 当成测试通过。

| 台架 | 结果 | 覆盖 |
| --- | --- | --- |
| tb_task5_probe_timing | PASS | 100/500/2000/5000 us 精确时钟数、3/7 ms 起点间隔、锯齿/空闲码 |
| tb_task5_uart_probe_sequence | PASS | 帧解析与扫描宽度切换 |
| tb_task5_ack_tx | PASS | 16 字节 CRC ACK 与遥测串行发送 |
| tb_task5_key_timing | PASS | 按键持续时间档位 |
| tb_task5_standby | PASS | ARM、TARGET 门控、RETRY 幂等、K4 优先关系、±3 V 码 |
| tb_adda_data_path_fix | PASS | 原数据通路模式与延时 |
| tb_task1_phase_calibrator | PASS | 1～100 kHz 标定、极性、漂移、断开原因 |
| tb_task3_low_frequency | PASS | 第三问低频数据通路 |
| tb_task3_phase_alignment | PASS | 第三问相位关系 |
| tb_top_closed_loop | PASS | DA1/DA2 选择、待机 LED、闭环相位遥测 |
| tb_ad_da_uart | PASS | AD/DA、频率门、V3 遥测、CRC |

共 11 组 PASS；先运行的 8 组与修正旧测试构造后补跑的 3 组结果合并记录。既有 Task3 相位台架默认周期为 500 clocks；这不等于本次完成所有频点的模拟幅相误差验收。

## 离线诊断帧回放

命令：`python tools/replay_current_cv.py E:/TI_Cup/captured_events --width-code 1`。

使用当前单文件 CV-R24、43 张 `original.png`，按假定 500 us 档位回放：

```text
median_point_count=6
valid_frame_ratio=0.976744
period_cv=0.006191
frequency_hz=12573.857045
accepted=True, reason=OK
```

这些是分散诊断事件，不是同一连续 1 秒的时间戳相机序列。`event_info.txt` 的频率与 deviation 是当时算法的输出，**不是信号发生器真实频率**；原始扫描档位也未可靠记录。因此，上述回放只能证明当前代码可处理这些图片和输出统计，不能据此确认 12.6 kHz 为真值、绝对误差合格、实时状态机满足时限或三目标已稳定锁住。更换 `--width-code` 会改变时间基准，不能为了接近期望频率而随意选档。

完整 captured_events 和视频不随仓库上传，可在原工作区复测。仓库只保留测试必要的小型掩膜及硬件示意照片。

## 需要实机补验

正常照明下 1～100 kHz 三目标的控制时间、≥5 s 漂移、每档幅度误差、无穷大中心/对称性、晶振频偏、相机曝光与 ROI、真实 LED/蜂鸣器动作，以及 Vivado 2025.1 的实现时序与 bit 硬件验证。现行 Pi 75 s 调试预算和简化 UART 桥接限制见 `REQUIREMENTS.md`。
