# 导出说明与维护边界

本目录独立于原有效工程。整理时没有移动、重命名或修改工作区的 FPGA/STM32/Pi 运行源码及既有 .bit/.hex。

## 源码来源

| 仓库目录 | 工作区来源 |
| --- | --- |
| stm32 | Apollo_LCD/Apollo_LCD |
| fpga | Apollo_LCD/second/second/PhasedArrayUltrasonic/PhasedArrayUltrasonic |
| raspberry_pi_vision | 同名目录；CV-R24 为部署入口 |
| extras/virtual_scope | lissajous_virtual_scope |

`SOURCE_MANIFEST.csv` 的 `sha256` 是工作区原文件的字节摘要，`exported_sha256` 是发布副本的摘要；两者不同的仅为下述四个旧测试文件。`source` 列保留原相对路径。

运行 `python tools/verify_snapshot.py` 验证发布副本；原电脑可附加 `--source-root E:/TI_Cup`，同时验证原运行源码仍未改变。

## 四处测试整理

- `tests/test_single_file_r16_artifact_guard.py`：将 R20 名称/版本断言更新到当前 R24；扫描半径断言更新为 `[500,1000,2000,3000,4500]`。
- `tests/test_single_file_r17_high_frequency_recovery.py`：半径及正向分层数量从四层改为 R24 五层，47.9 kHz 基准的正向搜索终点更新为 52.4 kHz；保留所有 100 Hz 网格、禁止误锁、现场掩膜及测频算法不变性测试。
- `fpga/PhasedArrayUltrasonic.srcs/sim_1/new/tb_task5_standby.v`：重复 TARGET 用例增加协议要求的 RETRY 标志，并同时检查 ACK 的 DUPLICATE 结果。正常新帧复用序号不属于重发，不能要求它幂等。本次没有修改 FPGA 解析器。
- `fpga/PhasedArrayUltrasonic.srcs/sim_1/new/tb_top_closed_loop.v`：LED 待机检查使用当前 `KIND_STANDBY=3`；旧用例的 `kind=0,width=3` 现已表示 5 ms 探测，不能用于断言待机指示灯。

不是删除失败用例或对运行算法降级。原工作区的这四个测试文件保留原样。为确保克隆可跑，补入 5 份基线文件和 1 张掩膜，仅作测试夹具；它们位于原测试引用的 `versions/`、`diagnostics/` 路径。

## 新增内容

根 README、赛题映射、现行协议、硬件说明、验证记录；Python 测试根路径配置；STM32 命令行构建；FPGA 便携综合/实现与 XSim 包装；当前单文件离线回放；源码校验清单；Git 忽略规则与 CI。

运行依赖与测试依赖分开：`raspberry_pi_vision/requirements.txt` 仅列运行包，`requirements-dev.txt` 增加 pytest。

## 不随仓库发布

历史比特流/HEX、实现缓存、SDK 软件包、Vivado 安装目录、用户串口日志、大体积视频/抽帧、完整 captured_events、博客登录信息与 GitHub 凭据。二进制产物由 `build/` 中本次脚本生成，但不作已硬件验收固件发布。

原 XPR 和部分 IDE 配置可能含开发机路径，作为工程元数据原样保留。新脚本使用仓库相对路径；它们没有更改硬件时钟、幅度、补偿或按键算法。
