# 2026-11-14 配置期间 ROW / VSYNC 实测

本页前半部分记录首轮验证。20:51 用户抓包复现后，首轮结果不能作为
持续稳定的结论；最终修改与验证见下方“TXSTALL 与再次复现”。

当前参数：chains=2，cfg_chains=2，cfg_pre_clr_chains=2，
row_on_cfg=false，config_interval=100，lines=54，scan_repeats=1，
配置 DCLK=1 MHz，普通 DCLK=30 MHz。

本次四路实际映射经命令脉宽及数据解码确认：
CH0=DCLK，CH1=LE，CH2=ROW，CH3=串行数据。
不能沿用历史六路采集的 CH1=SIN、CH2=LE、CH3=ROW 映射。
两份 DSL 均为 500 MHz、25,000,960 samples，实际时长 50.00192 ms。

## 对照结果

| 检查项 | before.dsl | after-first-flash.dsl |
| --- | --- | --- |
| 原始采集时间 | 20:24:41 | 20:48:05 |
| 完整慢速配置段 | 3 | 3 |
| 每配置段 ROW 上升沿 | 62 | 0 |
| 配置帧头 VSYNC | 每段 1 次 | 每段 0 次 |
| 配置帧头至下一普通帧 VSYNC 的 ROW | 有 | 每段 0 |
| 完整普通帧 | 288 | 292 |
| 普通帧 ROW | 每帧 54 | 每帧 54 |
| 普通帧周期 | 125.398～125.400 µs | 125.398～125.400 µs |

修改后配置段 ROW 初始为低，上升及下降沿均为 0。
配置帧从前一普通帧写完后直接进入，不发 VSYNC，
保持 ROW 低，下一普通帧恢复。

修改后每段解码为 EN_OP(11) ×1、PRE_ACT(14) ×1、
WR_CFG(5) ×49；两颗级联配置字一致，三个配置段配置表一致。
慢速配置 LE 上升和下降边沿到下一 DCLK 上升沿的间隔为
250～254 ns（500 MHz 数字门限采样结果）。

## 实施与核验

保留原有双 PIO / 双 DMA bank 调度。配置 bank 使用无 VSYNC 的
34-clock PARK 前缀和全低 ROW run 表，普通 bank 使用原表。
慢速配置 LE/SIN 在 DCLK 低电平中点更新。

烧录使用现有 `icnd2069/rp2350/tools/flash.sh`。
首次下载 SWD 出现 NoAcknowledge，使用同一 1000 kHz SWD
执行 reset 恢复连接后，重新运行原脚本，download --verify 和
reset 均成功。之后采集 after-first-flash.dsl。
现有 `python3 tools/check_dclk.py` 校验通过。
RTT 的运行参数见 rtt.log：row_on_cfg=false，
configuration frame VSYNC=false，ROW pulses=0。

before-host.elf 是保存 baseline 时主机上的待烧录文件，
不代表 before.dsl 对应的板上固件；无法从旧抓包确认旧固件精确版本。
after.elf 为本次实际成功烧录且抓包验证的文件。
对应源码保存在 firmware.patch，配置为 config.json。

inspect_four.py 为本实验四路分析入口，复用现有 analyze_capture.py
的位平面边沿解析。before-analysis.json 与 after-analysis.json
保存逐段统计及串行配置字。

本结论验证 MCU 引脚协议与时序。四路抓包未采集 RT5990 LCK/BK/DIN、
ICND2069 OUT 或 LED 电流，不能据此声称冷启动暗噪声已消失。

## TXSTALL 与再次复现（21:00 更新）

用户 20:50:57 提供 `DCLK TXSTALL detected` 警告，并提供配置期间
仍有 ROW 的截图。保存其 20:51:04 原始采集为 user-205104.dsl：
三个配置段各有 62 个 ROW，上电/配置帧头 VSYNC 各 1 次。
`probe-rs verify` 对当时的板上固件与首轮 ELF 比对成功，
排除了简单的烧错版本解释。此次复现说明首轮 50 ms 采集验证不足。

后续处理保持双 PIO / 双 DMA 架构：

- scheduler 的配置空闲前缀改用 `ConstStaticCell` 放进 SRAM，
  不再让 30 MHz DMA 从 XIP Flash 读取此前的 `CONFIG_IDLE_PREFIX`。
- 在两个状态机关闭时等两个 TX-only FIFO 都预填充到 8 words，
  然后清历史 TXSTALL、同步开启状态机，避免启动时空 FIFO。
- 原 TXSTALL 检测和警告保留；新增每五秒打印累计健康窗口。

TXSTALL 是 TX FIFO 供数等待标志。上述两处供数风险均已处理，
尚未用单变量实验区分 Flash 前缀与启动预填充各自的贡献，
也未单独证明此前 ROW/VSYNC 复现与 TXSTALL 的因果关系。

通过原 flash.sh 编译、download --verify 和 reset 后，使用
`probe-rs run --chip RP235x --protocol swd --speed 1000 --preverify --verify`
运行同一 ELF，并记录健康计数至 35 秒：
第 5/10/15/20/25/30/35 个轮询窗口的 TXSTALL affected windows 均为 0。
完整日志为 health-40s-rtt.log。此前 sram-prefix-30s-rtt.log
因探针占用未成功连接，不能计入验证。

| 采集 | 完整配置段 | 完整配置段 ROW / VSYNC | 普通帧 |
| --- | --- | --- | --- |
| sram-prefix.dsl（20:56:27） | 3 | 全部 0 / 0 | 291 帧，各 54 ROW |
| health-active.dsl（20:59:25，RTT 运行中） | 2（另有 1 个截断配置段） | 全部 0 / 0 | 293 帧，各 54 ROW |
| health-after-exit.dsl（21:00:12，退出 RTT 后未 reset） | 3 | 全部 0 / 0 | 292 帧，各 54 ROW |

每份分析的全部配置段 ROW 初始/上升/下降均为 0；
配置前缀至下一普通帧 VSYNC 的 ROW 上升沿也为 0。
普通帧周期均为 125.398～125.400 µs。
慢速配置 LE 建立时间仍约 250 ns，两颗配置字无差异。

最终实际烧录文件为 sram-prefix.elf，源码变更为 firmware-sram-prefix.patch。
首轮 after.elf、firmware.patch 保留作为对照。
当前 GCLK=120 MHz 超出指南严格 <100 MHz 范围的构建/运行提示仍保留，
这来自用户现有实验参数，未通过删警告或改参数掩盖。
