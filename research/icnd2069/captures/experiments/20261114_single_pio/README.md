# 2026-11-14：单 PIO、单 DMA，停机改分频

按用户要求简化 RP2350 驱动。仅使用 PIO0/SM0 和 DMA0；
删除双 DMA bank、描述符链、DMA_IRQ_1 调度及独立 ROW 状态机。
`scheduler.rs` 仅保留顺序帧计数器。

固定 PIO 程序共三条指令：PULL（缺数据时 DCLK 保持低）、
OUT PINS,19、NOP（DCLK 高）。GPIO 字同时包含 LE、SIN、ROW 和
RT5990 信号，不再包含 PIO 跳转地址或速度标签。

每块启动前在 PIO 关闭时改分频、预填充 TX FIFO；
DMA 完成后等待最后一个 DCLK 完成及 PULL 等待，再关 PIO。
普通帧一块；配置帧先发慢速配置块，再关 PIO 改回普通分频发灰度块。
ROW 和 LE 来自同一份数据，不依赖第二个 DMA 的进度。

## 本次实际参数

以 config.json 为准：chains=2、cfg_chains=2、cfg_pre_clr_chains=0、
row_on_cfg=false、lines=54、scan_repeats=1、config_interval=100、
pattern=diagonal、color=r、gray=[0,255]、PWM_WIDTH=32、
DCLK=30 MHz、cfg DCLK=1 MHz、GCLK=90 MHz（按 N=1）。
用户在本轮操作期间调整了清零数和 GCLK，本记录使用最终实际烧录值。

系统时钟 120 MHz；程序每个 DCLK 4 周期，
普通分频 1、配置分频 30。配置块 2668 clocks，
普通帧 3762 clocks，配置后的灰度块 3728 clocks。
两份静态波形总占用 40632 字节。

## 验证

现有 tools/flash.sh 的编译、download --verify、reset 成功。
最终源代码再次编译后，对板上 Flash 执行 probe-rs verify，成功。
初版 ELF 为 firmware.elf，代码差异为 firmware.patch；
最终完整排空版为 final-firmware.elf、final-firmware.patch，
最终 driver 源码为 final-driver.rs，其余源码与归档快照一致。

`python3 tools/check_dclk.py` 检查实际三条 PIO 指令、精确分频、
GPIO ROW 脉宽、普通帧和配置帧命令、低电平块尾；
覆盖 30/1、12.5/1、12.5/1.25、25/25 MHz，均通过。
原有主机编码参考辅助函数仅在主机编译，不参与固件 DMA 输出。

RTT 使用 `probe-rs run --chip RP235x --protocol swd --speed 1000
--preverify --verify` 连续运行至少 30 秒。
每五秒帧计数为 31819、63660、95501、127342、159183、191004，
无 panic 或停滞；日志见 rtt.log。

四路实际接线：CH0 DCLK、CH1 LE、CH2 ROW、CH3 SIN。
采样率 500 MHz，25,000,960 samples，50.00192 ms。

| 检查 | active.dsl（21:13:53，RTT 运行中） | after-exit.dsl（21:15:08，退出 RTT 后） |
| --- | --- | --- |
| 完整慢速配置块 | 3，另有首部截断配置片段 | 3 |
| 完整配置块 WR_CFG | 每块 49 | 每块 49 |
| 配置帧 VSYNC / ROW | 每帧 0 / 0 | 每帧 0 / 0 |
| 两颗串行配置字差异 | 0 | 0 |
| LE 到下一 DCLK 上升沿 | 250～254 ns | 250～254 ns |
| 完整普通帧 | 309 | 315 |
| 普通帧 ROW | 每帧 54 | 每帧 54 |
| 普通帧周期 | 130.382～130.384 µs | 130.382～130.384 µs |
| 完整高速块 DCLK 数 | 3762 或 3728，无中间截断 | 3762 或 3728，无中间截断 |
| 相邻普通块末边沿至下块首边沿 | 5.016～5.028 µs | 5.016～5.028 µs |

上述表格为首版单 DMA。最后补上显式 FIFO 排空和块尾标志重新确认，
避免此前的 TXSTALL 历史标志导致提前关 PIO。最终版再次经原脚本
编译、烧录校验和复位，随后完成 30 秒运行及两次抓包：

| 最终版检查 | final-active.dsl（21:20:51） | final-after-exit.dsl（21:21:48） |
| --- | --- | --- |
| 完整普通帧 | 315，各 54 ROW | 308，各 54 ROW |
| 普通帧周期 | 130.498～130.508 µs | 130.498～130.500 µs |
| 配置段 VSYNC / ROW | 0 / 0 | 0 / 0 |
| 完整高速块 DCLK 数 | 3762 或 3728 | 3762 或 3728 |
| 块间末边沿至下一首边沿 | 5.134～5.144 µs | 5.134～5.144 µs |

最终 RTT 每五秒帧数：31801、63614、95427、127240、159053、190866；
final-rtt.log 记录至少 30 秒持续进度，无 panic。
两份最终分析为 final-active-analysis.json、final-after-exit-analysis.json。
额外逐边沿检查两份最终采集的高速 DCLK：连续周期均为 15～18 个
500 MHz 采样点（30～36 ns，目标 33.33 ns），未出现 20 点及以上的
块内时钟延长；与完整块时钟数检查共同验证供数连续性。

配置段初始 ROW 为低，上升沿及下降沿均为 0；
到下一普通帧 VSYNC 为止也没有 ROW。
该抓包下发送块内没有出现造成时钟块截断的 DMA 断供。
分析复用 ../20261114_row_on_cfg/inspect_four.py，
结果为 active-analysis.json 和 after-exit-analysis.json。

## 停顿与 TXSTALL 的含义

简化实现明确允许块间低电平停顿：普通帧活动时间 125.4 µs，
最终版加约 5.1 µs 软件停顿，完整周期约 130.50 µs。
块间停顿包含等待 FIFO 排空、关 PIO、改分频/预填充及再次启动。
这是本版与此前连续 DMA 链的时序差别。

PULL 在每个正常块尾等待，因此 TXSTALL 在块尾置位是预期行为；
固件利用它等待最后一个脉冲完成，不再把正常块尾打印为缺数警告。
这不等于依赖删警告证明无断供；上述时钟块长度和实际边沿检查是独立证据。

本次只验证 MCU 引脚时序及运行进度，未采集 LED 电流、
OUT0/OUT1 或 RT5990 实际行输出，不能据此声称冷启动暗噪声已消失。
