# 2026-11-22 23:05:01 直连 DCLK / LAT / DATA 抓包核验

本次采样中，灰度输入时序与分析时的固件完全一致：164 个完整帧，每帧 54 组、每组 16 次 DATA_LATCH；未发现漏 latch、错位灰度或 DCLK 停顿。该结论仅覆盖逻辑分析仪采到的输入信号，不能据此确认芯片实际接收或 LED 显示无噪声。

## 原始证据与方法

原始文件保留在 [DSLogic U2Pro16-la-261122-230501.dsl](../../../dbg/dsview/DSLogic%20U2Pro16-la-261122-230501.dsl)。SHA256 为 `306f79fe94682b00a9d210083d11387ab7778a340c3e49d982cd141a0f1f536c`。

DSL header 给出 250 MHz 采样率、12,500,992 个采样点，真实时长为 50.003968 ms。会话中的逻辑分析仪配置阈值为 1.6 V。通道未命名；根据跳变、命令和固件逐位匹配，推定 CH1=DCLK、CH2=LE/LAT、CH3=SIN/DATA，CH0 为常量。未发现可用于核验 ROW 的采集通道。

命令只统计 LAT 高期间的 DCLK **上升沿**。对两个 VSYNC 之间的每次 DATA_LATCH，提取截至该上升沿的最后 32 位 SIN，按 MSB-first 解码两颗芯片：最后 16 位为近端芯片，前 16 位为远端芯片。参考数据由分析时的 `protocol::prepare_frames` 和实际 Cargo 构建环境生成，参考图像由 `pattern_frame_range(Diagonal, [0,255])` 生成；这是预期值，不是测量值。

分析时配置为 54 行、2 颗灰度芯片、每颗 15 个有效 LED 通道，OUT15 写零；`scan_repeats=1`、`dclk_mhz=12.5`、`repeat_latch_gap=1`、`pattern=diagonal`、`gray=[0,255]`。保存的 [config.json](config.json) 和 [构建环境](build-env.txt) 用于说明参考数据的来源。

## Latch 与灰度数据

| 检查项 | 实测结果 |
| --- | --- |
| 全采样 DATA_LATCH / VSYNC | 141,828 / 165；首尾含不完整帧 |
| 完整帧数量 | 164 |
| 每完整帧 DATA_LATCH | 全部为 864 = 54×16 |
| 完整数据组数量 | 8,856，每组均为 16 次 latch |
| LAT / DATA 按 DCLK 上升沿逐位比较 | 164 帧全部零差异 |
| 每次 latch 解码的两颗芯片 16-bit word | 283,392 个 word 全部匹配参考图像 |
| 两帧间额外空闲时钟 | 每帧 45 个，LAT / DATA 均保持零 |

每颗芯片有 OUT15..OUT0 共 16 个锁存位置；OUT15 未接 LED，但仍占一个零值位置。代码固定遍历这 16 个位置，灰度传输末尾的 latch 已包含在其中；清零传输如带 latch，也是在写下一个零值位置，不是额外增加一个位置。

第一完整帧的第 0 组（行号从 0 开始），在 **25.400～27.640 µs** 有 15 次零值 latch，间隔均为 2 DCLK；**28.280 µs** 的第 16 次 latch 锁存近端 OUT0=255。之后的 32 DCLK 清零传输 LAT 始终为低，不产生第 17 次 latch。下一组首个 latch 位于 31.000 µs。

![原始采样第一组波形，标出全部16次latch](first-row.svg)

当目标为 OUT0，每组是 15 次短零值 latch + 1 次灰度 latch；其后清零不带 latch。当目标为其他 OUT，每组是 14 次短零值 latch + 1 次灰度 latch + 1 次长清零末尾的零值 latch。只数密集脉冲会漏计长传输末尾的 latch。

| 行 | 目标芯片（近端=0） | 目标 OUT | 解码灰度 | latch 数 |
| --- | --- | --- | --- | --- |
| 0 | 0 | 0 | 255 | 16 |
| 1 | 0 | 1 | 246 | 16 |
| 14 | 0 | 14 | 132 | 16 |
| 15 | 1 | 0 | 123 | 16 |
| 29 | 1 | 14 | 0 | 16 |
| 30 | 0 | 0 | 255 | 16 |

每组只有对应目标位置允许非零，其余位置为零；OUT15 始终为零。上述解码包括两颗芯片交界和斜线 30 列回绕，并覆盖全部 164 个完整帧。详细行级数据见 [rows.csv](rows.csv)，每次 latch 的解码 word 和完整帧统计见 [analysis.json](analysis.json)。

## DCLK 连续性与采样相位

整个采样区间共检测到 625,048 个 DCLK 上升沿。相邻上升沿间隔仅有 76 / 80 / 84 ns，分别出现 5,372 / 614,274 / 5,401 次；最大间隔 84 ns，未出现跨帧停车或长低电平。高电平宽度为 36 / 40 / 44 ns，与名义 12.5 MHz、50% 占空比相容。4 ns 采样分辨率和通道门限延迟下，不能把这些离散值直接解释成 MCU 的真实周期抖动。

每个完整帧相隔 3,807 个 DCLK，实测 VSYNC 间隔为 304.560 或 304.564 µs。其中参考固件序列为 3,762 个时钟，外加上述 45 个 PARK 时钟；这些空闲时钟的 CLK 仍连续。

以下按每个 DATA/LAT 跳变计算：建立时间为跳变到下一个 DCLK 上升沿，保持时间为上一个上升沿到跳变。

| 信号 | 建立时间实测范围 | 保持时间实测范围 | 相对最近 CLK 下降沿的跳变位置 |
| --- | --- | --- | --- |
| DATA | 40～44 ns | 36～40 ns | 提前 0～8 ns，多数提前 4 ns |
| LAT | 32～44 ns | 36～48 ns | 延后 0～8 ns，多数延后 4 ns |

结果与源端修改后的“下降沿更新，上升沿在数据区间中部采样”相容，未再表现为上升沿之后立即改 DATA。接收门限和边沿速度使采到的 DATA/LAT 窗口略有偏移，不能声称实物所有信号都精确为 40/40 ns。

## 验证范围

该采样不含 ROW、RT5990 行驱动信号或 OUT，且不包含上电配置写入，只能验证这一段灰度输入和连续 DCLK。`gclk_mhz=50`、配置寄存器是否写入、内部 PLL 是否锁定、扫描行是否正确以及 LED 噪声均未由此包验证。

1.6 V 逻辑阈值下的正确解码也不等同于 ICND2069 在自身门限处正确识别。之前已核对的数据手册条件 VDD=5 V 时 VIH 最低为 3.5 V；本次数字采样没有测量高电平幅度，不能解除 3.3 V 信号识别不足这一疑点。

本次仅重新构建用于生成参考值，未烧录固件，未修改协议或 GPIO 时序。

## 复现与来源

[analyze.py](analyze.py) 使用 Python 和 NumPy，从原始 DSL 读取采样；[reference-normal.bin](reference-normal.bin) 是按 DCLK 排列的 little-endian u32 GPIO 参考序列，[reference-image.bin](reference-image.bin) 是 54×30 的 little-endian u16 灰度参考值。固件来源快照见 [protocol.rs](protocol.rs)、[dclk_program.rs](dclk_program.rs)，参考生成入口见 [reference.rs](reference.rs)。

在仓库根目录运行（Python 环境需安装 NumPy）：

```sh
python icnd2069/captures/experiments/20261122_230501_直连波形核验/analyze.py \
  'icnd2069/dbg/dsview/DSLogic U2Pro16-la-261122-230501.dsl'
```

脚本会重新生成 JSON、CSV 和由实际采样绘制的 SVG。源代码、配置和采样是独立核验对象；参考与采样逐位一致，仅证明所捕获数字输入符合当前代码的预期。
