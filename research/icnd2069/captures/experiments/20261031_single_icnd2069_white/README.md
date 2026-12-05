# 单颗 ICND2069：只用 DSView 测全白

已烧录 **1 颗 ICND2069、16 扫、16 通道、每帧全量配置、全白灰度 255**。级联数量变量为 `ICND2069_CHAIN_COPIES`，默认 1，支持 1～8。本轮硬件只采集这一个全白用例，使用 DSView 100 MHz、50 ms、0.4 V。

抓包含两个完整帧，所有输入核验通过：

| 检查项 | 帧 1 | 帧 2 |
|---|---:|---:|
| 完整 WR_CFG 序列 | 49 条，匹配 | 49 条，匹配 |
| 扫描寄存器 | 02h=0Fh | 02h=0Fh |
| 灰度字 | 256 个，全部 255 | 256 个，全部 255 |
| 配置字锁存间隔 | 24 DCLK × 48 | 24 DCLK × 48 |
| 灰度字锁存间隔 | 24 DCLK × 240，25 DCLK × 15 | 相同 |
| 有效 OE | 1024 | 1024 |
| OUT0 / OUT1 主脉冲 | 512 / 512 | 512 / 512 |
| 帧周期 | 16.66994 ms | 16.66995 ms |
| OUT0 高电平总时长 | 2.38436 ms | 2.38449 ms |
| OUT1 高电平总时长 | 2.39727 ms | 2.39706 ms |

常规锁存间隔为 16-bit 字加 8 个空闲 DCLK，共 24 DCLK；换行多 1 个空闲 DCLK。之前 8 颗模式的常规间隔为 128+8=136 DCLK。这些实测间隔证明已去掉 7 份重复发送，并非只修改参数标签。单颗模式在最后一个字的末尾仍按 5 个 LE 高电平 DCLK 写配置、1 个 LE 高电平 DCLK 锁存灰度。

OUT0/OUT1 主脉宽中位数 4.65/4.68 µs，两路每帧各 512 个主脉冲，与此前灰度 255 的有效输出数量一致。原始 OE 上升沿为 1070/1076，包含低阈值下的短跳变；原始统计完整保留，核验时去除 <200 ns OE，以 ≥1 µs OUT 主脉冲统计。

CLK 驱动和延迟表与保存快照逐字节一致，帧仍为 208094 个 DCLK，OE 仍按 64×16=1024 个脉冲生成。本轮没有测试其他图案，也没有示波器或 SDO 读回测量；结论限于本次 DSView 波形。

在 `icnd2069/rp2350` 构建：

```sh
# 省略级联数量变量，默认 1
ICND2069_PATTERN=white ICND2069_GRAY=255 cargo build --release --locked

# 显式配置级联数量
ICND2069_CHAIN_COPIES=1 ICND2069_PATTERN=white ICND2069_GRAY=255 cargo build --release --locked
```

烧录及完整参数说明见 [固件 README](../../../rp2350/README.md)。

- [原始 DSView DSL](white_255/capture.dsl)
- [配置、灰度及传输间隔解码](white_255/analysis.json)
- [输入验证摘要](white_255/summary.json)
- [有效 OE 与输出核验](white_255/row_mask_checks.json)
- [烧录和采集日志](white_255/operations.log)
- [实际烧录 ELF](white_255/firmware.elf)

ELF SHA256：`2d468ac2ad0e1d05462066b2cc726aedb3ee9d4ae8b4c0b2b795a181bf690430`。
