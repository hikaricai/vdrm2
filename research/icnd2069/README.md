# ICND2069 测试板

当前固件工程在 [rp2350](rp2350/README.md)，构建、运行和工具命令在该目录执行。

2026-11-21 接线采用 RP2350 + LCMXO2-1200HC TG100 IO 扩展板，每条 SIN
固定两颗 ICND2069 级联；新引脚、八时钟 SEL 选址及验证方法见
[固件说明](rp2350/README.md#pico-2-引脚接线)。

| 目录 | 内容 |
| --- | --- |
| [rp2350/](rp2350/README.md) | Rust 固件、Cargo 配置、链接配置和调试工具 |
| [hardware/](hardware/) | 芯片数据手册、测试板原理图和 LED 点阵接法 |
| [docs/](docs/README.md) | 硬件兼容性分析、背景和调试记录 |
| [captures/](captures/README.md) | 原始抓包、分析结果、实验固件与历史波形资源 |

后续文字记录放 `docs/`；独立实验放 `captures/experiments/YYYYMMDD_主题/`，将原始抓包、分析结果、对应 ELF 和实验 README 放在同一个目录。零散采集放 `captures/YYYYMMDD/主题/`，避免堆在工程根目录。

本次整理只移动归档文件并修正文档、工具中的路径。原始抓包、JSON 分析、日志和固件快照保留原内容，其中记录的旧路径属于历史采集信息。文件迁移路径及迁移前 SHA-256 见 [迁移清单](docs/file-moves.tsv)。
