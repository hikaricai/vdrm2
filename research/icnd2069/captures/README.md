# 采集与实验档案

| 目录 | 用途 |
| --- | --- |
| [20261031/debug16/](20261031/debug16/) | 16 扫参数、命令与恢复过程中的零散采集 |
| [20261031/power_and_reconnect/](20261031/power_and_reconnect/) | 重上电、重新初始化与重连采集 |
| [20261031/uniform255/](20261031/uniform255/) | 固定灰度 255 的输入和输出验证 |
| [20261031/reference/](20261031/reference/) | 参考流程、40 扫与原接收卡对比 |
| [reference/](reference/) | 原 `dbg` 档案，包含 NOVA 参考和 `dsview` 原始采集 |
| [experiments/](experiments/) | 按日期和主题配套归档的抓包、分析、ELF、日志及报告 |
| [legacy_nova/](legacy_nova/) | 已退出当前固件源码的 NOVA 二进制波形与元数据 |
| [logs/](logs/) | 历史运行日志 |
| [metadata/](metadata/) | 整理时保留的 Finder 元数据 |

实验报告：

- [灰度分析](experiments/20261031_analysis_gray/README.md)
- [第二轮灰度分析](experiments/20261031_analysis_gray2/README.md)
- [周期配置刷新](experiments/20261031_config_interval/README.md)
- [40 扫图案验证](experiments/20261031_pattern_validation/README.md)
- [16 扫完整配置](experiments/20261031_scan16_full_config/README.md)
- [单颗全白](experiments/20261031_single_icnd2069_white/README.md)
- [单遍扫描灰度](experiments/20261031_single_sweep_gray/README.md)

新实验使用 `experiments/YYYYMMDD_主题/`；零散抓包使用 `YYYYMMDD/主题/`。实验中的 JSON、日志、源码压缩包和 ELF 保留历史原貌，内部旧路径可通过 [迁移清单](../docs/file-moves.tsv) 查到当前位置。
