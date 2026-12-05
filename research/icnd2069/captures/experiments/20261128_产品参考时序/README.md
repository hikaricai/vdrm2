# 2026-11-28 产品参考波形分析

报告：[产品抓包 DCLK 时序](../../../docs/debug/20261128_产品抓包DCLK时序.md)。

- 原始包：[261024_250m_2s.dsl](../../../../dsview/icnd2069/261024_250m_2s.dsl)，保持原路径，不重复复制。
- `reference_timing.json`：129 个帧头、128 个完整帧、129 个灰度块的统计及独立 Rust 解码核验结果。
- 本次只分析已有波形；没有烧录固件、操作设备或生成模拟波形。

从仓库根目录复现，依赖 Python 3、NumPy 和 Rust：

```bash
python3 -m venv /tmp/icnd2069-timing-venv
/tmp/icnd2069-timing-venv/bin/python -m pip install numpy

# Rust 输出路径须尚不存在；已有结果可直接复用。
cargo run --release --manifest-path dsview/icnd2069/Cargo.toml -- \
  dsview/icnd2069/261024_250m_2s.dsl --chips 8 --format jsonl \
  -o /tmp/icnd2069-reference-commands.jsonl \
  --summary-json /tmp/icnd2069-reference-rust-summary.json

/tmp/icnd2069-timing-venv/bin/python \
  icnd2069/rp2350/tools/analyze_reference_timing.py \
  dsview/icnd2069/261024_250m_2s.dsl \
  --cache /tmp/icnd2069-reference-edges.npz \
  --rust-jsonl /tmp/icnd2069-reference-commands.jsonl \
  -o /tmp/reference_timing.recheck.json
```

`--cache` 仅加速重复分析，使用前检查原包 SHA-256；可省略。
`--rust-jsonl` 用于独立解码交叉检查，也可省略。缓存、完整命令流和运行日志留在临时目录，仓库只保存报告和逐帧结果。

统计口径：`C(t)` 为采样点 t 之前的 DCLK 上升沿数，`K=C(t)-C(VSYNC_LE↑)`。脚本仅适用于该历史通道映射，不能直接套用于当前调试板抓包。
