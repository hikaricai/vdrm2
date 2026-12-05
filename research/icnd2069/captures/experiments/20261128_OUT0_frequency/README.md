# 2026-11-28 OUT0 频率相关异常：主机证据

完整判断与下一步对照见 [分析记录](../../../docs/debug/20261128_OUT0随频率升高变暗与红色拖影.md)。

本目录不包含新的实物抓包、寄存器读回或修复成功记录。用户实测反馈为：10/40 MHz RGB 正常；20/80 MHz RGB OUT0 偏暗、R 有横向拖影；30/120 MHz RGB OUT0 目标点未正常点亮、R 有横向残影。

后续补充：每段首个扫描位置暗、第二个特别亮，RGB 均有，GB 更明显；每 15 行／斜线 15 通道重复。已据此更新分析记录：斜线的 OUT0/1 同时也是每颗芯片从整段黑区进入亮区的前两个点，尚未分离这两种因素。重新核验的 ROW 脉宽为行 0 高 12 DCLK，行 15/30/45 高 4 DCLK；OUT0 灰度锁存后的间隔比其他非零通道多 2 DCLK。设计了保持目标芯片和帧长不变的 `OUT0↔OUT7、OUT1↔OUT8` 图案对照，尚未在设备上执行。

## 保存内容

- `config.snapshot.json`：本轮开始分析时的配置值，30/120 MHz、cfg=10 MHz、gray=[255,255]；在用户后续改为 30/90 后，按已读取的参数还原归档，JSON 排版已规范化。
- `config.latest-30-90.json`：用户补充“后一像素特别亮”时读取到的配置；文件值不单独证明已经烧录或该现象的测试档位。
- `decode-results.json`：六种主机编码/独立解码结果；每种核对三组 RGB、两颗芯片、54×16 个槽，共 15,552 个通道字。
- `timing-results.json`：按当前协议源码生成的频率/时序计算。时间为理论值，GCLK 假设 N=1。
- `host-check.log`、`cpld-check.log`、`pio-check.log`：本次检查的结果记录。

`decode-results.json` 中的 `t` 为普通 DMA 帧内零起始 DCLK 索引；`row` 为零起始扫描行；`near/far` 为理想移位模型下的近/远端锁存值。`timing-results.json` 的 `repeated_latch_interval_ns` 在关闭重复锁存的 `full_write_20_80` 案例不适用；完整写入相邻锁存通常为 32 DCLK，跨行 33 DCLK。

源文件：`icnd2069/rp2350/src/{protocol,dclk_program,driver}.rs`，`lcmxo2/project/icnd2069/rtl/*.sv`。本轮未改源文件。

## 复用现有检查

在 `icnd2069/rp2350` 执行：

```sh
python3 tools/check_cpld.py
python3 tools/check_dclk.py
```

PIO 检查需要已有 release 构建生成的 host pio-core 库。逐字核验还复用了 `tools/check_diagonal_latch.rs`，编译环境按配置中的 `ICND2069_*` 内部参数设置；不能直接运行无环境变量的 rustc 命令，就声称检查的是当前配置。

主机通过的意义限于编码、理想串行语义和 CPLD 逻辑。没有 ICND2069 模拟电路及内部 SRAM/命令执行时序模型。
