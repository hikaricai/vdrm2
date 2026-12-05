# 动态选址与 SEL 秒级静默：诊断版本

2026-11-22。根因仍待板上证据，当前进度为 `waiting_target_evidence`。本机 `probe-rs list` 返回 `No debug probes were found.`，本轮没有烧录、复位或读取目标芯片。

必须保留的实测：用户确认固定 `decoder select_output (.a(3), ...)` 后输出符合预期；SEL_x 确实会连续数秒为零，示波器观察有效。正常帧每次都应发送八位选址。

## 新发现：RTT 可以停住整个发送循环

`rtt_init_print!(NoBlockSkip, 2048)` 只指定初始化模式。项目实际使用的 `rtt-target 0.6.2` 文档和实现明确允许主机修改通道 flags；打印时重新读取当前模式。若被改成 `BlockIfFull=2`，满缓冲区会自旋等待主机读取。`rprintln!` 包在临界区中，RP2350 实现会屏蔽本核中断。

当前 `main.rs` 每五秒打印 FPS。打印阻塞时，主任务不再发起新 DMA；已有 DMA/FIFO 数据耗尽后，PIO 的 `PULL NOBLOCK` 不停钟而输出 `X=0`。因此 CLK 可以继续跳，SEL/RGB/LAT/ROW 却长期为零。这个机制可以解释秒级静默，不能据此认定用户板上已经发生该机制。

使用项目同版本 RTT 库进行了本机运行实验，模拟主机修改 flags 和两秒不读缓冲：

```text
nonblocking full-buffer print: 0 ms
host-selected blocking full-buffer print: 2001 ms
same full buffer with diagnostic guard: 0 ms
PASS actual rtt-target writer reproduces a seconds-long producer stall
```

临时实验源码与完整日志在 `/tmp/vdrm2-rtt-blocking/`、`/tmp/vdrm2-rtt-blocking-guard-2.log`。这是实际库行为的验证，不是板上波形，也没有验证 probe-rs 0.31.0 本轮曾修改过通道模式。此前“RTT 初始化非阻塞即可排除日志阻塞”的判断应撤回。

### 先读原运行现场，不必先烧诊断固件

`arm-none-eabi-nm` 核对当前 `rp2350/target/thumbv8m.main-none-eabihf/release/icnd2069-demo`（14:46 ELF）以及本目录诊断 ELF，二者 `_SEGGER_RTT` 均为 **0x2000c1c8**。这只确认文件符号地址，尚未确认板上 ELF 版本一致。

探针接入后，在 SEL 长低现场可先执行 RAM 读取；不要先用 RTT attach 消费日志，也不需要先烧录或复位：

```sh
probe-rs read b32 0x2000c1c8 12 --chip RP235x --protocol swd --speed 1000
```

RP2350 32-bit ABI 中，这十二个 word 的解释如下：

| word 下标（零起始） | 内容 |
| --- | --- |
| 0～3 | RTT magic；字节应为 `SEGGER RTT` 加零，前两个 word 为 `47474553`、`52205245` |
| 4、5 | up/down 通道数，本固件应为 1/0 |
| 6、7、8 | 第 0 个 up 通道的名称指针、缓冲指针、缓冲大小 |
| 9、10、11 | write offset、read offset、flags |

`flags & 3 == 2` 表示当前阻塞模式；`(write + 1) % size == read` 表示环形缓冲区满（先确认 size 非零及 offset 在范围内）。二者同时成立，结合停顿 PC 落在 RTT writer，才足以把停顿定位到日志阻塞。若模式为 0 且停顿 PC 不在 writer，转查 DMA/PIO 等待路径。

若 magic 或通道数不符，不解释后续 word，应先核实板上版本或重新定位控制块。运行中连续寄存器读取不是原子快照，判断边界状态需交叉核对；单次读取不能证明阻塞持续时间。

## MCU 诊断

源码通过可选 Cargo feature `dma-diagnostics` 启用，默认构建不包含这些观测。现有编译入口和配置参数保持不变：

```sh
cd icnd2069/rp2350
cargo build --release --locked --features dma-diagnostics
```

随本记录提供的 `dma-diagnostics.elf` 已构建，编译参数为地址 `[7,7,7]`、普通/配置 DCLK 25/12.5 MHz、chains=2、cfg_chains=4、config_interval=1000。修改 JSON 后必须重新构建，不能把此 ELF 当成新参数版本。

诊断包含以下观测：

- FIFO 排空、启动前 FIFO 预填、DMA 完成等待超过 100 ms 时，输出 `DMA_DIAG`：阶段、耗时、源地址、首字、DMA CTRL/count/read/write、IRQ raw/pending/enable、PIO CTRL/FIFO/FDEBUG/PC。
- 五秒 FPS 打印前以及诊断打印前读取 RTT 通道模式。如果发现阻塞模式，改回非阻塞并打印 `RTT_DIAG host_mode=2 changed_to=0 before_runtime_print`。
- DMA 等待增加 100 ms 定时轮询。若 DMA 已完成但任务未被及时唤醒，这个轮询可能使它恢复，随后输出 `dma_completed_late`。故该诊断版本可能缩短或消除原停顿，需要结合日志判断，不能仅凭“症状消失”认定原因。
- 定时轮询无法在本核中断已经屏蔽或 CPU 被调试器 halt 时提供实时日志。若这些情况发生，仍需要调试器读取 PC、PRIMASK、RTT flags 和 DMA/PIO 寄存器。

| 诊断证据 | 判断范围 |
| --- | --- |
| `RTT_DIAG host_mode=2` | 证明通道模式被改成了阻塞；仍需结合缓冲区满、停顿时机或对照实验确认原停顿来自打印 |
| `await_dma` 且 count 长时间不变、FIFO 为零 | 检查 DMA busy、DREQ、源地址及总线错误；不能仅凭 count 认定 DMA 硬件故障 |
| `dma_completed_late` 且 elapsed 接近 100 ms | 检查 IRQ/唤醒延迟；该行本身不证明丢 IRQ |
| `drain_fifo`、FIFO 长期非零 | 检查 SM 是否仍使能、PC、时钟和 FIFO 消耗 |
| `prefill_fifo`、FIFO 一直不足 | 检查 DMA 是否启动、DREQ、传输计数与源地址 |

## CPLD 诊断

[诊断源码](../../../../lcmxo2/project/icnd2069/diagnostics/main.sv) 保留三组后缀 7 的组合 RGB 输出，以用户 `.a(3)` 成功路径为基线，同时保留原接收逻辑并引出内部状态。普通 `rtl/main.sv` 没有改动。

**其他后缀输出成为诊断信号，不能按原 RGB 数据用途解释它们。** `address-observer.bit` 尚未烧录。先完成当前运行现场的保存/读取，再决定是否切换诊断码流。

优先观察第一组的三位地址及内部时钟计数：

| 信号 | 第 1 组 U1 脚号 | 第 2 组 U1 脚号 | 第 3 组 U1 脚号 |
| --- | --- | --- | --- |
| address[0]，R_x9 | 71 | 65 | 57 |
| address[1]，G_x9 | 67 | 61 | 51 |
| address[2]，B_x9 | 69 | 63 | 53 |
| 每个内部 CLK 上升沿翻转，R_x11 | 70 | 64 | 58 |
| filled[2]，G_x11 | 66 | 60 | 52 |
| 每次地址锁存翻转，B_x11 | 68 | 62 | 54 |

正常 CLK 为 25 MHz 时，R_x11 应为约 12.5 MHz；配置 12.5 MHz 时应为约 6.25 MHz。它是 FF 计数输出，可用于观察 CPLD 实际识别的时钟活动。

其余状态的规则对三组相同：后缀 1 的 R/G/B 分别为 history[0/1/2]；后缀 3 的 R/G/B 为 history[3/4/5]；后缀 5 的 R/G/B 为 history[6]、filled[0]、filled[1]。history[0] 即最近一次 SEL 采样值。filled 正常累计到 7 后保持。

发送地址 1 时应锁存 `001`，地址 3 时应锁存 `011`，当前地址 7 应锁存 `111`。若看到 `100`，可直接确认地址接收状态错误；再结合 history、锁存翻转和 CLK/SEL 输入判断错误发生在哪里。诊断输出增加了扇出并改变布局布线，原故障可能随实现变化，不能用新版本成功排除旧版本的物理时序问题。

构建复用现有 `build.sh`、`synth.sh`、LPF 和工具链，输出默认放临时目录：

```sh
bash lcmxo2/project/icnd2069/diagnostics/build.sh
```

## 已验证与尚缺证据

| 假设 | 状态 | 依据 / 仍缺什么 |
| --- | --- | --- |
| 固定地址 3 的 RGB 译码或输出路径本身错误 | 对该地址的实测已排除 | 用户确认固定 `.a(3)` 正常；不扩大为所有路径均验证 |
| 每位一次采样时，接收 RTL 算错地址 | 理想模型已排除 | 原 RTL 与综合网表八地址检查一致 |
| CPLD 重复采样导致 0/2→0、1/3→4 | 板上未定 | 三次采样精确复现；仍缺实际内部状态/同步波形 |
| 最终寄存器模式、地址位或 LUT 编码损坏 | 未发现；物理实现仍未定 | 旧动态码流的结构核验没有发现上述错误，不替代芯片实测 |
| RTT 阻塞造成秒级 SEL 低电平 | 库机制已验证，板上未定 | 满缓冲区运行实验 2001 ms；仍缺板上 flags、缓冲状态和停顿对照 |
| DMA 或 IRQ/任务唤醒停顿 | 未定 | 已准备阶段与寄存器观测，尚无板上日志 |

验证范围：诊断和普通无 feature 的 MCU release 构建均通过；CPLD 综合、布局布线、打包通过；观测映射、八地址单次/三次采样以及后缀 7 RGB 成功路径通过 RTL 和综合网表仿真。本轮没有硬件运行验证。

最终诊断文件 SHA-256：

- `address-observer.bit`：`bd3f75f44c4b0f9b5600ba5c06392b3edae0f2bd3c3081e9c85bac0a3c7805f2`
- `dma-diagnostics.elf`：`c1a30072b68b5cfd4fda962b6d3f5db24a9b143779f9dca6698acda33e172425`
