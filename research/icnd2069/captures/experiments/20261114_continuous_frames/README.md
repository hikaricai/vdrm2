# 普通帧之间保持 DCLK 连续

2026-11-14 22:43。已编译、烧录并检查 RTT 与实际帧边界波形。

## 实现

仍使用 PIO0 SM0 与 DMA0。启动执行一次 `SET X,0`，随后循环
`PULL NOBLOCK → OUT PINS → NOP`，每 DCLK 仍为 4/6 个 PIO 周期。
FIFO 空时读取 X=0，SIN/LE/ROW 保持低，DCLK 持续运行。
同分频的下一帧直接继续提交 DMA，不排空 FIFO、不停 PIO、不重启分频。
只有实际切换频率才等待 PARK 尾部、关闭状态机、强制 DCLK 低并跳回
初始化入口，改分频和预填 FIFO 后恢复。高速清零与灰度仍在同一连续块。

普通帧有效数据字数不变；软件提交间隔由额外零时钟填充，
因此时钟连续不等于消除了 CPU 提交下一帧所需的时间。
理论 FPS 不包含这段软件时间，实测 FPS 包含。

## 核验

配置为 `chains=2、cfg_chains=4、color=gb`，
灰度 30 MHz、配置 5 MHz、GCLK 90 MHz、54 行、1 遍、
`row_on_cfg=false、config_interval=1000`。

- 编译及实际 PIO 指令检查通过，覆盖当前参数、30/1、12.5/1、
  12.5/1.25、25/25 MHz，以及非法配置速度拒绝检查。
- RTT 五秒窗口：普通 FPS（排除配置帧）7666.74，平均 7614.77，无 panic。
- 两份 50.003968 ms 抓包分别检查 382 个完整普通帧，
  每帧均为 864 次 DATA_LATCH 和 54 个 ROW。
- 帧尾至下一 VSYNC 的 DCLK 周期仅为 32/40 ns，
  与当前采样量化相符；原约 5.47 µs 的长低电平停顿消失。
- 普通帧周期为 130.432～130.440 µs。
- 这两份短窗口没有覆盖配置写入段，配置 WR_CFG 数为 0；
  此处不据此声称验证了寄存器读回或 LED 显示效果。

## 文件

`firmware.elf` 与 `config.json` 是对应固件和参数。
`after.dsl` / `verification.json` 为第一份抓包和核验；
`transition.dsl` / `transition-verification.json` 为第二份抓包和核验
（该窗口同样未覆盖配置）。
`rtt.log` 保存运行日志。

执行 `python3 verify.py` 或 `python3 verify.py transition.dsl`
可复查每帧协议计数及跨帧 DCLK 周期。
