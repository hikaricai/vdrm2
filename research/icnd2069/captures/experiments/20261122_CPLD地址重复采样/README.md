# CPLD 地址重复采样假设复现

日期：2026-11-22。离线实验，没有采集硬件波形，没有修改或烧录 RTL。

用户最新实测：地址 0/2 点亮 RGB_x1，地址 1/3 点亮 RGB_x9；示波器上的 SEL_x 序列符合预期。

`tb_address_probe.sv` 对三组、全部 RGB 输出注入相同地址，分别让每个 SEL 位保持一个或三个 CLK 周期。`rtl.log` 使用当前 RTL；`synth.log` 使用 14:24 构建的 `led-synth.v`。两者均在每位一次采样时得到正确映射，每位三次采样时得到偶数地址→0、奇数地址→4。这与用户对地址 0～3 的实测一致，但不是硬件实际重复采样的证据。

从仓库根目录复现 RTL 实验：

```sh
iverilog -g2012 -s tb_address_probe \
  -o icnd2069/captures/experiments/20261122_CPLD地址重复采样/probe \
  lcmxo2/project/icnd2069/rtl/main.sv \
  lcmxo2/project/icnd2069/rtl/select_address.sv \
  lcmxo2/project/icnd2069/rtl/decoder.sv \
  icnd2069/captures/experiments/20261122_CPLD地址重复采样/tb_address_probe.sv
vvp icnd2069/captures/experiments/20261122_CPLD地址重复采样/probe +repeats=1
vvp icnd2069/captures/experiments/20261122_CPLD地址重复采样/probe +repeats=3
```

数学上，仅分隔零被采样三次也足够：`a2 a1 a0 000 1111` 的最后八位是 `a0 000 1111`，因此锁存地址为 `a0 00`。无需假设全部 SEL 位都重复三次。

这次检查的 CPLD 产物：

- `led.bit` SHA-256：`29ae481ed10203c762307893ae7bac16637f9fa1343d2f2c80449b3ac8e81117`
- `led-synth.v` SHA-256：`3feba8de12037c3f2501bb032bc9a0cbb5ae7ceeef89b3194a6561828f190888`

最终码流核验及下一步测点见 [地址分析文档第 10 节](../../../docs/20261122_CPLD地址_SEL_译码与原理图管脚映射.md#10-偶奇地址异常与最终码流核验2026-11-22)。
