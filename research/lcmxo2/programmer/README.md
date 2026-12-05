# Pico 下载器：默认固件恢复与接线

日常编译和烧录 FPGA 见 [操作手册](../README.md)。
本文只用于准备新 Pico、恢复下载器固件或核对接线，正常使用无需每次重刷 Pico。

当前使用上游默认 [pico-dirtyJtag-V1.07.uf2](pico-dirtyJtag-V1.07.uf2)，
适用于 Raspberry Pi Pico（RP2040）。引脚为
**GP16=TDI、GP17=TDO、GP18=TCK、GP19=TMS**。

UF2 刷到 **Pico**；`lcmxo2/demo/build-open/led_chaser.bit` 通过 Pico 刷到 **FPGA**。
它们是两个不同的程序。

## 方法一：BOOTSEL 拖入 UF2

1. 按住 Pico 的 BOOTSEL，再把 USB 接到电脑。
2. 出现 `RPI-RP2` 磁盘后松开 BOOTSEL。
3. 把 `lcmxo2/programmer/pico-dirtyJtag-V1.07.uf2` 拖入磁盘。
4. Pico 自动重启，USB 应识别为 DirtyJTAG，VID:PID 为 `1209:c0ca`。

这会替换 Pico 上原有程序。此固件适用于 RP2040，不适用于 RP2350/Pico 2。
其他 RP2040 板需核对板载外设和引脚引出；下列物理脚号只适用于标准 Pico，
RP2040-Zero 等板不能照搬物理脚号。

## 方法二：通过已有 SWD 探针恢复

本机曾使用已接好的 SWD 探针和 `probe-rs` 成功写入并校验。
仅在探针已连接 Pico 的 SWDIO、SWCLK 和 GND 时使用；
普通 Pico USB 连接本身不是 SWD 探针。命令从项目根目录执行：

```sh
cd /Users/bytedance/rust/vdrm2
probe-rs list
probe-rs download --chip RP2040 --protocol swd --binary-format uf2 --verify lcmxo2/programmer/pico-dirtyJtag-V1.07.uf2
probe-rs reset --chip RP2040 --protocol swd
```

连接多个探针时，在 `download` 和 `reset` 中添加
`--probe <probe-rs list 显示的选择器>` 指定目标。没有 SWD 环境直接使用方法一。

## 接线

在两块板断电时接线；拔掉原 HW-USBN-2A 的 JTAG 接线，避免两个下载器同时驱动。
MachXO2 开发板自行供电，Pico 通过 USB 供电。

| Pico GPIO | 标准 Pico 物理脚号 | FPGA 板 J2 脚号 | JTAG 信号 | 信号方向 |
| --- | --- | --- | --- | --- |
| GP16 | 21 | 5 | TDI | Pico → FPGA |
| GP17 | 22 | 7 | TDO | FPGA → Pico |
| GP18 | 24 | 1 | TCK | Pico → FPGA |
| GP19 | 25 | 3 | TMS | Pico → FPGA |
| GND | 23，或其他 GND | 4 或 8 | GND | 共地 |

这里的 TDI/TDO 是同名相接。表中不是 FPGA 的封装脚号，
应接开发板 JTAG 排针上对应的信号。

Pico GPIO 为 3.3 V 逻辑，不耐 5 V；确认 FPGA 的 **JTAG 电压域**
兼容 3.3 V 后直连，低电压 JTAG 应加电平转换。
本接法不连接两板的 3V3、5V、VCC/VREF 电源引脚。
GP20（RST）和 GP21（TRST）保持不接线，不接到 FPGA 的 PROGRAMN、INITN 等脚。

上游默认固件还启用了 GP12/13、GP4/5 的 UART，以及 GP25 状态灯；
SDK 默认标准输出另使用 GP0/1。本用途只连接上述四根 JTAG 信号线和地线。

## 检查恢复结果

macOS 安装工具：

```sh
brew install openfpgaloader
```

连接完成后先以已验证的 100 kHz 读取 JTAG IDCODE，确认器件型号：

```sh
openFPGALoader -c dirtyJtag --freq 100000 --detect
```

这一步不擦写 FPGA 配置。正常结果应包含 Lattice、MachXO2/LCMXO2 型号
及 IDCODE。USB 识别到 Pico 并不等于 JTAG 链路已经连通。

本机已安装 openFPGALoader 1.0.0。默认固件、默认接线下的实际扫描结果：

```text
found 1 devices
index 0:
    idcode 0x12bb043
    manufacturer lattice
    family MachXO2
    model LCMXO2-2000HC
    irlength 8
```

正确 ID 稳定后，回到 [操作手册](../README.md) 编译和烧录。
默认固件下也曾出现 `0xfc006803`、`0xffffffc3`，重刷本身不能保证解决；
异常根因尚未确定，处理顺序见操作手册。

## 上游原始固件来源与校验

- 发布页：https://github.com/phdussud/pico-dirtyJtag/releases/tag/V1.07
- 下载地址：https://github.com/phdussud/pico-dirtyJtag/releases/download/V1.07/dirtyJtag.uf2
- 大小：87,040 字节。
- SHA-256：`d368f45ced6bd31d9c65b2621c0f07fa5284c77c602b3feeac5a7351b8819510`
- 已对照 GitHub release asset 提供的 SHA-256 校验。
- 已检查全部 170 个 UF2 块的魔数、顺序、总数、连续地址和 RP2040 family ID
  `0xe48bff56`，有效负载地址为 `[0x10000000, 0x1000aa00)`。
- 随附上游许可证 `LICENSE.pico-dirtyJtag`、V1.07 默认配置
  `dirtyJtagConfig-V1.07.h`，供核对引脚。
- 上游原始 UF2 已通过 probe-rs 烧录及回读校验，USB 枚举正常，
  配合默认接线已成功读取 MachXO2 IDCODE，并完成 FPGA Flash 烧录及回读校验。

可从项目根目录检查本地文件：

```sh
shasum -a 256 lcmxo2/programmer/pico-dirtyJtag-V1.07.uf2
```

## 历史文件说明

`pico-dirtyJtag-V1.07-gp18-21.uf2`、`dirtyJtagConfig-gp18-21.h`、
`gp18-21.patch` 以及本地 `build-src/`、`build/` 保留自早期定制实验。
该版本使用 GP18=TCK、GP19=TDO、GP20=TDI、GP21=TMS，
**不适用于当前接线**。尤其不要直接重编译现有 `build-src/` 后，
将生成的固件当作默认 V1.07 刷入。恢复下载器使用上面已校验的默认 UF2 即可。

参考：

- [上游使用说明](https://github.com/phdussud/pico-dirtyJtag)
- [openFPGALoader 支持器件](https://trabucayre.github.io/openFPGALoader/compatibility/fpga.html)
- [MachXO2 烧录说明](https://trabucayre.github.io/openFPGALoader/vendors/lattice.html)
