"""编辑本文件配置固件；python3 config.py 可查看生成的配置（需要 Python 3.9+）。"""

import argparse
import json
from fractions import Fraction


# 常用调试。改图案、灰度、BK、行偏移或下方 ICND 画质参数后，运行 ./update.sh。
pattern = "diagonal_rev"                 # 单点例："point_3_8"（列3、行8） diagonal diagonal_rev
pattern_rshift = 0                    # 图案向右循环移动的列数
gray = (0xFFFF, 0xFFFF)               # 灰度下限、上限；单点用第二项
color = "rgb"                        # r/g/b/rgb；换颜色需要重建烧录

# ICND2069 手册配置（V4.2，按 PDF 页码）。可分色的项填一个值或 (R, G, B)。
# 除扫描行数和组数外，本区寄存器可用 ./update.sh；一次先改一项。

# p.8 / p.12：扫描行数与组数
lines = 54                           # 0x02[5:0] = 行数 − 1
scan_repeats = 1                     # 0x03[6:0] = 组数 − 1

# p.13：内部 GCLK；手册 §1 的外部 DCLK 在下方「RP2350 外部时序」
gclk = "10/(4*1)"                    # 0x04 写 M，0x05 写 P；P/(M*N)，当前推算 75 MHz
gclk_n_code = 1                      # 0x06[1:0] 原始编码；数学 N 的完整映射未公开

# p.14～15：加速倍率与行时长 A～D；这些字段只控制 ICND 内部时序
first_line_time = (3, 6, 10)         # A：0x0E[4:0]，低灰首行补偿时间 0..31（p.16 第6项）
# B：有效显示时长（手册 p.14～15）。K 同时写入 0x07[7:0] 和 0x08[7:0]，三色共用。
# 加速倍率 1×/2×/4×/8×/16×/32× 对应 K=255/128/64/32/16/8。手册允许手填 1..255，
# 本固件接受 4..255，且每色 coupling_1 < 4×K。K 越大，显示段越长。
# 设 R=P/(M×N)=GCLK/DCLK，则 B=4×K/R+1，单位为 DCLK 周期。
pwm_width = 32
# C：有效显示结束到开始消影的间隔（手册 p.15）。0x0F[3:0] 填 0..15，可逐色设置。
# 每档 2 个 GCLK 周期，即 C=2×ghost_start/R 个 DCLK 周期；0 表示不加间隔。
# 这项只推迟消影开始；消影持续多久由下方 ghost_time（D）控制。
ghost_start = 1
ghost_time = 16                      # D：0x0D[4:0]，消影持续时间 0..31（p.16 第3项）
# E 是手册的换行余量，不是独立寄存器；不用于推导本板外部 ROW 周期。

# p.16：画质配置（第3、6项已列在 A～D）
low_gray_level = 3                   # 1. 0x10[7:6]，低灰优化 0..3，RGB 同步
ghost_level = (31, 25, 23)           # 2. 0x1E[4:0]，消影档位 0..31；编码=31−档位
low_gray_offset = (1, 1, 5)          # 4. 0x23[3:0]，低灰偏移 0..15
# 5. 低灰首行偏移补偿。手册的组合公式有歧义，分开设各字段。
first_line_offset_hi = (1, 1, 2)     # 0x18[5:4]，0..3
first_line_offset_lo = (1, 4, 5)     # 0x19[7:5]，0..7
first_line_offset_extra = 0          # 0x19[4:0]，0..31
coupling_enhanced = True             # 7. 0x20 bit6，耦合增强，RGB 同步
dark_coupling = 8                    # 8. 0x20[4:0]，暗块耦合 0..31
coupling_1 = (1, 12, 13)             # 9. 0x0C，耦合优化1；每色须小于 4 × pwm_width

# p.17：耦合、电流、节能、开路检测
coupling_2 = (False, True, True)     # 10. 0x1F bit5，耦合优化2
current_gain_code = (0x72, 0x76, 0x64) # 11. 0x1C 整字节；bit7 选量程
black_screen_saving = False          # 12. 0x13 bit4，黑屏节能相关位
saving_priority = False             # 12. 0x13 bit2；节能优先按手册将两个位都打开
open_detect_code = 0                 # 13. 0x16 整字节；诊断及读回另走 p.18～19 的流程

# RP2350 外部时序：DCLK、ROW、LE 与灰度输出，改这里需要重建烧录。
dclk_mhz = 30
cfg_dclk_mhz = 10
timing = dict(
    # en_start=15,                    # 未启用；相对 VSYNC
    gray_start=30,                    # 0 曾出现空洞像素
    row_start=28,                     # 相对 VSYNC；单位 DCLK
    gray_word_gap=8,
    gray_row_gap=8,
    row_period=81,                   # 每行 DCLK 数；历史记录小于81有噪声
    frame_tail=0,
)

# RT5990 外部行驱动：直接移动或消隐 RP2350 引脚信号，可热更新。
line_shit = 0                        # RT5990 整体移多少行；负数提前
rt5990_shift = 16                    # DIN/LCK/BK 整体移多少 DCLK；负数提前
rt5990_bk_high = 8                   # BK 持续消隐的 DCLK 数；只移动下降沿
disable_rt5990 = False               # True：BK 保持消隐，DIN/LCK 为低

board = "direct"                     # direct / hdl / dev；板型和级联长度需匹配
chains = 2                           # 灰度级联长度；每颗 direct 有15个可见列
cfg_chains = 4                       # 发送寄存器时的级联长度
config_interval = 10_000
cfg_pre_clr_chains = 0
row_on_cfg = False
cpld_addresses = (3, 3, 3)
pin_drive = dict(strength="12mA", cfg_strength="12mA",
                 slew_rate="fast", cfg_slew_rate="fast", pins="dclk")
repeat_latch = dict(repeat_latch_gap=1)  # 完整写入模式可设 None

# 商用抓包的原始字节；未公开的位保留原值。00h/01h 由固件处理解锁/锁回。
BASE_REGS = {
    0x02: 0x35, 0x03: 0x3F, 0x04: 0x04, 0x05: 0x0A, 0x06: 0x01,
    0x07: 0x20, 0x08: 0x20, 0x09: 0x08, 0x0A: 0x08, 0x0B: 0x00,
    0x0C: (0x01, 0x0C, 0x0D), 0x0D: 0x01, 0x0E: (0x07, 0x06, 0x0A),
    0x0F: 0x01, 0x10: 0xC2, 0x11: 0x21, 0x12: 0x01, 0x13: 0x00,
    0x14: 0x00, 0x15: 0x00, 0x16: 0x00, 0x17: 0xF0,
    0x18: (0x1F, 0x1F, 0x2F), 0x19: (0x20, 0x80, 0xA0),
    0x1A: 0x1F, 0x1B: 0x10, 0x1C: (0x72, 0x76, 0x64), 0x1D: 0x82,
    0x1E: (0x41, 0x46, 0x48), 0x1F: (0x04, 0x20, 0x20), 0x20: 0x48,
    0x21: 0x01, 0x22: 0x1C, 0x23: (0x01, 0x01, 0x05),
    0x70: 0, 0x71: 0, 0x72: 0, 0x73: 0, 0x74: 0,
    0xF0: 0, 0xF1: 0, 0xF2: 0, 0xF3: 0, 0xF4: 0, 0xF5: 0,
}


def rgb(value):
    if isinstance(value, (tuple, list)):
        if len(value) != 3:
            raise ValueError("分色参数必须填写 (R, G, B)")
        return tuple(value)
    return (value,) * 3


def register_words():
    regs = {address: rgb(value) for address, value in BASE_REGS.items()}

    def field(address, mask, shift, value, name, *, reverse=False, flag=False, per_color=True):
        limit = mask >> shift
        if not per_color and isinstance(value, (tuple, list)):
            raise ValueError(f"{name} 必须为 RGB 共用值")
        values = rgb(value)
        if flag:
            if any(type(v) is not bool for v in values):
                raise ValueError(f"{name} 必须用 True 或 False")
        elif any(type(v) is not int or not 0 <= v <= limit for v in values):
            raise ValueError(f"{name} 必须为 0..{limit} 的整数")
        regs[address] = tuple((old & ~mask) | ((limit - v if reverse else v) << shift)
                              for old, v in zip(regs[address], values))

    field(0x0D, 0x1F, 0, ghost_time, "ghost_time")
    field(0x1E, 0x1F, 0, ghost_level, "ghost_level", reverse=True)
    field(0x0F, 0x0F, 0, ghost_start, "ghost_start")
    field(0x20, 0x40, 6, coupling_enhanced, "coupling_enhanced", flag=True, per_color=False)
    field(0x20, 0x1F, 0, dark_coupling, "dark_coupling")
    field(0x0C, 0xFF, 0, coupling_1, "coupling_1")
    if any(v >= 4 * pwm_width for v in regs[0x0C]):
        raise ValueError("coupling_1 必须小于 4 × pwm_width")
    field(0x1F, 0x20, 5, coupling_2, "coupling_2", flag=True)
    field(0x0E, 0x1F, 0, first_line_time, "first_line_time")
    field(0x10, 0xC0, 6, low_gray_level, "low_gray_level", per_color=False)
    field(0x23, 0x0F, 0, low_gray_offset, "low_gray_offset")
    field(0x18, 0x30, 4, first_line_offset_hi, "first_line_offset_hi")
    field(0x19, 0xE0, 5, first_line_offset_lo, "first_line_offset_lo")
    field(0x19, 0x1F, 0, first_line_offset_extra, "first_line_offset_extra")
    field(0x1C, 0xFF, 0, current_gain_code, "current_gain_code")
    field(0x13, 0x10, 4, black_screen_saving, "black_screen_saving", flag=True)
    field(0x13, 0x04, 2, saving_priority, "saving_priority", flag=True)
    field(0x16, 0xFF, 0, open_detect_code, "open_detect_code")
    return {f"0x{address:02X}": ",".join(f"0x{v:02X}" for v in values)
            for address, values in regs.items()}


def line_segments():
    """A–D in DCLK, using the mathematical N from gclk (not the register code)."""
    p, divisors = gclk.replace(" ", "").split("/")
    m, n = map(int, divisors.removeprefix("(").removesuffix(")").split("*"))
    inv_ratio = Fraction(m * n, int(p))
    return [(2 * a * inv_ratio, 4 * pwm_width * inv_ratio + 1,
             2 * c * inv_ratio, 2 * d * inv_ratio)
            for a, c, d in zip(rgb(first_line_time), rgb(ghost_start), rgb(ghost_time))]


def settings():
    config = dict(
        board=board, color=color, pattern=pattern, pattern_rshift=pattern_rshift, gray=gray,
        line_shit=line_shit, rt5990_shift=rt5990_shift, rt5990_bk_high=rt5990_bk_high,
        disable_rt5990=disable_rt5990, dclk_mhz=dclk_mhz, cfg_dclk_mhz=cfg_dclk_mhz,
        timing=timing, chains=chains, cfg_chains=cfg_chains, config_interval=config_interval,
        cfg_pre_clr_chains=cfg_pre_clr_chains, row_on_cfg=row_on_cfg,
        cpld_addresses=cpld_addresses, pin_drive=pin_drive, regs=register_words(),
        regs_high_level=dict(lines=lines, scan_repeats=scan_repeats, pwm_width=pwm_width,
                             gclk=gclk, gclk_n_code=gclk_n_code),
    )
    if repeat_latch is not None:
        config["repeat_latch"] = repeat_latch
    return config


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--line-timing", action="store_true", help="估算 ICND 内部 A～D 时长")
    args = parser.parse_args()
    config = settings()
    if args.line_timing:
        print(f"ICND 内部 A～D；GCLK 倍率：{gclk}（手册公式估算，单位 DCLK）")
        for color_name, segments in zip("RGB", line_segments()):
            a, b, c, d = map(float, segments)
            print(f"{color_name}: A={a:g} B={b:g} C={c:g} D={d:g}")
    else:
        print(json.dumps(config, indent=2))
