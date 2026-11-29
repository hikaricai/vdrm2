"""编辑本文件配置固件；python3 config.py 可查看生成的配置。"""

import json


# 常用调试。改图案、灰度、BK、行偏移或下方 ICND 画质参数后，运行 ./update.sh。
pattern = "point_0_0"                 # 单点例："point_3_8"（列3、行8）
pattern_rshift = 0                    # 图案向右循环移动的列数
gray = (0xFFFF, 0xFFFF)               # 灰度下限、上限；单点用第二项
color = "rgb"                        # r/g/b/rgb；换颜色需要重建烧录
line_shit = 0                        # RT5990 整体移多少行；负数提前
rt5990_shift = 16                     # DIN/LCK/BK 整体移多少 DCLK；负数提前
rt5990_bk_high = 8                    # BK 持续消隐的 DCLK 数；只移动下降沿
disable_rt5990 = False                # True：BK 保持消隐，DIN/LCK 为低

# ICND 画质：一个整数＝RGB 共用；(R, G, B)＝逐色设置。一次先改一项。
# 当前值沿用原配置，注释里的候选只是待实测的起点。
ghost_time = 31                        # 0x0D，消影持续时间 0..31；先试 2、4、8
ghost_level = (30, 25, 23)            # 0x1E，界面档位 0..31；编码=31-档位
ghost_start = 1                       # 0x0F，消影开始间隔 0..15；先保持不动
coupling_enhanced = True              # 0x20 bit6，RGB 同时开关
dark_coupling = 8                     # 0x20，暗块耦合 0..31；可逐色调
coupling_1 = (1, 12, 13)              # 0x0C，耦合优化1；每色须小于 4 × pwm_width
coupling_2 = (False, True, True)      # 0x1F bit5，耦合优化2，逐色开关
first_line_time = (7, 6, 10)          # 0x0E，低灰首行补偿时间 0..31
low_gray_level = 3                    # 0x10，低灰优化 0..3；RGB 同步
low_gray_offset = (1, 1, 5)           # 0x23，低灰偏移 0..15

# 时钟、外部行时序。DCLK 和 timing 改动需要重建烧录；GCLK 倍率可热更新。
dclk_mhz = 30
cfg_dclk_mhz = 10
gclk = "10/(4*1)"                     # P/(M*N)；30 MHz 下按 N=1 推算 75 MHz
gclk_n_code = 1                       # 06h 的原始编码；资料没有完整的 N 映射
pwm_width = 32                       # ICND 的 07h/08h，和 RT5990 的 BK 宽度不同
timing = dict(
    # en_start=15,                    # 未启用；相对 VSYNC
    gray_start=30,                    # 0 曾出现空洞像素
    row_start=28,                     # 相对 VSYNC；单位 DCLK
    gray_word_gap=8,
    gray_row_gap=8,
    row_period=81,                   # 每行 DCLK 数；历史记录小于81有噪声
    frame_tail=0,
)

board = "direct"                     # direct / hdl / dev；板型和级联长度需匹配
chains = 2                           # 灰度级联长度；每颗 direct 有15个可见列
cfg_chains = 4                       # 发送寄存器时的级联长度
lines = 54
scan_repeats = 1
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
    return {f"0x{address:02X}": ",".join(f"0x{v:02X}" for v in values)
            for address, values in regs.items()}


if __name__ == "__main__":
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
    print(json.dumps(config, indent=2))
