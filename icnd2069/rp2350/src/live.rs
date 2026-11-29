use core::sync::atomic::{AtomicU32, Ordering};

use crate::protocol::{self, Pattern, RegisterTable, CHAIN_COPIES, GROUPS, RAW_REGS, REGISTERS, ROWS, TOTAL_CHANNELS};

// SWD layout: magic, config ID (2 words), applied sequence, 5 picture words,
// 45 register words, rows/disable/BK width/fine shift, published sequence,
// applied rows/clocks/disable/BK width/fine shift.
const REG_START: usize = 9;
const LINE_SHIFT: usize = REG_START + REGISTERS.len();
const DISABLED: usize = LINE_SHIFT + 1;
const BK_HIGH: usize = LINE_SHIFT + 2;
const FINE_SHIFT: usize = LINE_SHIFT + 3;
const PUBLISHED: usize = LINE_SHIFT + 4;
const APPLIED_LINE: usize = PUBLISHED + 1;
const APPLIED_CLOCKS: usize = PUBLISHED + 2;
const APPLIED_DISABLED: usize = PUBLISHED + 3;
const APPLIED_BK_HIGH: usize = PUBLISHED + 4;
const APPLIED_FINE_SHIFT: usize = PUBLISHED + 5;
#[no_mangle]
static ICND2069_LIVE: [AtomicU32; APPLIED_FINE_SHIFT + 1] =
    [const { AtomicU32::new(0) }; APPLIED_FINE_SHIFT + 1];
const MAGIC: u32 = 0x49434e05;

pub fn start(id: [u32; 2]) {
    ICND2069_LIVE[1].store(id[0], Ordering::Relaxed);
    ICND2069_LIVE[2].store(id[1], Ordering::Relaxed);
    acknowledge(0, protocol::RT_TIMING, protocol::DISABLE_RT5990);
    ICND2069_LIVE[0].store(MAGIC, Ordering::Release);
}

pub struct Update {
    pub sequence: u32,
    pub pattern: Pattern,
    pub gray: [u16; 2],
    pub shift: usize,
    pub timing: protocol::RtTiming,
    pub disabled: bool,
    pub registers: RegisterTable,
}

pub fn pending(applied: u32) -> Option<Update> {
    let words = &ICND2069_LIVE;
    let sequence = words[PUBLISHED].load(Ordering::Acquire);
    if sequence == 0 || sequence == applied {
        return None;
    }
    let x = words[5].load(Ordering::Relaxed) as usize;
    let y = words[6].load(Ordering::Relaxed) as usize;
    let pattern = match words[4].load(Ordering::Relaxed) {
        0 => Pattern::Diagonal,
        1 => Pattern::DiagonalReverse,
        2 if x < TOTAL_CHANNELS => Pattern::Column(x),
        3 if x < CHAIN_COPIES * 15 && y < ROWS => Pattern::Point(x, y),
        _ => return None,
    };
    let shift = words[7].load(Ordering::Relaxed) as usize;
    let timing = protocol::RtTiming {
        rows: words[LINE_SHIFT].load(Ordering::Relaxed) as i32,
        shift: words[FINE_SHIFT].load(Ordering::Relaxed) as i32,
        bk_high: words[BK_HIGH].load(Ordering::Relaxed) as usize,
    };
    let disabled = words[DISABLED].load(Ordering::Relaxed);
    if !timing.valid() || disabled > 1 {
        return None;
    }
    let gray = words[8].load(Ordering::Relaxed);
    let mut registers = *REGISTERS;
    if !RAW_REGS.is_empty() {
        for (i, (address, rgb)) in registers.iter_mut().enumerate() {
            let [addr, r, g, b] = words[REG_START + i].load(Ordering::Relaxed).to_be_bytes();
            if addr != *address || match addr {
                0x02 => r != g || r != b || usize::from(r & 0x3f) + 1 != ROWS,
                0x03 => r != g || r != b || usize::from(r & 0x7f) + 1 != GROUPS,
                _ => false,
            } {
                return None;
            }
            *rgb = [r, g, b];
        }
    }
    Some(Update { sequence, pattern, gray: [gray as u16, (gray >> 16) as u16],
        shift, timing, disabled: disabled != 0, registers })
}

pub fn acknowledge(sequence: u32, timing: protocol::RtTiming, disabled: bool) {
    ICND2069_LIVE[APPLIED_LINE].store(timing.rows as u32, Ordering::Relaxed);
    ICND2069_LIVE[APPLIED_CLOCKS].store(
        if disabled { 0 } else { timing.phase() as u32 },
        Ordering::Relaxed);
    ICND2069_LIVE[APPLIED_DISABLED].store(u32::from(disabled), Ordering::Relaxed);
    ICND2069_LIVE[APPLIED_BK_HIGH].store(timing.bk_high as u32, Ordering::Relaxed);
    ICND2069_LIVE[APPLIED_FINE_SHIFT].store(timing.shift as u32, Ordering::Relaxed);
    ICND2069_LIVE[3].store(sequence, Ordering::Release);
}
