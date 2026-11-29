use core::sync::atomic::{AtomicU32, Ordering};

use crate::protocol::{Pattern, RegisterTable, CHAIN_COPIES, GROUPS, RAW_REGS, REGISTERS, ROWS, TOTAL_CHANNELS};

// SWD layout: magic, config ID (2 words), applied sequence, 5 picture words,
// 45 register words, then the published sequence.
const REG_START: usize = 9;
const PUBLISHED: usize = REG_START + REGISTERS.len();
#[no_mangle]
static ICND2069_LIVE: [AtomicU32; PUBLISHED + 1] = [const { AtomicU32::new(0) }; PUBLISHED + 1];
const MAGIC: u32 = 0x49434e02;

pub fn start(id: [u32; 2]) {
    ICND2069_LIVE[1].store(id[0], Ordering::Relaxed);
    ICND2069_LIVE[2].store(id[1], Ordering::Relaxed);
    ICND2069_LIVE[0].store(MAGIC, Ordering::Release);
}

pub struct Update {
    pub sequence: u32,
    pub pattern: Pattern,
    pub gray: [u16; 2],
    pub shift: usize,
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
    Some(Update { sequence, pattern, gray: [gray as u16, (gray >> 16) as u16], shift, registers })
}

pub fn acknowledge(sequence: u32) {
    ICND2069_LIVE[3].store(sequence, Ordering::Release);
}
