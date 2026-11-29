use core::sync::atomic::{AtomicU32, Ordering};

use crate::protocol::{Pattern, CHAIN_COPIES, ROWS, TOTAL_CHANNELS};

// SWD layout: magic, config ID (2 words), applied sequence, 5 payload words,
// then the published sequence. Host writes the sequence after the payload.
#[no_mangle]
static ICND2069_LIVE: [AtomicU32; 10] = [const { AtomicU32::new(0) }; 10];
const MAGIC: u32 = 0x49434e01;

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
}

pub fn pending(applied: u32) -> Option<Update> {
    let words = &ICND2069_LIVE;
    let sequence = words[9].load(Ordering::Acquire);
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
    Some(Update { sequence, pattern, gray: [gray as u16, (gray >> 16) as u16], shift })
}

pub fn acknowledge(sequence: u32) {
    ICND2069_LIVE[3].store(sequence, Ordering::Release);
}
