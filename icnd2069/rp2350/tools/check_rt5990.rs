//! Host verification of live RT timing, compressed DMA and SWD ABI. No hardware.
#![allow(dead_code)]
#[path = "../src/protocol.rs"]
mod protocol;
use protocol::*;

mod live {
    include!("../src/live.rs");

    pub fn check(timing: protocol::RtTiming, disabled: bool, sequence: u32) {
        let w = &ICND2069_LIVE;
        w[4].store(3, Ordering::Relaxed);
        w[5].store(0, Ordering::Relaxed);
        w[6].store(0, Ordering::Relaxed);
        w[7].store(0, Ordering::Relaxed);
        w[8].store(0xffff0000, Ordering::Relaxed);
        for (i, &(addr, rgb)) in REGISTERS.iter().enumerate() {
            w[REG_START + i].store(u32::from_be_bytes([addr, rgb[0], rgb[1], rgb[2]]), Ordering::Relaxed);
        }
        for (index, value) in [
            (LINE_SHIFT, timing.rows as u32), (DISABLED, u32::from(disabled)),
            (BK_HIGH, timing.bk_high as u32), (FINE_SHIFT, timing.shift as u32),
        ] {
            w[index].store(value, Ordering::Relaxed);
        }
        w[PUBLISHED].store(sequence, Ordering::Release);
        let update = pending(sequence - 1).expect("published request");
        assert!(update.timing == timing);
        assert_eq!(update.disabled, disabled);
        acknowledge(sequence, update.timing, update.disabled);
        assert_eq!(w[3].load(Ordering::Acquire), sequence);
        assert_eq!(w[APPLIED_LINE].load(Ordering::Relaxed), timing.rows as u32);
        assert_eq!(w[APPLIED_CLOCKS].load(Ordering::Relaxed),
            if disabled { 0 } else { timing.phase() as u32 });
        assert_eq!(w[APPLIED_DISABLED].load(Ordering::Relaxed), u32::from(disabled));
        assert_eq!(w[APPLIED_BK_HIGH].load(Ordering::Relaxed), timing.bk_high as u32);
        assert_eq!(w[APPLIED_FINE_SHIFT].load(Ordering::Relaxed), timing.shift as u32);
        assert!(pending(sequence).is_none());
        w[BK_HIGH].store(0, Ordering::Relaxed);
        assert!(pending(sequence - 1).is_none());
    }
}

fn frames(timing: RtTiming) -> (Vec<u32>, Vec<u32>) {
    let c = config_layout_timed(timing);
    let n = normal_layout_timed(timing);
    assert!(c.stored() <= CONFIG_CAPACITY, "configuration SRAM capacity");
    assert!(n.stored() <= NORMAL_CAPACITY, "normal SRAM capacity");
    let mut cfg = vec![0; c.stored()];
    let mut normal = vec![0; n.stored()];
    prepare_timed_frames(&mut cfg, &mut normal, Pattern::Point(0, 0),
        [0, 0xffff], 0, REGISTERS, timing);
    let expand = |stored: &[u32], layout: FrameLayout| {
        layout.ranges(0, layout.total).flat_map(|range| stored[range].iter().copied()).collect()
    };
    (expand(&cfg, c), expand(&normal, n))
}

fn main() {
    let period = NORMAL_MIN_PERIOD;
    let mask = BK | LCK | DIN;
    let base = RtTiming { rows: 0, shift: 0, bk_high: 8 };
    let (_, baseline) = frames(base);
    assert!(baseline[..NORMAL_FIRST_ROW].iter().all(|w| w & BK != 0),
        "idle-to-first-BK must contain no low notch");
    assert!(baseline[NORMAL_FIRST_ROW + NORMAL_SCAN_DCLKS - 8..].iter().all(|w| w & BK != 0),
        "frame tail must remain blank");
    let mut cases = 0;
    for rows in [1 - ROWS as i32, -1, 0, 1, ROWS as i32 - 1] {
        if rows.unsigned_abs() as usize >= ROWS { continue; }
        for shift in [1 - period as i32, -1, 0, 1, period as i32 - 1] {
            for bk_high in [1, 8, period] {
                let timing = RtTiming { rows, shift, bk_high };
                let (cfg, normal) = frames(timing);
                let phase = (rows.unsigned_abs() as usize * NORMAL_SCAN_DCLKS / (ROWS * GROUPS)) as i32
                    * if rows < 0 { -1 } else { 1 } + shift;
                // ICND pins keep their original time, including the shorter
                // waveform's tail when a positive phase extends the frame.
                for t in 0..baseline.len().max(normal.len()) {
                    assert_eq!(baseline.get(t).copied().unwrap_or(PARK) & !mask,
                        normal.get(t).copied().unwrap_or(PARK) & !mask, "ICND moved at {t}");
                }
                let mut expected = vec![BK; normal.len()];
                let wrap = |clock: i32| clock.rem_euclid(normal.len() as i32) as usize;
                for row in 0..ROWS * GROUPS {
                    let edge = normal_row_start(row) as i32 + phase;
                    let next = normal_row_start(row + 1) as i32 + phase;
                    // Nonwrapped display windows are the only places BK is low.
                    let lower = if phase < 0 {
                        (NORMAL_FIRST_ROW as i32 + shift.min(0)).max(0)
                    } else { 0 };
                    for t in (edge - 8 + bk_high as i32).max(lower)..next - 8 {
                        expected[t as usize] &= !BK;
                    }
                    for t in edge - 4..edge - 2 { expected[wrap(t)] |= LCK; }
                    if row % ROWS == 0 {
                        for t in edge - 8..edge + 2 { expected[wrap(t)] |= DIN; }
                    }
                }
                for (t, (&word, &pins)) in normal.iter().zip(&expected).enumerate() {
                    assert_eq!(word & mask, pins, "rows={rows}, shift={shift}, width={bk_high}, t={t}");
                }
                let prefix = (-(NORMAL_FIRST_ROW as i32 - 8 + phase)).max(0) as usize;
                for i in 0..prefix {
                    assert_eq!(cfg[cfg.len() - prefix + i] & mask,
                        expected[expected.len() - prefix + i], "configuration prescan mismatch");
                }
                cases += 1;
                live::check(timing, cases % 2 == 0, cases);
            }
        }
    }
    println!("PASS {BOARD}: {cases} runtime width/phase cases; no head notch; ICND unchanged; \
        compressed DMA, wrapped config prescan, disable true/false and ABI5 readback");
}
