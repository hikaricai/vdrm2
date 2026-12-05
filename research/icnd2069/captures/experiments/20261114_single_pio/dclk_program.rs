//! Fixed waveform; changing the SM clock divider changes DCLK frequency.
#[cfg(target_os = "none")]
use embassy_rp::pio::program as pio;
use pio::{Assembler, OutDestination, Program, SideSet};

pub fn fixed_rate(cycles: u32) -> Program<32> {
    assert!(cycles == 4 || cycles == 6);
    let half = cycles / 2;
    let mut asm = Assembler::<32>::new_with_side_set(SideSet::new(false, 1, false));
    // Empty FIFO parks DCLK low. GPIO updates inside the low half-period,
    // before the rising edge; LE command widths count only rising edges.
    asm.pull_with_delay_and_side_set(false, true, (half - 2) as u8, 0);
    asm.out_with_side_set(OutDestination::PINS, 19, 0);
    asm.nop_with_delay_and_side_set((half - 1) as u8, 1);
    asm.assemble_program()
}
