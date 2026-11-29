//! Fixed waveform; changing the SM clock divider changes DCLK frequency.
#[cfg(target_os = "none")]
use embassy_rp::pio::program as pio;
use pio::{Assembler, InSource, MovDestination, MovOperation, MovSource,
          OutDestination, Program, SetDestination, SideSet};

pub fn fixed_rate(cycles: u32) -> Program<32> {
    assert!(cycles == 4 || cycles == 6);
    let half = cycles / 2;
    let mut asm = Assembler::<32>::new_with_side_set(SideSet::new(false, 1, false));
    // PULL NOBLOCK copies X when FIFO is empty. Keep BK blanked across
    // software frame gaps without repeating any DIN/LCK/LE/ROW pulses.
    // ISR shifts left (configured by the driver); initialize once outside wrap.
    let blank = !crate::protocol::DISABLE_RT5990 && crate::protocol::BK_ACTIVE_HIGH;
    asm.set_with_side_set(SetDestination::X, u8::from(blank), 0);
    asm.mov_with_side_set(MovDestination::ISR, MovOperation::None, MovSource::X, 0);
    asm.in_with_side_set(InSource::NULL, crate::protocol::BK.trailing_zeros() as u8, 0);
    asm.mov_with_side_set(MovDestination::X, MovOperation::None, MovSource::ISR, 0);
    let mut target = asm.label();
    let mut source = asm.label();
    asm.bind(&mut target);
    // Update OUT pins on the falling edge. The next rising edge samples
    // the word halfway between consecutive OUT updates.
    asm.pull_with_delay_and_side_set(false, false, (half - 1) as u8, 1);
    asm.out_with_side_set(OutDestination::PINS, crate::protocol::PIO_OUT_COUNT, 0);
    asm.nop_with_delay_and_side_set((half - 2) as u8, 0);
    asm.bind(&mut source);
    asm.assemble_with_wrap(source, target)
}
