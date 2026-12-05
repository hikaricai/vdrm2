#![allow(dead_code)]
#[path = "/Users/bytedance/rust/vdrm2/icnd2069/rp2350/src/protocol.rs"]
mod protocol;
use protocol::*;

fn main() {
    let image = pattern_frame_range(Pattern::Diagonal, [0, 255]);
    let mut configuration = vec![0; FRAME_WORDS + CFG_POST_CLR_DCLKS];
    let mut normal = vec![0; NORMAL_FRAME_DCLKS];
    prepare_frames(&mut configuration, &mut normal, &image);
    let bytes: Vec<u8> = normal.iter().flat_map(|word| word.to_le_bytes()).collect();
    std::fs::write("/tmp/icnd2069-reference-normal.bin", bytes).unwrap();
    let image_bytes: Vec<u8> = image.iter().flatten().flat_map(|gray| gray.to_le_bytes()).collect();
    std::fs::write("/tmp/icnd2069-reference-image.bin", image_bytes).unwrap();
    println!("normal={} rows={} channels={} led_channels={} gray_mask={:#x} LE={:#x}",
        NORMAL_FRAME_DCLKS, ROWS, CHANNELS, LED_CHANNELS, GRAY_SIN, LE);
}
