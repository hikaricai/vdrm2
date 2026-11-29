//! Decode actual prepared DMA buffers, with independent JSON-derived expectations.
#![allow(dead_code)]
#[path = "../src/protocol.rs"]
mod protocol;
use protocol::*;

fn setting(name: &str) -> usize {
    std::env::var(format!("ICND2069_TIMING_{name}")).unwrap().parse().unwrap()
}

fn main() {
    let initial = if let Some(row) = POINT_ROW { Pattern::Point(TARGET_CHANNEL, row) }
        else if COLUMN_PATTERN { Pattern::Column(TARGET_CHANNEL) }
        else if REVERSE_DIAGONAL { Pattern::DiagonalReverse } else { Pattern::Diagonal };
    let range = [0xffff, 0x8021];
    let initial_image = pattern_frame_range(initial, range);
    let mut stored_config = vec![0; CONFIG_LAYOUT.stored()];
    let mut stored_normal = vec![0; NORMAL_LAYOUT.stored()];
    prepare_stored_frames(&mut stored_config, &mut stored_normal, &initial_image);
    let live = std::env::var("TEST_LIVE_POINT").ok().map(|point| {
        let values: Vec<usize> = point.split_whitespace().map(|v| v.parse().unwrap()).collect();
        (Pattern::Point(values[0], values[1]), values[2])
    });
    let (pattern, shift) = live.unwrap_or_else(|| (initial,
        option_env!("ICND2069_PATTERN_RSHIFT").unwrap_or("0").parse().unwrap()));
    let mut live_regs = *REGISTERS;
    let image = if live.is_some() {
        for (address, rgb) in &mut live_regs {
            match *address {
                0x05 => *rgb = [9; 3],
                0x07 | 0x08 => *rgb = [33; 3],
                0x19 => *rgb = [0x21, 0x82, 0xa3],
                _ => {}
            }
        }
        prepare_live_frames(&mut stored_config, &mut stored_normal, pattern, range, shift, &live_regs,
            LINE_RSHIFT);
        let mut expected = [[0; TOTAL_CHANNELS]; ROWS];
        if let Pattern::Point(x, y) = pattern {
            expected[y][(x + shift) % TOTAL_CHANNELS] = range[1];
        }
        expected
    } else { initial_image };
    for (row, values) in image.iter().enumerate() {
        let column = match pattern {
            Pattern::Column(column) | Pattern::Point(column, _) => column,
            Pattern::Diagonal => row % TOTAL_CHANNELS,
            Pattern::DiagonalReverse => TOTAL_CHANNELS - 1 - row % TOTAL_CHANNELS,
            Pattern::Normal => unreachable!(),
        };
        let column = (column + shift % TOTAL_CHANNELS) % TOTAL_CHANNELS;
        let gray = match pattern {
            Pattern::Point(_, y) => if row == y { 0x8021 } else { 0 },
            _ if ROWS == 1 => 0x8021,
            _ => (0x8021 as f64 + (0xffff - 0x8021) as f64 * row as f64 / (ROWS - 1) as f64).round() as u16,
        };
        for (out, &value) in values.iter().enumerate() {
            assert_eq!(value, if out == column { gray } else { 0 }, "row={row} column={out}");
        }
    }
    let mut config = vec![0; FRAME_WORDS + CFG_POST_CLR_DCLKS];
    let mut normal = vec![0; NORMAL_FRAME_DCLKS];
    if live.is_none() {
        prepare_frames(&mut config, &mut normal, &image);
    }
    for (layout, stored, flat) in [
        (CONFIG_LAYOUT, &stored_config, &mut config),
        (NORMAL_LAYOUT, &stored_normal, &mut normal),
    ] {
        let mut clock = 0;
        for range in layout.ranges(0, layout.total) {
            for word in &stored[range] {
                if live.is_some() {
                    flat[clock] = *word;
                } else {
                    assert_eq!(*word, flat[clock], "stored DMA differs at DCLK {clock}");
                }
                clock += 1;
            }
        }
        assert_eq!(clock, flat.len());
    }
    println!("PASS stored DMA: {} -> {} bytes, config/normal repeats={}/{}",
        (config.len() + normal.len()) * 4,
        (stored_config.len() + stored_normal.len()) * 4,
        CONFIG_LAYOUT.repeats, NORMAL_LAYOUT.repeats);
    if live.is_some() {
        let mut writes = Vec::new();
        let mut words = [0u16; 3];
        let mut high = 0;
        for &pins in &config[..CONFIG_END_WORDS] {
            if pins & LE == 0 {
                if high == WR_CFG {
                    writes.push(words);
                }
                high = 0;
            } else {
                high += 1;
            }
            for (word, mask) in words.iter_mut().zip(RGB_SIN) {
                *word = (*word << 1) | u16::from(pins & mask != 0);
            }
        }
        assert_eq!(writes.len(), CONFIG_WRITES);
        assert_eq!(writes[..2], [[0x00aa; 3], [0x01aa; 3]]);
        for ((addr, rgb), written) in live_regs.iter().zip(&writes[2..]) {
            assert_eq!(*written, rgb.map(|v| u16::from_be_bytes([*addr, v])));
        }
        assert_eq!(writes[writes.len()-2..], [[0x0055; 3], [0x0155; 3]]);
        println!("PASS live register configuration: unlock, 45 RGB writes, lock");
    }
    assert!(config[CONFIG_COMMAND_START..CONFIG_COMMAND_START + EN_OP]
        .iter().all(|word| word & LE != 0));
    let en = match std::env::var("ICND2069_TIMING_EN_START").unwrap().as_str() {
        "off" => None,
        value => Some(value.parse::<usize>().unwrap()),
    };
    let gray = setting("GRAY_START");
    let zero_from = if HDL_BOARD { CPLD_SELECT_DCLKS } else { 0 };
    if gray <= VSYNC || en.is_some_and(|en| en <= VSYNC || gray <= en + EN_OP)
        || (SHORT_DATA && SYNC_START + gray < zero_from + TRANSFER_DCLKS)
        || NORMAL_SCAN_DCLKS / (ROWS * GROUPS) < 20
    {
        // Experimental settings may deliberately merge commands or truncate ROW.
        assert!(normal[SYNC_START..SYNC_START + VSYNC].iter().all(|word| word & LE != 0));
        if let Some(en) = en {
            let start = SYNC_START + en;
            assert!(normal[start..start + EN_OP].iter().all(|word| word & LE != 0));
        }
        println!("PASS raw timing: EN={en:?}, gray={gray}, ROW={}, period={}, scan={} DCLK",
            setting("ROW_START"), setting("ROW_PERIOD"), NORMAL_SCAN_DCLKS);
        return;
    }
    let mut commands = Vec::new();
    let mut width = 0;
    // Start dirty so repeat latch is verified against earlier frame data.
    let mut shift = [u128::MAX; 3];
    let mut row_edges = Vec::new();
    let mut row_widths = Vec::new();
    let mut row_high = 0;
    // Independent physical RGB mapping, not firmware-generated masks.
    let pins: [Option<usize>; 3] = if DEV_BOARD { [Some(13), None, None] }
        else if DIRECT_BOARD { [Some(5), Some(4), Some(3)] }
        else { [Some(0), Some(1), Some(2)] };
    for (t, &word) in normal.iter().enumerate() {
        if word & LE == 0 && width != 0 {
            commands.push((t - width, t, width, shift));
            width = 0;
        }
        for (color, pin) in pins.iter().enumerate() {
            if let Some(pin) = pin {
                shift[color] = shift[color].wrapping_shl(1) | u128::from(word & (1 << pin) != 0);
            }
        }
        if word & LE != 0 { width += 1; }
        if word & ROW != 0 {
            if row_high == 0 { row_edges.push(t); }
            row_high += 1;
        } else if row_high != 0 {
            row_widths.push(row_high);
            row_high = 0;
        }
    }
    assert_eq!((width, row_high), (0, 0));
    assert_eq!(commands[0].2, 3);
    let sync = commands[0].0;
    if let Some(en) = en {
        assert_eq!((commands[1].0 - sync, commands[1].2), (en, 11));
    }
    let prefix = 1 + usize::from(en.is_some());
    assert_eq!(commands.len(), prefix + ROWS * 16, "unexpected commands in normal frame");
    let data = &commands[prefix..];
    let start = sync + setting("GRAY_START");
    assert!(normal[commands[prefix - 1].1..start].iter().all(|w| w & (LE | SIN) == 0));
    for (i, command) in data.iter().enumerate() {
        assert_eq!(command.2, 1);
        let row = i / 16;
        let out = 15 - i % 16;
        if !SHORT_DATA {
            let bits = CHAIN_COPIES * 16;
            let first = start + i * (bits + setting("GRAY_WORD_GAP"))
                + row * setting("GRAY_ROW_GAP");
            assert_eq!(command.0, first + bits - 1);
            assert_eq!(command.1, first + bits);
        }
        for (color, pin) in pins.iter().enumerate() {
            if let Some(pin) = pin {
                for chip in 0..CHAIN_COPIES {
                    let expected = if GRAY_SIN & (1 << pin) != 0 && out < LED_CHANNELS {
                        image[row][chip * LED_CHANNELS + out]
                    } else { 0 };
                    assert_eq!((command.3[color] >> (16 * chip)) as u16, expected,
                        "row={row} out={out} chip={chip} color={color}");
                }
            }
        }
    }
    // Short mode's first transfer may be a repeated zero or a full gray word.
    // The first source bit is anchored even when all leading SIN values are zero.
    if SHORT_DATA {
        let first_pixel = if let Some((Pattern::Point(x, _), shift)) = live {
            (x + shift) % TOTAL_CHANNELS
        } else { latch_pixel(0) };
        let expected_first = if first_pixel % LED_CHANNELS == 15 {
            start + 16 * (1 + first_pixel / LED_CHANNELS)
        } else {
            start + REPEAT_LATCH_GAP + 1
        };
        assert_eq!(data[0].1, expected_first);
    }
    let count = ROWS * GROUPS;
    assert_eq!(row_edges.len(), count);
    assert_eq!(row_widths[0], 12);
    assert!(row_widths[1..].iter().all(|w| *w == 4));
    let first_row = sync + setting("ROW_START");
    let scan = if KEEP_SCAN_TIME { NORMAL_DATA_END - first_row }
        else { count * setting("ROW_PERIOD") };
    for (i, &t) in row_edges.iter().enumerate() {
        assert_eq!(t, first_row + i * scan / count);
        if !DISABLE_RT5990 {
            let rt = t as i32 + rt5990_delay_rows(scan, LINE_RSHIFT);
            let at = |clock: i32| clock.rem_euclid(normal.len() as i32) as usize;
            assert!((rt - 4..rt - 2).all(|clock| normal[at(clock)] & LCK != 0));
            assert!((rt - 2..rt).all(|clock| normal[at(clock)] & LCK == 0));
        }
    }
    if DISABLE_RT5990 {
        assert!(normal.iter().all(|w| w & (LCK | DIN) == 0));
    }
    let last_row_fall = row_edges[count - 1] + row_widths[count - 1];
    let tail = normal.len() + sync - last_row_fall;
    assert!(tail >= setting("FRAME_TAIL"));
    assert!(normal.len() >= data.last().unwrap().1 + 16);
    assert_eq!(normal.last().unwrap() & (LE | ROW), 0);
    println!("PASS {BOARD}: EN={en:?}, ROW={}, gray={}, first_latch={}, last_latch={}, rows={}, tail={}, normal={} DCLK, repeat={}",
        row_edges[0] - sync, start - sync,
        data[0].1 - sync, data.last().unwrap().1 - sync, count, tail, normal.len(), SHORT_DATA);
}
