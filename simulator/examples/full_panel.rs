//! Full white panel; identical mirror pairs repeat each sector. Count each pixel once.
use sweep_sim::{SIDE, Scan, optics};
fn main() {
    let s = Scan::new(6, 6000, 25);
    let c = &s.cfg;
    let eyes = Scan::pupils(c);
    let led = optics::led(c);
    println!("镜对角度°　全亮左眼 右眼 双眼共同 并集　高塔并集");
    for f in &s.frames[..s.frames.len() / c.pairs] {
        let faces = optics::mirrors(c, f.phase);
        let n = faces[2 * f.pair].normal;
        let mut counts = [0; 4];
        for j in 0..SIDE * SIDE {
            let coord = |v: usize| (v as f32 + 0.5) / SIDE as f32 - 0.5;
            let src = led.center
                + led.u * (coord(j % SIDE) * led.width)
                + led.v * (coord(j / SIDE) * led.height);
            let [l, r] = eyes
                .each_ref()
                .map(|e| optics::trace(e, &faces, &led, f.pair, src, f.phase).is_ok());
            counts[(l as usize) | ((r as usize) << 1)] += 1;
        }
        println!(
            "{:.2} {} {} {} {} {}",
            n.y.atan2(n.x).to_degrees(),
            counts[1] + counts[3],
            counts[2] + counts[3],
            counts[3],
            SIDE * SIDE - counts[0],
            f.pixels.iter().filter(|p| p.visible).count()
        );
    }
}
