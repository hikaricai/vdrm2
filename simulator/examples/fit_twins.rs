//! Check the reconstructed surface against each of the eight model sides.
use glam::Vec3;
use std::collections::HashMap;
use sweep_sim::{
    Scan,
    mesh::{DEMO, Mesh},
};
fn main() {
    let mesh = Mesh::read(DEMO.as_bytes(), false).unwrap();
    for size in 96..=140 {
        let s = Scan::stereo(6, 6000, 25, &mesh, 70., size as f32, 64., 6);
        let mut bins: HashMap<[i32; 3], Vec<Vec3>> = HashMap::new();
        for &(p, _) in &s.cloud {
            bins.entry((p / 2.).floor().as_ivec3().to_array())
                .or_default()
                .push(p);
        }
        let mut worst = 0f32;
        for (i, [a, b, c]) in s.target.iter().copied().enumerate() {
            if i % 6 >= 4 {
                continue;
            }
            for u in 0..=30 {
                for v in 0..=30 - u {
                    let p = a + (b - a) * (u as f32 / 30.) + (c - a) * (v as f32 / 30.);
                    let [x, y, z] = (p / 2.).floor().as_ivec3().to_array();
                    let mut d = 99f32;
                    for dx in -1..=1 {
                        for dy in -1..=1 {
                            for dz in -1..=1 {
                                if let Some(points) = bins.get(&[x + dx, y + dy, z + dz]) {
                                    for q in points {
                                        d = d.min(p.distance(*q));
                                    }
                                }
                            }
                        }
                    }
                    worst = worst.max(d);
                }
            }
        }
        let lost = s
            .frames
            .iter()
            .flat_map(|f| &f.pixels)
            .filter(|p| !p.visible)
            .count();
        println!("{size} {:.2} {lost} {:.2}", worst, s.widths[2]);
    }
}
