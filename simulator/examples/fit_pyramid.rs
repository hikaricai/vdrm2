//! Compare orientations of the same tall square pyramid, with fixed optical geometry.
use glam::{Quat, Vec3};
use std::collections::HashSet;
use sweep_sim::{Scan, mesh::Mesh};
fn main() {
    let mut best = None;
    for yaw in [15f32, 30., 45.] {
        for tilt in [-60f32, -45., -30., 0., 30., 45., 60.] {
            for lean in [-55f32, -35., 0., 35., 55.] {
                let rot = Quat::from_rotation_y(lean.to_radians())
                    * Quat::from_rotation_x(tilt.to_radians())
                    * Quat::from_rotation_z(yaw.to_radians());
                let verts = [
                    [-30., -30., -56.],
                    [30., -30., -56.],
                    [30., 30., -56.],
                    [-30., 30., -56.],
                    [0., 0., 56.],
                ]
                .map(|p| rot * Vec3::from_array(p));
                let obj = verts
                    .iter()
                    .map(|p| format!("v {:.6} {:.6} {:.6}\n", p.x, p.y, p.z))
                    .collect::<String>()
                    + "f 1 2 5\nf 2 3 5\nf 3 4 5\nf 4 1 5\nf 4 3 2 1\n";
                let m = Mesh::read(obj.as_bytes(), false).unwrap();
                let s = Scan::stereo(6, 6000, 25, &m, 70., 112., 64., 6);
                let tip = s.target[0][2];
                let axis = (s.cfg.observer - (s.cfg.led_center + Vec3::X * 140.)).normalize();
                let up = axis.cross(Vec3::NEG_Y);
                let mut cells = HashSet::new();
                let mut near = f32::INFINITY;
                for &(p, _) in &s.cloud {
                    near = near.min(tip.distance(p));
                    cells.insert(((p.y / 3.).floor() as i32, (p.dot(up) / 3.).floor() as i32));
                }
                // Keep the apex and its silhouette identifiable; compare projected area in 3 mm cells.
                if near < 4. && best.as_ref().is_none_or(|(n, _, _, _, _)| cells.len() > *n) {
                    best = Some((cells.len(), yaw, tilt, lean, obj));
                }
            }
        }
    }
    let (n, y, t, l, obj) = best.unwrap();
    println!(
        "# Tall square pyramid; height/base = 112/60. Yaw {y}, tilt {t}, lean {l} degrees; {n} projected cells.\n{obj}"
    );
}
