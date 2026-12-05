use super::SIDE;
use anyhow::{Context, Result, bail, ensure};
use glam::{Vec2, Vec3};

pub const DEMO: &str = include_str!("../examples/twin-pyramids.obj");
pub const MAX_BYTES: usize = 6 * 1024 * 1024;
const MAX_FACES: usize = 20000;
pub struct Mesh(pub Vec<[Vec3; 3]>);
impl Mesh {
    pub fn read(bytes: &[u8], stl: bool) -> Result<Self> {
        ensure!(bytes.len() <= MAX_BYTES, "文件超过 6 MiB");
        let mut tri = Vec::new();
        let mut add = |t: [Vec3; 3]| -> Result<()> {
            ensure!(tri.len() < MAX_FACES, "三角面超过 20000 个");
            ensure!(
                t.iter()
                    .all(|p| p.is_finite() && p.abs().max_element() < 1e15),
                "无效顶点坐标"
            );
            tri.push(t);
            Ok(())
        };
        let binary = stl
            && bytes.len() >= 84
            && (bytes.len() - 84) as u64
                == 50 * u32::from_le_bytes(bytes[80..84].try_into()?) as u64;
        if binary {
            for facet in bytes[84..].chunks_exact(50) {
                let v = |i| f32::from_le_bytes(facet[i..i + 4].try_into().unwrap());
                add([12, 24, 36].map(|i| Vec3::new(v(i), v(i + 4), v(i + 8))))?;
            }
        } else {
            let text = std::str::from_utf8(bytes).context("无效模型：需要文本 OBJ 或有效 STL")?;
            let mut vertices = Vec::new();
            for line in text.lines() {
                let mut w = line.split('#').next().unwrap_or("").split_whitespace();
                match (stl, w.next()) {
                    (false, Some("v")) | (true, Some("vertex")) => {
                        let mut val = || -> Result<f32> {
                            Ok(w.next().context("顶点缺少坐标")?.parse()?)
                        };
                        vertices.push(Vec3::new(val()?, val()?, val()?));
                        if stl && vertices.len() == 3 {
                            add([vertices[0], vertices[1], vertices[2]])?;
                            vertices.clear();
                        }
                    }
                    (false, Some("f")) => {
                        let mut face = Vec::new();
                        for item in w {
                            let i = item.split('/').next().unwrap_or("").parse::<i64>()?;
                            let j = if i < 0 {
                                vertices.len() as i64 + i
                            } else {
                                i - 1
                            };
                            face.push(
                                *vertices
                                    .get(j as usize)
                                    .context("OBJ 面引用了不存在的顶点")?,
                            );
                        }
                        ensure!(face.len() >= 3, "OBJ 面少于三个顶点");
                        for j in 1..face.len() - 1 {
                            add([face[0], face[j], face[j + 1]])?;
                        }
                    }
                    _ => {}
                }
            }
            ensure!(!stl || vertices.is_empty(), "STL 三角面不完整");
        }
        ensure!(!tri.is_empty(), "没有找到三角面");
        let (lo, hi) = tri.iter().flatten().fold(
            (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
            |(lo, hi), &p| (lo.min(p), hi.max(p)),
        );
        let span = (hi - lo).max_element();
        if span <= 1e-12 {
            bail!("模型尺寸为零")
        }
        for t in &mut tri {
            for p in t {
                *p = (*p - (lo + hi) * 0.5) / span;
            }
        }
        tri.retain(|t| (t[1] - t[0]).cross(t[2] - t[0]).length_squared() > 1e-15);
        ensure!(!tri.is_empty(), "所有面均退化");
        Ok(Self(tri))
    }
}

/// Coordinates are pixel units in the screen plane; z is signed distance in mm.
pub fn slice(t: [Vec3; 3], mut stamp: impl FnMut(usize, Vec2)) {
    const EPS: f32 = 1e-4;
    if t.iter().all(|p| p.z > EPS) || t.iter().all(|p| p.z < -EPS) {
        return;
    }
    let mut emit = |p: Vec2| {
        if p.min_element() >= 0. && p.max_element() < SIDE as f32 {
            stamp(p.y as usize * SIDE + p.x as usize, p);
        }
    };
    if t.iter().all(|p| p.z.abs() <= EPS) {
        let [a, b, c] = t.map(|p| p.truncate());
        let lo = a.min(b).min(c).floor().max(Vec2::ZERO);
        let hi = a.max(b).max(c).ceil().min(Vec2::splat(SIDE as f32));
        for y in lo.y as i32..hi.y as i32 {
            for x in lo.x as i32..hi.x as i32 {
                let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
                let e = [
                    (b - a).perp_dot(p - a),
                    (c - b).perp_dot(p - b),
                    (a - c).perp_dot(p - c),
                ];
                if e.iter().all(|&x| x >= -EPS) || e.iter().all(|&x| x <= EPS) {
                    emit(p);
                }
            }
        }
        return;
    }
    let mut pts = [Vec2::ZERO; 6];
    let mut n = 0;
    for i in 0..3 {
        let a = t[i];
        let b = t[(i + 1) % 3];
        if a.z.abs() <= EPS {
            pts[n] = a.truncate();
            n += 1;
        }
        if (a.z > EPS && b.z < -EPS) || (b.z > EPS && a.z < -EPS) {
            pts[n] = a.lerp(b, a.z / (a.z - b.z)).truncate();
            n += 1;
        }
    }
    if n == 0 {
        return;
    }
    let a = pts[0];
    let b = pts[n - 1];
    let steps = ((b - a).abs().max_element() * 2.).ceil().max(1.) as usize;
    for i in 0..=steps {
        emit(a.lerp(b, i as f32 / steps as f32));
    }
}
