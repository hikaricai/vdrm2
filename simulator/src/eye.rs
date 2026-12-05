//! Perspective buckets narrow the search; visibility is tested on the exact ray,
//! not by rounding its depth to a depth-map pixel.
use glam::{Vec2, Vec3};
#[cfg(test)]
#[test]
fn partial_occlusion_is_two_sided_and_independent_of_face_order() {
    let point = |x, y, z| Vec3::new(x, y, z);
    let front = [point(0., -1., -1.), point(0., 1., -1.), point(0., 0., 1.)];
    let back = [point(2., -4., -4.), point(2., 4., -4.), point(2., 0., 4.)];
    for (mesh, f, b) in [
        ([front, back], 0, 1),
        ([back, [front[2], front[1], front[0]]], 1, 0),
    ] {
        let eye = Eye::new(&mesh, point(-10., 0., 0.), Vec3::ZERO);
        assert!(eye.visible(point(0., 0., 0.), f));
        assert!(!eye.visible(point(2., 0., 0.), b));
        assert!(eye.visible(point(2., 1.8, -1.), b));
    }
}
const N: usize = 32;
pub struct Eye<'a> {
    triangles: &'a [[Vec3; 3]],
    eye: Vec3,
    axis: [Vec3; 3],
    lo: Vec2,
    scale: Vec2,
    bins: Vec<Vec<usize>>,
}
impl<'a> Eye<'a> {
    pub fn new(triangles: &'a [[Vec3; 3]], eye: Vec3, center: Vec3) -> Self {
        let forward = (center - eye).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let mut v = Self {
            triangles,
            eye,
            axis: [right, right.cross(forward), forward],
            lo: Vec2::ZERO,
            scale: Vec2::ONE,
            bins: vec![vec![]; N * N],
        };
        let bounds: Vec<_> = triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|p| v.project(p));
                (a.min(b).min(c), a.max(b).max(c))
            })
            .collect();
        let (lo, hi) = bounds.iter().fold(
            (Vec2::splat(f32::INFINITY), Vec2::splat(f32::NEG_INFINITY)),
            |(l, h), &(a, b)| (l.min(a), h.max(b)),
        );
        v.lo = lo;
        v.scale = Vec2::splat(N as f32) / (hi - lo).max(Vec2::splat(1e-8));
        for (i, (a, b)) in bounds.into_iter().enumerate() {
            let (x0, y0) = v.bin(a);
            let (x1, y1) = v.bin(b);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    v.bins[y * N + x].push(i);
                }
            }
        }
        v
    }
    fn project(&self, p: Vec3) -> Vec2 {
        let d = p - self.eye;
        Vec2::new(d.dot(self.axis[0]), d.dot(self.axis[1])) / d.dot(self.axis[2])
    }
    fn bin(&self, uv: Vec2) -> (usize, usize) {
        let p = ((uv - self.lo) * self.scale).clamp(Vec2::ZERO, Vec2::splat((N - 1) as f32));
        (p.x as usize, p.y as usize)
    }
    pub fn visible(&self, p: Vec3, face: usize) -> bool {
        let (x, y) = self.bin(self.project(p));
        let ray = p - self.eye;
        let len = ray.length();
        let dir = ray / len;
        for &i in &self.bins[y * N + x] {
            if i == face {
                continue;
            }
            let [a, b, c] = self.triangles[i];
            let e = b - a;
            let f = c - a;
            let h = dir.cross(f);
            let det = e.dot(h);
            if det.abs() < 1e-8 {
                continue;
            }
            let s = self.eye - a;
            let u = s.dot(h) / det;
            if !(-1e-5..=1.00001).contains(&u) {
                continue;
            }
            let q = s.cross(e);
            let v = dir.dot(q) / det;
            if v < -1e-5 || u + v > 1.00001 {
                continue;
            }
            let depth = f.dot(q) / det;
            if depth > 0. && depth < len - 0.001 {
                return false;
            }
        }
        true
    }
}
