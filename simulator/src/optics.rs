use crate::config::Config;
use glam::Vec3;
use serde::Serialize;

pub const EPS: f32 = 0.001;

#[derive(Clone, Debug)]
pub struct Rect {
    pub center: Vec3,
    pub u: Vec3,
    pub v: Vec3,
    pub normal: Vec3,
    pub width: f32,
    pub height: f32,
}

impl Rect {
    pub fn corners(&self) -> [Vec3; 4] {
        let u = self.u * self.width * 0.5;
        let v = self.v * self.height * 0.5;
        [
            self.center - u - v,
            self.center + u - v,
            self.center + u + v,
            self.center - u + v,
        ]
    }

    pub fn contains(&self, p: Vec3) -> bool {
        let q = p - self.center;
        q.dot(self.u).abs() <= self.width * 0.5 + EPS
            && q.dot(self.v).abs() <= self.height * 0.5 + EPS
    }

    /// Intersection strictly inside the segment; endpoints are contacts, not occluders.
    pub fn hit(&self, a: Vec3, b: Vec3) -> Option<Vec3> {
        let dir = b - a;
        let denom = dir.dot(self.normal);
        if denom.abs() < 1e-7 {
            return None;
        }
        let t = (self.center - a).dot(self.normal) / denom;
        let margin = EPS / dir.length().max(EPS);
        if t <= margin || t >= 1.0 - margin {
            return None;
        }
        let p = a + t * dir;
        self.contains(p).then_some(p)
    }

    pub fn reflect(&self, p: Vec3) -> Vec3 {
        p - 2.0 * (p - self.center).dot(self.normal) * self.normal
    }
}

pub fn led(c: &Config) -> Rect {
    let tilt = c.led_tilt_deg.to_radians();
    let yaw = c.led_yaw_deg.to_radians();
    let radial = Vec3::new(yaw.cos(), yaw.sin(), 0.0);
    let u = Vec3::new(yaw.sin(), -yaw.cos(), 0.0);
    let v = radial * tilt.cos() + Vec3::Z * tilt.sin();
    // Apply the third axis AFTER tilt/yaw, about fixed world X.
    // Positive values follow the negative right-hand direction.
    let flip = glam::Quat::from_rotation_x(-c.led_roll_deg.to_radians());
    let u = flip * u;
    let v = flip * v;
    Rect {
        center: c.led_center,
        u,
        v,
        normal: u.cross(v),
        width: c.led_width,
        height: c.led_height,
    }
}

pub fn mirrors(c: &Config, phase: f32) -> Vec<Rect> {
    let mut result = Vec::with_capacity(c.pairs * 2);
    for i in 0..c.pairs {
        let a = phase + std::f32::consts::TAU * i as f32 / c.pairs as f32;
        let n = Vec3::new(a.cos(), a.sin(), 0.0);
        let u = Vec3::new(-a.sin(), a.cos(), 0.0);
        if !c.single {
            result.push(Rect {
                center: n * c.inner_radius + Vec3::Z * c.inner_z,
                u,
                v: Vec3::Z,
                normal: n,
                width: c.mirror_width(c.inner_radius),
                height: c.inner_height,
            });
        }
        result.push(Rect {
            center: n * c.outer_radius + Vec3::Z * c.outer_z,
            u,
            v: Vec3::Z,
            normal: -n,
            width: c.mirror_width(c.outer_radius),
            height: c.outer_height,
        });
    }
    result
}

/// The two reflections translate the screen along the first mirror's outward-facing
/// normal (the reflecting side); reversed order flips the translation.
pub fn virtual_travel(c: &Config) -> f32 {
    let distance = 2. * (c.outer_radius - c.inner_radius);
    if c.reversed { -distance } else { distance }
}

/// Image of a point for a selected mirror whose outward radial direction is n.
pub fn image_point(c: &Config, n: Vec3, p: Vec3) -> Vec3 {
    if c.single {
        p + 2. * (c.outer_radius - p.dot(n)) * n
    } else {
        p + virtual_travel(c) * n
    }
}

#[derive(Clone, Copy, Debug, Serialize)]
pub enum Reject {
    Aperture,
    BackFace,
    Occluded,
}

#[derive(Clone, Debug, Serialize)]
pub struct Ray {
    pub source: Vec3,
    pub inner: Vec3,
    pub outer: Vec3,
    pub eye: Vec3,
    pub virtual_point: Vec3,
    pub phase_deg: f32,
    pub pair: usize,
}

/// Unfold two parallel reflections, then fold the observer ray at the finite mirrors.
pub fn trace(
    c: &Config,
    faces: &[Rect],
    screen: &Rect,
    pair: usize,
    source: Vec3,
    phase: f32,
) -> Result<Ray, Reject> {
    if c.single {
        let mirror = &faces[pair];
        let image = mirror.reflect(source);
        let hit = mirror.hit(c.observer, image).ok_or(Reject::Aperture)?;
        if (source - hit).dot(mirror.normal) <= EPS
            || (c.observer - hit).dot(mirror.normal) <= EPS
            || (hit - source).dot(screen.normal).abs() <= EPS
        {
            return Err(Reject::BackFace);
        }
        for (start, end) in [(source, hit), (hit, c.observer)] {
            if faces.iter().any(|face| face.hit(start, end).is_some())
                || screen.hit(start, end).is_some()
            {
                return Err(Reject::Occluded);
            }
        }
        return Ok(Ray {
            source,
            inner: hit,
            outer: hit,
            eye: c.observer,
            virtual_point: image,
            phase_deg: phase.to_degrees(),
            pair,
        });
    }
    let inner = &faces[2 * pair];
    let outer = &faces[2 * pair + 1];
    let (first, second) = if c.reversed {
        (outer, inner)
    } else {
        (inner, outer)
    };
    let first_image = first.reflect(source);
    let image = second.reflect(first_image);
    let b = second.hit(c.observer, image).ok_or(Reject::Aperture)?;
    let a = first.hit(b, first_image).ok_or(Reject::Aperture)?;
    if (source - a).dot(first.normal) <= EPS
        || (b - a).dot(first.normal) <= EPS
        || (a - b).dot(second.normal) <= EPS
        || (c.observer - b).dot(second.normal) <= EPS
        || (a - source).dot(screen.normal).abs() <= EPS
    {
        return Err(Reject::BackFace);
    }
    for (start, end) in [(source, a), (a, b), (b, c.observer)] {
        if faces.iter().any(|face| face.hit(start, end).is_some())
            || screen.hit(start, end).is_some()
        {
            return Err(Reject::Occluded);
        }
    }
    Ok(Ray {
        source,
        inner: if c.reversed { b } else { a },
        outer: if c.reversed { a } else { b },
        eye: c.observer,
        virtual_point: image,
        phase_deg: phase.to_degrees(),
        pair,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_screen_uses_zero_45_90_orientation() {
        let screen = led(&Config::default());
        assert!((screen.normal - Vec3::Y).length() < 1e-6);
        assert!((screen.u - Vec3::new(1.0, 0.0, 1.0).normalize()).length() < 1e-6);
        assert!((screen.v - Vec3::new(1.0, 0.0, -1.0).normalize()).length() < 1e-6);
        // Existing saved two-angle configurations retain their original orientation.
        let legacy: Config =
            serde_json::from_str(r#"{"led_tilt_deg":45.0,"led_yaw_deg":0.0}"#).unwrap();
        let expected = Vec3::new(-1.0, 0.0, 1.0).normalize();
        assert!((led(&legacy).normal - expected).length() < 1e-6);
    }

    #[test]
    fn polygon_edges_meet() {
        for pairs in [3, 4, 6, 12] {
            let c = Config {
                pairs,
                ..Config::default()
            };
            for gap in [30., 46.237, 70., 90.] {
                let c = Config {
                    outer_radius: c.inner_radius + gap,
                    ..c.clone()
                };
                let m = mirrors(&c, 0.37);
                for i in 0..pairs {
                    for ring in [0, 1] {
                        let a = m[2 * i + ring].corners();
                        let b = m[2 * ((i + 1) % pairs) + ring].corners();
                        assert!(a[1].distance(b[0]) < 0.001 && a[2].distance(b[3]) < 0.001);
                    }
                }
            }
        }
    }

    #[test]
    fn double_reflection_is_translation_and_obeys_reflection_law() {
        let c = Config {
            led_tilt_deg: 45.0,
            led_yaw_deg: 0.0,
            led_roll_deg: 0.0,
            ..Config::default()
        };
        let m = mirrors(&c, 0.0);
        let r = trace(&c, &m, &led(&c), 0, c.led_center, 0.0).unwrap();
        let mut reversed_screen = led(&c);
        reversed_screen.normal = -reversed_screen.normal;
        let back = trace(&c, &m, &reversed_screen, 0, c.led_center, 0.0).unwrap();
        assert!((back.virtual_point - r.virtual_point).length() < 0.001);
        let expected = c.led_center + 2.0 * (c.outer_radius - c.inner_radius) * Vec3::X;
        assert!((r.virtual_point - expected).length() < 0.001);
        for (a, b, d, n) in [
            (r.source, r.inner, r.outer, m[0].normal),
            (r.inner, r.outer, r.eye, m[1].normal),
        ] {
            let incoming = (b - a).normalize();
            let reflected = incoming - 2.0 * incoming.dot(n) * n;
            assert!(reflected.dot((d - b).normalize()) > 0.99999);
        }
    }

    #[test]
    fn aligned_tall_mirrors_block_otherwise_valid_ray() {
        let c = Config {
            inner_z: 0.0,
            inner_height: 600.0,
            outer_z: 0.0,
            outer_height: 600.0,
            led_tilt_deg: 45.0,
            led_yaw_deg: 0.0,
            led_roll_deg: 0.0,
            ..Config::default()
        };
        assert!(matches!(
            trace(&c, &mirrors(&c, 0.0), &led(&c), 0, c.led_center, 0.0),
            Err(Reject::Occluded)
        ));
    }

    #[test]
    fn finite_aperture_rejects() {
        let c = Config {
            outer_height: 1.0,
            led_tilt_deg: 45.0,
            led_yaw_deg: 0.0,
            led_roll_deg: 0.0,
            ..Config::default()
        };
        assert!(matches!(
            trace(&c, &mirrors(&c, 0.0), &led(&c), 0, c.led_center, 0.0),
            Err(Reject::Aperture)
        ));
    }
}
