//! Fixed LED → finite rotating mirror pair → observer. All lengths in mm.
pub mod config;
mod eye;
mod figure;
pub mod mesh;
pub mod optics;
use config::Config;
pub use figure::{scene, svg};
use glam::Vec3;
use optics::Ray;
use std::f32::consts::TAU;
use std::fmt::Write;

pub const SIDE: usize = 64;
pub const DEFAULT_SIZE: f32 = 106.;
pub const DEFAULT_GAP: f32 = 70.;
pub const COLORS: [&str; 4] = ["#b5753f", "#f3bf79", "#ffdc99", "#976144"];

pub struct Pixel {
    pub col: usize,
    pub row: usize,
    pub band: usize,
    pub q: Vec3,
    pub visible: bool,
    /// 1=left, 2=right, 3=both. One physical source pixel per sample.
    pub eyes: u8,
    pub depth_mm: f32,
}
pub struct Frame {
    pub pixels: Vec<Pixel>,
    pub ray: Option<Ray>,
    /// Whether any LED pixel could reach either eye, independent of the model.
    pub screen_visible: bool,
    pub pair: usize,
    pub phase: f32,
}
pub struct Scan {
    pub cfg: Config,
    pub fps: usize,
    pub rps: usize,
    pub frames: Vec<Frame>,
    pub cloud: Vec<(Vec3, usize)>,
    pub target: Vec<[Vec3; 3]>,
    pub widths: [f32; 3],
}
impl Scan {
    pub const MAX_LED_GAP: f32 = 60.;

    /// Minimum clearance at zero phase, with 1 mm spare beyond the swept vertices.
    pub fn min_led_gap(pairs: usize) -> f32 {
        let r = Config::default().inner_radius;
        (r / (std::f32::consts::PI / pairs as f32).cos() - r + 1.).ceil()
    }

    pub fn new(pairs: usize, fps: usize, rps: usize) -> Self {
        Self::from_mesh(
            pairs,
            fps,
            rps,
            &mesh::Mesh::read(mesh::DEMO.as_bytes(), false).unwrap(),
        )
    }
    pub fn from_mesh(pairs: usize, fps: usize, rps: usize, model: &mesh::Mesh) -> Self {
        Self::with_size(pairs, fps, rps, model, DEFAULT_GAP, DEFAULT_SIZE)
    }
    pub fn with_size(
        pairs: usize,
        fps: usize,
        rps: usize,
        model: &mesh::Mesh,
        gap: f32,
        size: f32,
    ) -> Self {
        Self::stereo(pairs, fps, rps, model, gap, size, 64., 6)
    }
    pub fn stereo(
        pairs: usize,
        fps: usize,
        rps: usize,
        model: &mesh::Mesh,
        gap: f32,
        size: f32,
        ipd: f32,
        subdivisions: usize,
    ) -> Self {
        Self::stereo_with_led_gap(
            pairs,
            fps,
            rps,
            model,
            gap,
            size,
            ipd,
            subdivisions,
            Self::min_led_gap(pairs),
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn stereo_with_led_gap(
        pairs: usize,
        fps: usize,
        rps: usize,
        model: &mesh::Mesh,
        gap: f32,
        size: f32,
        ipd: f32,
        subdivisions: usize,
        led_gap: f32,
    ) -> Self {
        Self::with_layout(
            pairs,
            fps,
            rps,
            model,
            gap,
            size,
            ipd,
            subdivisions,
            led_gap,
            0,
        )
    }
    #[allow(clippy::too_many_arguments)]
    pub fn with_layout(
        pairs: usize,
        fps: usize,
        rps: usize,
        model: &mesh::Mesh,
        gap: f32,
        size: f32,
        ipd: f32,
        subdivisions: usize,
        led_gap: f32,
        layout: u32,
    ) -> Self {
        assert!((0. ..=80.).contains(&ipd) && [1, 3, 6].contains(&subdivisions));
        assert!(
            [4, 6].contains(&pairs)
                && [3000, 6000, 9000].contains(&fps)
                && [10, 20, 25, 30].contains(&rps)
        );
        assert!((Self::min_led_gap(pairs)..=Self::MAX_LED_GAP).contains(&led_gap));
        let mut cfg = Config {
            pairs,
            ipd,
            subdivisions,
            target_size: size,
            inner_z: -47.5,
            inner_height: 95.,
            led_center: Vec3::new(0., 0., -95.),
            outer_radius: Config::default().inner_radius + gap,
            // patent6 original mounting: +X side, U/V diagonal in the XZ plane.
            // Retain the original orientation while moving the panel nearer the lower ring.
            led_pixels: SIDE,
            outer_z: 20.,
            outer_height: 80.,
            // Fixed above the axis even when moving the outer array.
            observer: Vec3::new(0., 0., 102.474),
            ..Config::default()
        };
        let near = optics::led(&cfg)
            .corners()
            .into_iter()
            .map(|p| p.x)
            .fold(f32::INFINITY, f32::min);
        cfg.led_center.x = cfg.inner_radius + led_gap - near;
        if layout != 0 {
            cfg.reversed = layout == 1;
            cfg.single = layout == 2;
            std::mem::swap(&mut cfg.inner_z, &mut cfg.outer_z);
            std::mem::swap(&mut cfg.inner_height, &mut cfg.outer_height);
            // Keep the screen inside the circle inscribed in the lower mirror ring.
            // This guarantees at least 10 mm of radial clearance as the ring rotates.
            cfg.led_center = Vec3::new(cfg.outer_radius - 10. + near, 0., -85.);
            cfg.observer = Vec3::new(
                cfg.outer_radius / (std::f32::consts::PI / pairs as f32).cos() + 45.,
                0.,
                100.,
            );
            if cfg.single {
                cfg.observer = Vec3::new(0., 0., cfg.outer_z + cfg.outer_height * 0.5 + 40.);
            }
        }
        Self::compute(cfg, fps, rps, model)
    }
    fn compute(cfg: Config, fps: usize, rps: usize, model: &mesh::Mesh) -> Self {
        let pairs = cfg.pairs;
        let screen = optics::led(&cfg);
        let virtual_center = optics::image_point(&cfg, Vec3::X, screen.center);
        // The object faces the observer, independently of how the LED is mounted.
        let toward_eye = (cfg.observer - virtual_center).normalize();
        let right = Vec3::Z.cross(toward_eye).normalize();
        let up = toward_eye.cross(right);
        let center = virtual_center - 6. * toward_eye;
        let world: Vec<_> = model
            .0
            .iter()
            .map(|&t| {
                t.map(|p| {
                    let local = p * cfg.target_size;
                    center + local.x * right - local.y * toward_eye + local.z * up
                })
            })
            .collect();
        let observers = Self::pupils(&cfg);
        let eye = observers
            .each_ref()
            .map(|c| eye::Eye::new(&world, c.observer, center));
        let n = fps / rps * cfg.subdivisions;
        let pitch = screen.width / SIDE as f32;
        let source = |col: usize, row: usize| {
            let offset = |i: usize| (i as f32 + 0.5) / SIDE as f32 - 0.5;
            screen.center
                + screen.u * (offset(col) * screen.width)
                + screen.v * (offset(row) * screen.height)
        };
        let basis = |p: Vec3| {
            Vec3::new(
                p.dot(screen.u) / pitch,
                p.dot(screen.v) / pitch,
                p.dot(screen.normal),
            )
        };
        let triangles: Vec<_> = world
            .iter()
            .map(|&t| {
                let n = (t[1] - t[0]).cross(t[2] - t[0]).normalize();
                // Four RGB shades on the actual LED, keyed to surface orientation.
                let (x, z) = (n.dot(right), n.dot(up));
                let color = if x.abs() > z.abs() {
                    if x > 0. { 0 } else { 1 }
                } else if z > 0. {
                    2
                } else {
                    3
                };
                (t, t.map(|p| basis(p - screen.center)), color as u8 + 1)
            })
            .collect();
        let frames: Vec<Frame> = (0..n)
            .map(|k| {
                let phase = TAU * k as f32 / n as f32;
                let faces = optics::mirrors(&cfg, phase);
                // Schedule exactly one pair per physical LED frame; ties resolved by index arithmetic.
                let pair = (pairs - ((2 * k * pairs + n) / (2 * n)) % pairs) % pairs;
                // Test the whole panel, even when the model has no slice here.
                let screen_visible = (0..SIDE * SIDE).any(|j| {
                    let p = source(j % SIDE, j / SIDE);
                    observers
                        .iter()
                        .any(|eye| optics::trace(eye, &faces, &screen, pair, p, phase).is_ok())
                });
                let normal = if cfg.single {
                    -faces[pair].normal
                } else {
                    faces[2 * pair].normal
                };
                let shift = optics::virtual_travel(&cfg) * normal;
                let image = |p| optics::image_point(&cfg, normal, p);
                let mut pixels = Vec::new();
                let mut ray = None;
                let offset = Vec3::new(SIDE as f32 / 2., SIDE as f32 / 2., 0.) - basis(shift);
                let mut grid = [[0u8; SIDE * SIDE]; 2];
                let mut depth = [[f32::INFINITY; SIDE * SIDE]; 2];
                let corner = screen.center + shift - (screen.u + screen.v) * (screen.width * 0.5);
                for (i, &(world_t, t, ink)) in triangles.iter().enumerate() {
                    let slice = if cfg.single {
                        world_t.map(|p| {
                            basis(image(p) - screen.center)
                                + Vec3::new(SIDE as f32 / 2., SIDE as f32 / 2., 0.)
                        })
                    } else {
                        t.map(|p| p + offset)
                    };
                    mesh::slice(slice, |j, uv| {
                        let p = if cfg.single {
                            image(
                                screen.center - (screen.u + screen.v) * (screen.width * 0.5)
                                    + (uv.x * screen.u + uv.y * screen.v) * pitch,
                            )
                        } else {
                            let p = corner + (uv.x * screen.u + uv.y * screen.v) * pitch;
                            p
                        };
                        for e in 0..2 {
                            let d = p.distance(observers[e].observer);
                            if d < depth[e][j] && eye[e].visible(p, i) {
                                grid[e][j] = ink;
                                depth[e][j] = d;
                            }
                        }
                    });
                }
                for row in 0..SIDE {
                    for col in 0..SIDE {
                        let j = row * SIDE + col;
                        if grid[0][j] | grid[1][j] == 0 {
                            continue;
                        }
                        let s = source(col, row);
                        let q = if cfg.single { image(s) } else { s + shift };
                        let mut eyes = 0u8;
                        for e in 0..2 {
                            if grid[e][j] != 0 {
                                if let Ok(r) =
                                    optics::trace(&observers[e], &faces, &screen, pair, s, phase)
                                {
                                    eyes |= 1 << e;
                                    if ray.is_none() {
                                        ray = Some(r);
                                    }
                                }
                            }
                        }
                        let e = match eyes {
                            1 => 0,
                            2 => 1,
                            _ => usize::from(depth[1][j] < depth[0][j]),
                        };
                        let band = grid[e][j] as usize - 1;
                        pixels.push(Pixel {
                            col,
                            row,
                            band,
                            q,
                            visible: eyes != 0,
                            eyes,
                            depth_mm: depth[e][j],
                        });
                    }
                }
                Frame {
                    pixels,
                    ray,
                    screen_visible,
                    pair,
                    phase,
                }
            })
            .collect();
        let mut occupied = std::collections::BTreeSet::new();
        let cloud = frames
            .iter()
            .flat_map(|f| &f.pixels)
            .filter(|p| p.visible)
            .filter(|p| occupied.insert(((p.q * 100.).round().as_ivec3().to_array(), p.band)))
            .map(|p| (p.q, p.band))
            .collect();
        // Eye-horizontal is world -Y with the eye and virtual centre in XZ.
        fn span(ys: impl Iterator<Item = f32>) -> f32 {
            let (lo, hi) = ys.fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), y| {
                (a.min(y), b.max(y))
            });
            (hi - lo).max(0.)
        }
        let widths = [
            span(world.iter().flatten().map(|p| p.y)),
            span(frames.iter().flat_map(|f| &f.pixels).map(|p| p.q.y)),
            span(
                frames
                    .iter()
                    .flat_map(|f| &f.pixels)
                    .filter(|p| p.visible)
                    .map(|p| p.q.y),
            ),
        ];
        Self {
            cfg,
            fps,
            rps,
            frames,
            cloud,
            target: world,
            widths,
        }
    }
    pub fn csv(&self) -> String {
        let mut out = String::from(
            "sample,hardware_frame,subphase,eye_mask,time_s,phase_deg,pair_0based,col,row,r,g,b,eye_depth_mm,x_mm,y_mm,z_mm,visible\n",
        );
        for (k, f) in self.frames.iter().enumerate() {
            for p in &f.pixels {
                let c = u32::from_str_radix(&COLORS[p.band][1..], 16).unwrap();
                writeln!(
                    out,
                    "{k},{},{},{},{:.9},{:.5},{},{},{},{},{},{},{:.5},{:.5},{:.5},{:.5},{}",
                    k / self.cfg.subdivisions,
                    k % self.cfg.subdivisions,
                    p.eyes,
                    k as f64 / (self.fps * self.cfg.subdivisions) as f64,
                    f.phase.to_degrees(),
                    f.pair,
                    p.col,
                    p.row,
                    c >> 16,
                    (c >> 8) & 255,
                    c & 255,
                    p.depth_mm,
                    p.q.x,
                    p.q.y,
                    p.q.z,
                    u8::from(p.visible)
                )
                .unwrap();
            }
        }
        out
    }
    pub fn pupils(c: &Config) -> [Config; 2] {
        // From the head looking towards +X, right is -Y.
        [1., -1.].map(|sign| Config {
            observer: c.observer
                + Vec3::Y * (sign * c.ipd * 0.5 * if c.reversed { -1. } else { 1. }),
            ..c.clone()
        })
    }
    pub fn eye_elevation(&self) -> f32 {
        let d = self.cfg.observer - optics::image_point(&self.cfg, Vec3::X, self.cfg.led_center);
        d.z.atan2(d.truncate().length()).to_degrees()
    }
    pub fn initial_frame(&self) -> usize {
        (0..=(self.frames.len() / (2 * self.cfg.pairs)))
            .max_by_key(|&k| self.frames[k].pixels.iter().filter(|p| p.visible).count())
            .unwrap_or(0)
    }
    /// Virtual screen center span along the physical LED normal.
    pub fn sweep_span(&self, visible_only: bool) -> f32 {
        let normal = optics::led(&self.cfg).normal;
        let mut lo = f32::INFINITY;
        let mut hi = f32::NEG_INFINITY;
        for f in &self.frames {
            if visible_only && f.ray.is_none() {
                continue;
            }
            let a = f.phase + TAU * f.pair as f32 / self.cfg.pairs as f32;
            let h = (optics::image_point(
                &self.cfg,
                Vec3::new(a.cos(), a.sin(), 0.),
                self.cfg.led_center,
            ) - self.cfg.led_center)
                .dot(normal);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        (hi - lo).max(0.)
    }
}

#[cfg(test)]
#[test]
fn single_layout_uses_one_reflection_and_an_oriented_virtual_screen() {
    let model = mesh::Mesh::read(mesh::DEMO.as_bytes(), false).unwrap();
    let s = Scan::with_layout(
        6,
        6000,
        25,
        &model,
        DEFAULT_GAP,
        DEFAULT_SIZE,
        64.,
        6,
        10.,
        2,
    );
    let f = &s.frames[s.initial_frame()];
    let mirrors = optics::mirrors(&s.cfg, f.phase);
    assert_eq!(mirrors.len(), s.cfg.pairs);
    let m = &mirrors[f.pair];
    let r = f.ray.as_ref().expect("visible single-reflection sample");
    assert!((r.virtual_point - m.reflect(r.source)).length() < optics::EPS);
    assert!((r.virtual_point - r.outer).dot(m.normal) < 0.);
    let incoming = (r.outer - r.source).normalize();
    let reflected = incoming - 2. * incoming.dot(m.normal) * m.normal;
    assert!(reflected.dot((r.eye - r.outer).normalize()) > 0.99999);
    let led = optics::led(&s.cfg);
    let image_edge = m.reflect(led.center + led.u) - m.reflect(led.center);
    assert!(image_edge.distance(led.u) > 0.1);
    assert!(s.cloud.iter().any(|(p, _)| p.y < -20.) && s.cloud.iter().any(|(p, _)| p.y > 20.));
}

#[cfg(test)]
#[test]
fn reversed_layout_reflects_from_lower_outer_to_upper_inner() {
    let model = mesh::Mesh::read(mesh::DEMO.as_bytes(), false).unwrap();
    let s = Scan::with_layout(
        6,
        6000,
        25,
        &model,
        DEFAULT_GAP,
        DEFAULT_SIZE,
        64.,
        6,
        10.,
        1,
    );
    let f = &s.frames[s.initial_frame()];
    let ray = f
        .ray
        .as_ref()
        .expect("reversed layout must form a visible image");
    let mirror = optics::mirrors(&s.cfg, f.phase);
    assert!(
        optics::led(&s.cfg)
            .corners()
            .iter()
            .all(|p| p.truncate().length() <= s.cfg.outer_radius - 10. + optics::EPS)
    );
    assert!(ray.outer.z < ray.inner.z && ray.inner.z < ray.eye.z);
    let shift = -2. * DEFAULT_GAP * mirror[2 * f.pair].normal;
    assert!((ray.virtual_point - ray.source - shift).length() < optics::EPS);
    assert!(s.cloud.iter().any(|(p, _)| p.y > 20.));
    assert!(s.cloud.iter().any(|(p, _)| p.y < -20.));
}

#[cfg(test)]
#[test]
fn minimum_led_gap_clears_rotating_mirror_corners() {
    let model = mesh::Mesh(Vec::new());
    for (pairs, gap) in [(4, 25.), (6, 10.)] {
        let scan = Scan::stereo(pairs, 6000, 25, &model, DEFAULT_GAP, DEFAULT_SIZE, 64., 1);
        let led = optics::led(&scan.cfg).corners();
        let min_x = led.iter().map(|p| p.x).fold(f32::INFINITY, f32::min);
        let max_z = led.iter().map(|p| p.z).fold(f32::NEG_INFINITY, f32::max);
        assert!((min_x - scan.cfg.inner_radius - gap).abs() < 0.001);
        // At half a sector the inner vertex reaches its maximum +X.
        let mirrors = optics::mirrors(&scan.cfg, std::f32::consts::PI / pairs as f32);
        let max_inner_x = mirrors
            .iter()
            .step_by(2)
            .flat_map(|m| m.corners())
            .map(|p| p.x)
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(min_x - max_inner_x >= 1.);
        assert!(scan.cfg.outer_z - scan.cfg.outer_height * 0.5 - max_z >= 1.);
    }
}

// The browser copies the UTF-8 result before the next call; no binding generator required.
#[cfg(test)]
#[test]
fn mirror_crop_comparison() {
    let demo = mesh::Mesh::read(include_bytes!("../examples/octahedron.obj"), false).unwrap();
    for pairs in [4, 6] {
        let historical = |gap| {
            Scan::compute(
                Config {
                    led_center: Vec3::new(170., 0., -160.),
                    ..Scan::stereo(pairs, 6000, 25, &demo, gap, 38., 0., 1).cfg
                },
                6000,
                25,
                &demo,
            )
        };
        let short = historical(DEFAULT_GAP);
        let screen = optics::led(&short.cfg);
        assert_eq!(screen.center, Vec3::new(170., 0., -160.));
        assert!(screen.normal.dot(Vec3::Y) > 0.99999 && screen.u.z > 0.70 && screen.v.z < -0.70);
        assert!(short.sweep_span(true) > 20.);
        assert!(short.frames[short.initial_frame()].ray.is_some());
        let previous = Scan::compute(
            Config {
                led_tilt_deg: 45.,
                led_yaw_deg: 0.,
                led_roll_deg: 0.,
                ..short.cfg.clone()
            },
            6000,
            25,
            &demo,
        );
        for s in [&previous, &short] {
            let mut depths = s
                .frames
                .iter()
                .flat_map(|f| &f.pixels)
                .filter(|p| p.visible)
                .map(|p| p.depth_mm);
            let d = depths.next().unwrap();
            let (lo, hi) = depths.fold((d, d), |(a, b), v| (a.min(v), b.max(v)));
            println!(
                "{pairs} 对 yaw={}：调度相位法向跨度 {:.3}；有可见样本相位跨度 {:.3}；表面眼距 {:.3}–{:.3}；起始帧 {}",
                s.cfg.led_yaw_deg,
                s.sweep_span(false),
                s.sweep_span(true),
                lo,
                hi,
                s.initial_frame()
            );
        }
        let tall = Scan::compute(
            Config {
                outer_z: 60.,
                outer_height: 160.,
                ..short.cfg.clone()
            },
            6000,
            25,
            &demo,
        );
        let mut counts = [0; 4];
        for (a, b) in short.frames.iter().zip(&tall.frames) {
            assert_eq!(a.pixels.len(), b.pixels.len());
            for (cut, full) in a.pixels.iter().zip(&b.pixels) {
                assert_eq!((cut.row, cut.col), (full.row, full.col));
                counts[2 * usize::from(full.visible) + usize::from(cut.visible)] += 1;
            }
        }
        println!("{pairs} 对：均不可见/裁后新增/裁后损失/均可见 = {counts:?}");
        assert!(counts[3] > 0);
        assert_eq!(counts[2], 0, "裁短的外镜不能丢失基准样件原有的可见光路");
        for gap in [30., 46.237, DEFAULT_GAP, 90.] {
            let cut = historical(gap);
            let full = Scan::compute(
                Config {
                    inner_z: -75.,
                    inner_height: 150.,
                    ..cut.cfg.clone()
                },
                6000,
                25,
                &demo,
            );
            let rays = |s: &Scan| {
                s.frames
                    .iter()
                    .enumerate()
                    .flat_map(|(k, f)| {
                        f.pixels
                            .iter()
                            .filter(|p| p.visible)
                            .map(move |p| (k, p.col, p.row))
                    })
                    .collect::<std::collections::BTreeSet<_>>()
            };
            let (before, after) = (rays(&full), rays(&cut));
            println!(
                "{pairs} 对 间距 {gap} 内镜裁前/后 {}/{}，损失 {}",
                before.len(),
                after.len(),
                before.difference(&after).count()
            );
            assert_eq!(before.difference(&after).count(), 0);
        }
    }
}

#[cfg(target_arch = "wasm32")]
mod web {
    use super::*;
    use std::cell::RefCell;
    thread_local! {
        static STATE: RefCell<Option<Scan>> = const { RefCell::new(None) };
        static TEXT: RefCell<String> = const { RefCell::new(String::new()) };
        static BYTES:RefCell<Vec<u8>>=const {RefCell::new(Vec::new())};
        static MODEL:RefCell<Option<mesh::Mesh>>=const {RefCell::new(None)};
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn initial_frame() -> u32 {
        STATE.with(|s| s.borrow().as_ref().unwrap().initial_frame() as u32)
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn eye_elevation() -> f32 {
        STATE.with(|s| s.borrow().as_ref().unwrap().eye_elevation())
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn led_gap_min(pairs: u32) -> f32 {
        Scan::min_led_gap(pairs as usize)
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn led_gap_max() -> f32 {
        Scan::MAX_LED_GAP
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn configure(
        p: u32,
        f: u32,
        r: u32,
        gap: f32,
        size: f32,
        ipd: f32,
        sub: u32,
        led_gap: f32,
        reversed: u32,
    ) -> u32 {
        let s = MODEL.with(|m| match &*m.borrow() {
            Some(m) => Scan::with_layout(
                p as usize,
                f as usize,
                r as usize,
                m,
                gap,
                size,
                ipd,
                sub as usize,
                led_gap,
                reversed,
            ),
            None => Scan::with_layout(
                p as usize,
                f as usize,
                r as usize,
                &mesh::Mesh::read(mesh::DEMO.as_bytes(), false).unwrap(),
                gap,
                size,
                ipd,
                sub as usize,
                led_gap,
                reversed,
            ),
        });
        let n = s.frames.len();
        STATE.with(|v| *v.borrow_mut() = Some(s));
        n as u32
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn input_space(n: usize) -> *mut u8 {
        if n > mesh::MAX_BYTES {
            return std::ptr::null_mut();
        }
        BYTES.with(|b| {
            let mut b = b.borrow_mut();
            b.resize(n, 0);
            b.as_mut_ptr()
        })
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn load_mesh(format: u32) -> *const u8 {
        let result = if format == 2 {
            Ok(None)
        } else {
            BYTES.with(|b| mesh::Mesh::read(&b.borrow(), format == 1).map(Some))
        };
        match result {
            Ok(m) => {
                MODEL.with(|v| *v.borrow_mut() = m);
                std::ptr::null()
            }
            Err(e) => TEXT.with(|t| {
                *t.borrow_mut() = format!("{e:#}");
                t.borrow().as_ptr()
            }),
        }
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn render(
        k: u32,
        angle: f32,
        elev: f32,
        zoom: f32,
        pan_x: f32,
        pan_y: f32,
        trail: u32,
        kind: u32,
        envelope: u32,
    ) -> *const u8 {
        STATE.with(|v| {
            let scan = v.borrow();
            let s = scan.as_ref().unwrap();
            let result = if kind == 1 {
                s.csv()
            } else {
                scene(
                    s,
                    k as usize,
                    angle,
                    elev,
                    zoom,
                    pan_x,
                    pan_y,
                    trail != 0,
                    envelope != 0,
                )
            };
            TEXT.with(|t| {
                *t.borrow_mut() = result;
                t.borrow().as_ptr()
            })
        })
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn text_len() -> usize {
        TEXT.with(|t| t.borrow().len())
    }
}
