use anyhow::{Result, ensure};
use glam::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Config {
    pub reversed: bool,
    pub single: bool,
    pub pairs: usize,
    /// Distance from rotation axis to each inner plane (apothem), in mm.
    pub inner_radius: f32,
    pub outer_radius: f32,
    pub inner_z: f32,
    pub inner_height: f32,
    pub outer_z: f32,
    pub outer_height: f32,
    pub led_center: Vec3,
    pub led_width: f32,
    pub led_height: f32,
    pub led_tilt_deg: f32,
    pub led_yaw_deg: f32,
    /// Final rotation about world X, using the negative right-hand direction.
    /// Missing in older JSON files means no extra rotation, preserving their geometry.
    #[serde(default)]
    pub led_roll_deg: f32,
    pub led_pixels: usize,
    pub observer: Vec3,
    /// Midpoint is observer; horizontal distance between pupils, mm.
    pub ipd: f32,
    /// Independent geometric phase evaluations per hardware frame interval.
    pub subdivisions: usize,
    pub target_center: Vec3,
    pub target_size: f32,
    pub surface_samples: usize,
    pub phase_steps: usize,
    pub slice_thickness: f32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            reversed: false,
            single: false,
            pairs: 6,
            inner_radius: 56.263,
            outer_radius: 102.5,
            inner_z: -75.0,
            inner_height: 150.0,
            outer_z: 60.0,
            outer_height: 160.0,
            led_center: Vec3::new(170.0, 0.0, -160.0),
            led_width: 90.0,
            led_height: 90.0,
            led_tilt_deg: 0.0,
            led_yaw_deg: 45.0,
            led_roll_deg: 90.0,
            led_pixels: 200,
            observer: Vec3::new(-260.0, 0.0, 400.0),
            ipd: 64.,
            subdivisions: 6,
            target_center: Vec3::new(250.0, 0.0, -140.0),
            target_size: 60.0,
            surface_samples: 4000,
            phase_steps: 180,
            slice_thickness: 2.0,
        }
    }
}

impl Config {
    /// Side of a closed regular polygon, given its apothem.
    pub fn mirror_width(&self, radius: f32) -> f32 {
        2.0 * radius * (std::f32::consts::PI / self.pairs as f32).tan()
    }

    /// CAD mirror planes; LED/observer remain exploratory assumptions.
    pub fn cad(pairs: usize) -> Self {
        Self {
            pairs,
            inner_radius: 56.263,
            outer_radius: if pairs == 4 { 112.526 } else { 102.5 },
            inner_z: -77.0,
            inner_height: 240.0,
            outer_z: -77.0,
            outer_height: 240.0,
            ..Self::default()
        }
    }

    pub fn validate(&self) -> Result<()> {
        ensure!((3..=24).contains(&self.pairs), "镜对数必须为 3..24");
        for (name, x) in [
            ("inner_radius", self.inner_radius),
            ("outer_radius", self.outer_radius),
            ("inner_height", self.inner_height),
            ("outer_height", self.outer_height),
            ("led_width", self.led_width),
            ("led_height", self.led_height),
            ("target_size", self.target_size),
            ("slice_thickness", self.slice_thickness),
        ] {
            ensure!(
                x.is_finite() && x > 0.0 && x <= 10000.0,
                "{name} 必须为 (0,10000] 内有限值"
            );
        }
        ensure!(
            self.outer_radius > self.inner_radius,
            "外镜平面半径必须大于内镜"
        );
        for p in [self.led_center, self.observer, self.target_center] {
            ensure!(p.is_finite() && p.abs().max_element() <= 1.0e6, "坐标无效");
        }
        for x in [
            self.inner_z,
            self.outer_z,
            self.led_tilt_deg,
            self.led_yaw_deg,
            self.led_roll_deg,
        ] {
            ensure!(x.is_finite() && x.abs() <= 1.0e6, "高度或角度无效");
        }
        ensure!(
            (2..=4096).contains(&self.led_pixels),
            "LED 分辨率范围为 2..4096"
        );
        ensure!(
            (1..=200000).contains(&self.surface_samples),
            "表面采样数范围为 1..200000"
        );
        ensure!(
            (1..=10000).contains(&self.phase_steps),
            "相位数范围为 1..10000"
        );
        Ok(())
    }
}
