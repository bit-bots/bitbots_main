//! Occupancy maps of the field features (lines, goals) used to rate particles.

use std::path::Path;

use anyhow::{Context as _, Result};
use bitbots_core::{
    Time,
    msgs::foxglove::{self, packed_element_field::NumericType},
};

use crate::model::{Polar, polar_to_cartesian};

/// Resolution of the map images (m per pixel)
pub const RESOLUTION: f64 = 0.01;

pub struct Map {
    width: usize,
    height: usize,
    /// Grayscale pixels, row major
    pixels: Vec<u8>,
    out_of_map_value: f64,
}

impl Map {
    /// Loads `<fields dir>/<field name>/<file>` (e.g. `lines.png`)
    pub fn load(fields_dir: &Path, field_name: &str, file: &str, out_of_map_value: f64) -> Result<Self> {
        let path = fields_dir.join(field_name).join(file);
        let image = image::open(&path).with_context(|| format!("No image data '{}'", path.display()))?.into_luma8();
        Ok(Self {
            width: image.width() as usize,
            height: image.height() as usize,
            pixels: image.into_raw(),
            out_of_map_value,
        })
    }

    /// Occupancy (0..1, higher is better) at a position in the map frame
    #[inline]
    pub fn occupancy(&self, x: f64, y: f64) -> f64 {
        let px = (x * 100.0 + self.width as f64 / 2.0).round();
        let py = (y * 100.0 + self.height as f64 / 2.0).round();
        let mut occupancy = self.out_of_map_value;
        if px >= 0.0 && py >= 0.0 && (px as usize) < self.width && (py as usize) < self.height {
            occupancy = 100.0 - f64::from(self.pixels[py as usize * self.width + px as usize]);
        }
        occupancy / 100.0
    }

    /// Position of an observation (relative polar coordinates) in the map frame for a robot pose
    #[inline]
    pub fn observation_in_map(x: f64, y: f64, theta: f64, observation: Polar) -> (f64, f64) {
        let (dx, dy) = polar_to_cartesian(observation.0 + theta, observation.1);
        (x + dx, y + dy)
    }

    /// Rating of one observation for a robot pose
    #[inline]
    pub fn rating(&self, x: f64, y: f64, theta: f64, observation: Polar) -> f64 {
        let (mx, my) = Self::observation_in_map(x, y, theta, observation);
        self.occupancy(mx, my)
    }

    /// The map as Foxglove grid (occupancy like the former `OccupancyGrid`: 100 - pixel value)
    pub fn grid_msg(&self, frame_id: &str, stamp: Time) -> foxglove::Grid {
        let data: Vec<u8> = self.pixels.iter().map(|&p| (100i16 - i16::from(p)) as i8 as u8).collect();
        foxglove::Grid {
            timestamp: Some(stamp.to_timestamp()),
            frame_id: frame_id.to_string(),
            pose: Some(foxglove::Pose {
                position: Some(foxglove::Vector3 {
                    x: -(self.width as f64) / 2.0 * RESOLUTION,
                    y: -(self.height as f64) / 2.0 * RESOLUTION,
                    z: 0.0,
                }),
                orientation: Some(foxglove::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 }),
            }),
            column_count: self.width as u32,
            cell_size: Some(foxglove::Vector2 { x: RESOLUTION, y: RESOLUTION }),
            row_stride: self.width as u32,
            cell_stride: 1,
            fields: vec![foxglove::PackedElementField {
                name: "occupancy".into(),
                offset: 0,
                r#type: NumericType::Int8 as i32,
            }],
            data: data.into(),
        }
    }
}
