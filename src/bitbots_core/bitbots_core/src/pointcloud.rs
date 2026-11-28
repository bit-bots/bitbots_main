//! Helpers for `foxglove.PointCloud` (the replacement of `sensor_msgs/PointCloud2`).

use bitbots_msgs::foxglove::{self, packed_element_field::NumericType};

use crate::Time;

fn read(data: &[u8], offset: usize, ty: i32) -> Option<f64> {
    let bytes = |n: usize| data.get(offset..offset + n);
    Some(match NumericType::try_from(ty).ok()? {
        NumericType::Float32 => f64::from(f32::from_le_bytes(bytes(4)?.try_into().ok()?)),
        NumericType::Float64 => f64::from_le_bytes(bytes(8)?.try_into().ok()?),
        NumericType::Int8 => f64::from(*bytes(1)?.first()? as i8),
        NumericType::Uint8 => f64::from(*bytes(1)?.first()?),
        NumericType::Int16 => f64::from(i16::from_le_bytes(bytes(2)?.try_into().ok()?)),
        NumericType::Uint16 => f64::from(u16::from_le_bytes(bytes(2)?.try_into().ok()?)),
        NumericType::Int32 => f64::from(i32::from_le_bytes(bytes(4)?.try_into().ok()?)),
        NumericType::Uint32 => f64::from(u32::from_le_bytes(bytes(4)?.try_into().ok()?)),
        NumericType::Float16 | NumericType::Unknown => return None,
    })
}

/// Iterates the values of the named fields (e.g. `["x", "y"]`) of all points
pub fn fields<'a, const N: usize>(
    cloud: &'a foxglove::PointCloud,
    names: [&str; N],
) -> impl Iterator<Item = [f64; N]> + 'a {
    let layout: Option<Vec<(usize, i32)>> = names
        .iter()
        .map(|n| cloud.fields.iter().find(|f| f.name == *n).map(|f| (f.offset as usize, f.r#type)))
        .collect();
    let stride = cloud.point_stride as usize;
    let count = cloud.data.len().checked_div(stride).unwrap_or(0);
    (0..if layout.is_some() { count } else { 0 }).filter_map(move |i| {
        let layout = layout.as_ref()?;
        let base = i * stride;
        let mut out = [0.0; N];
        for (o, (offset, ty)) in out.iter_mut().zip(layout) {
            *o = read(&cloud.data, base + offset, *ty)?;
        }
        Some(out)
    })
}

/// Builds a point cloud with float32 fields (e.g. `["x", "y", "z", "red", "green", "blue", "alpha"]`)
pub fn from_points<const N: usize>(
    frame_id: &str,
    stamp: Time,
    names: [&str; N],
    points: impl IntoIterator<Item = [f32; N]>,
) -> foxglove::PointCloud {
    let mut data = Vec::new();
    for p in points {
        for v in p {
            data.extend_from_slice(&v.to_le_bytes());
        }
    }
    foxglove::PointCloud {
        timestamp: Some(stamp.to_timestamp()),
        frame_id: frame_id.to_string(),
        pose: Some(foxglove::Pose {
            position: Some(foxglove::Vector3::default()),
            orientation: Some(foxglove::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 }),
        }),
        point_stride: (N * 4) as u32,
        fields: names
            .iter()
            .enumerate()
            .map(|(i, n)| foxglove::PackedElementField {
                name: (*n).to_string(),
                offset: (i * 4) as u32,
                r#type: NumericType::Float32 as i32,
            })
            .collect(),
        data: data.into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let cloud = from_points("base", Time::ZERO, ["x", "y", "z"], [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
        let xy: Vec<[f64; 2]> = fields(&cloud, ["x", "y"]).collect();
        assert_eq!(xy, vec![[1.0, 2.0], [4.0, 5.0]]);
        assert_eq!(fields(&cloud, ["q"]).count(), 0);
    }
}
