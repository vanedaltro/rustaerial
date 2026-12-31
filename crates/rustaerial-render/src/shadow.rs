//! Where the shadow map looks.

use rustaerial_math::{Mat3, Vec3};
use rustaerial_model::scene::LightKind;

use crate::camera::attitude_towards;
use crate::lights::Lamp;

/// Pixels along each side of the shadow map of a single picture.
pub(crate) const SHADOW_SIZE: u32 = 2048;

/// The widest view of a light, as half its angle. A flat map sees less than half of
/// everything.
const WIDEST: f64 = 1.3;

/// The view of the light, as numbers for the shader.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ShadowView {
    /// Turns a point relative to the camera into the clip space of the shadow map, by rows.
    pub clip_from_relative: [[f64; 4]; 4],
    /// The width of its pixel in metres; for a light with a place, at a distance of 1 m.
    pub pixel: f64,
}

impl ShadowView {
    /// The shadow of everything in a sphere, in a map with so many `pixels` along each side.
    /// The rest is taken as lit.
    pub fn new(
        lamp: &Lamp,
        eye: Vec3<f64>,
        (center, radius): (Vec3<f64>, f64),
        pixels: u32,
    ) -> Self {
        if lamp.kind == LightKind::Directional {
            let axes = towards(lamp.direction);
            // From far enough before the sphere to catch what is between it and the sun.
            let back = 4.0 * radius;
            let [x, y, z] = axes.map(|axis| {
                let scale = 1.0 / radius;
                [axis.x * scale, axis.y * scale, axis.z * scale, axis.dot(eye - center) * scale]
            });
            // Depth is 0 there and 1 at the far end of the sphere.
            let deep = z.map(|number| -number * radius / (back + radius));
            let deep = [deep[0], deep[1], deep[2], deep[3] + back / (back + radius)];
            return Self {
                clip_from_relative: [x, y, deep, [0.0, 0.0, 0.0, 1.0]],
                pixel: 2.0 * radius / f64::from(pixels),
            };
        }
        let offset = center - lamp.position;
        let distance = offset.norm();
        // The map has the most detail if it only sees the sphere. From inside of it, the
        // light has to look where it shines to.
        let (direction, half_angle) = if distance > radius * 1.05 {
            (offset, (radius / distance).asin().min(WIDEST))
        } else {
            (
                lamp.direction,
                if lamp.kind == LightKind::Spot { lamp.cutoff.clamp(0.01, WIDEST) } else { WIDEST },
            )
        };
        let axes = towards(direction);
        let scale = 1.0 / half_angle.tan();
        let far = distance + radius;
        let near = far * 1e-3;
        let moved = eye - lamp.position;
        let [x, y, z] = axes.map(|axis| [axis.x, axis.y, axis.z, axis.dot(moved)]);
        let deep = z.map(|number| -number * far / (far - near));
        Self {
            clip_from_relative: [
                x.map(|number| number * scale),
                y.map(|number| number * scale),
                [deep[0], deep[1], deep[2], deep[3] - near * far / (far - near)],
                z.map(|number| -number),
            ],
            pixel: 2.0 * half_angle.tan() / f64::from(pixels),
        }
    }
}

/// The axes of a camera that looks into this direction.
fn towards(direction: Vec3<f64>) -> [Vec3<f64>; 3] {
    let Mat3 { x, y, z } = attitude_towards(Vec3::ZERO, direction).to_matrix().transpose();
    [x, y, z]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Where the shadow map has a point: across, up and deep.
    fn seen(view: &ShadowView, point: Vec3<f64>) -> [f64; 3] {
        let [x, y, z, w] = view
            .clip_from_relative
            .map(|row| row[0] * point.x + row[1] * point.y + row[2] * point.z + row[3]);
        [x / w, y / w, z / w]
    }

    #[test]
    fn the_map_sees_all_of_the_sphere() {
        let eye = Vec3::new(3.0, -2.0, 1.0);
        let center = Vec3::new(10.0, 5.0, 2.0);
        for kind in [LightKind::Directional, LightKind::Spot, LightKind::Point] {
            let direction = Vec3::new(0.6, 0.0, -0.8);
            let lamp = Lamp { position: Vec3::new(8.0, 5.0, 9.0), direction, kind, ..Lamp::sun() };
            let view = ShadowView::new(&lamp, eye, (center, 1.5), 512);
            let middle = seen(&view, center - eye);
            assert!(middle[0].abs() < 1e-12 && middle[1].abs() < 1e-12, "{kind:?}: {middle:?}");
            for axis in 0..3 {
                for side in [-1.5, 1.5] {
                    let mut offset = [0.0; 3];
                    offset[axis] = side;
                    let point = center + Vec3::from_array(offset) - eye;
                    let [x, y, deep] = seen(&view, point);
                    assert!(x.abs() < 1.0 + 1e-9 && y.abs() < 1.0 + 1e-9, "{kind:?}");
                    assert!((0.0..=1.0 + 1e-9).contains(&deep), "{kind:?}: {deep}");
                }
            }
            // What is nearer to the light has less depth.
            let towards_light = match kind {
                LightKind::Directional => direction * -1.0,
                _ => (lamp.position - center) * (1.0 / (lamp.position - center).norm()),
            };
            let nearer = seen(&view, center + towards_light - eye);
            assert!(nearer[2] < middle[2], "{kind:?}");
        }
    }
}
