use rustaerial_math::{Frame, Vec3};

/// Triangles in m. Their corners go against the clock as seen from outside.
///
/// Those of a STEP file are closed. Those of other files can have holes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Surface {
    /// The corners, each once.
    pub points: Vec<Vec3<f64>>,
    /// The numbers of the corners of each triangle.
    pub triangles: Vec<[u32; 3]>,
}

impl Surface {
    /// The lowest and the highest corner of the box around it, as seen from around
    /// `frame`. Without points the lowest is infinite.
    #[must_use]
    pub fn bounds(&self, frame: &Frame<f64>) -> [Vec3<f64>; 2] {
        let mut bounds = [Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)];
        for point in &self.points {
            let point = frame.point_to_parent(*point);
            bounds = around(bounds, [point, point]);
        }
        bounds
    }
}

/// The box around two boxes.
pub(crate) fn around([a, b]: [Vec3<f64>; 2], [c, d]: [Vec3<f64>; 2]) -> [Vec3<f64>; 2] {
    [
        Vec3::new(a.x.min(c.x), a.y.min(c.y), a.z.min(c.z)),
        Vec3::new(b.x.max(d.x), b.y.max(d.y), b.z.max(d.z)),
    ]
}
