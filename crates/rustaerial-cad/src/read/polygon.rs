//! Cuts polygons into triangles.
//!
//! `rustaerial-format` does this too, but exactly as MuJoCo does, with its choices and with
//! 32 bits. Here every corner of the polygon must stay, or neighbours would not meet.

use rustaerial_math::Vec3;

/// How many corners are compared in all polygons of a file. This takes some seconds.
const STEPS: usize = 500_000_000;

#[derive(Default)]
pub(super) struct Cutter {
    steps: usize,
}

impl Cutter {
    /// Whether some polygons were cut without a look at their corners.
    pub fn is_exhausted(&self) -> bool {
        self.steps > STEPS
    }

    /// Adds the triangles of a flat polygon with at least three corners. They always have
    /// the same area together, with its sign, also if the polygon is not convex or even
    /// crosses itself.
    pub fn cut(&mut self, points: &[Vec3<f64>], polygon: &[u32], to: &mut Vec<[u32; 3]>) {
        let place = |corner: u32| points[corner as usize];
        let mut rest = polygon.to_vec();
        // The sum of the turns, which points out of the polygon.
        let origin = place(rest[0]);
        let pairs = rest.iter().zip(rest.iter().cycle().skip(1));
        let normal = pairs
            .fold(Vec3::ZERO, |sum, (a, b)| sum + (place(*a) - origin).cross(place(*b) - origin));
        let turn =
            |a: u32, b: u32, c: u32| (place(b) - place(a)).cross(place(c) - place(b)).dot(normal);
        let mut at = 0;
        let mut tries = 0;
        while rest.len() > 3 && tries < rest.len() && self.steps <= STEPS {
            let count = rest.len();
            let [a, b, c] = [0, 1, 2].map(|k| rest[(at + k) % count]);
            self.steps += count;
            let is_inside = |corner: &u32| {
                ![a, b, c].contains(corner)
                    && turn(a, b, *corner) >= 0.0
                    && turn(b, c, *corner) >= 0.0
                    && turn(c, a, *corner) >= 0.0
            };
            if turn(a, b, c) > 0.0 && !rest.iter().any(is_inside) {
                to.push([a, b, c]);
                rest.remove((at + 1) % count);
                tries = 0;
                // Goes on behind it, so that not all triangles share one corner.
                at = (at + 1) % (count - 1);
            } else {
                tries += 1;
                at = (at + 1) % count;
            }
        }
        // The last triangle, or what has no ear, such as a line or a crossing.
        to.extend(rest[1..].windows(2).map(|pair| [rest[0], pair[0], pair[1]]));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cut(corners: &[[f64; 2]]) -> (Vec<[u32; 3]>, Vec<f64>) {
        let points: Vec<Vec3<f64>> = corners.iter().map(|[x, y]| Vec3::new(*x, *y, 2.0)).collect();
        let polygon: Vec<u32> = (0..).take(corners.len()).collect();
        let mut found = Vec::new();
        Cutter::default().cut(&points, &polygon, &mut found);
        let area = |own: &[u32; 3]| {
            let [a, b, c] = own.map(|corner| points[corner as usize]);
            (b - a).cross(c - a).z / 2.0
        };
        let areas = found.iter().map(area).collect();
        (found, areas)
    }

    #[test]
    fn hollow_polygons_are_cut_inside() {
        // An L with an area of 3, from each of its corners.
        let mut corner =
            vec![[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [1.0, 1.0], [1.0, 2.0], [0.0, 2.0]];
        for _ in 0..corner.len() {
            let (found, areas) = cut(&corner);
            assert_eq!(found.len(), 4);
            assert!(areas.iter().all(|area| *area > 0.0), "{areas:?}");
            assert!((areas.iter().sum::<f64>() - 3.0).abs() < 1e-12);
            corner.rotate_left(1);
        }
    }

    #[test]
    fn corners_on_edges_stay() {
        let (found, areas) = cut(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]);
        assert!(found.iter().flatten().any(|corner| *corner == 1));
        assert!((areas.iter().sum::<f64>() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn strange_polygons_end() {
        // All corners at one place, on a line, and a crossing without an area.
        assert_eq!(cut(&[[1.0, 1.0]; 5]).0.len(), 3);
        assert_eq!(cut(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]]).0.len(), 2);
        assert_eq!(cut(&[[0.0, 0.0], [1.0, 1.0], [1.0, 0.0], [0.0, 1.0]]).0.len(), 2);
        assert_eq!(cut(&[[f64::NAN, 0.0], [1.0, 1.0], [1.0, 0.0], [0.0, 1.0]]).0.len(), 2);
    }
}
