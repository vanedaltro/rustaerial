//! Convex hulls of points, and with few corners.

use rustaerial_model::convex_hull;

use super::measure::nearest;
use super::{Triangle, Vector};
use crate::Surface;

/// The most corners of a hull. The time for a contact grows with their number.
const CORNERS: usize = 64;

/// The hull of the corners of some triangles, or `None` if they are flat.
pub(super) fn hull_of<'t>(triangles: impl Iterator<Item = &'t Triangle>) -> Option<Surface> {
    let mut points: Vec<[f32; 3]> =
        triangles.flatten().map(|point| point.cast::<f32>().to_array()).collect();
    // As they will stand in the file, and all as exact as the largest number in it. The search
    // for the hull is only exact for such points. Corners on an axis are mostly some 1e-18 beside
    // it, and with these a hull left out some of its points.
    let largest = points.iter().flatten().fold(0.0_f32, |most, side| most.max(side.abs()));
    let step = largest.next_up() - largest;
    // Adding zero makes -0 the same as 0.
    let even = |side: &mut f32| *side = (*side / step).round() * step + 0.0;
    points.iter_mut().flatten().for_each(even);
    points.sort_unstable_by_key(|point| point.map(f32::to_bits));
    points.dedup();
    let point = |own: [f32; 3]| Vector::from_array(own.map(f64::from));
    hull(&points.into_iter().map(point).collect::<Vec<_>>())
}

/// The hull with only the points that are its corners.
pub(super) fn hull(points: &[Vector]) -> Option<Surface> {
    let mut triangles = convex_hull(points).ok()?;
    let mut places = vec![u32::MAX; points.len()];
    let mut corners = Vec::new();
    for corner in triangles.iter_mut().flatten() {
        let place = &mut places[*corner as usize];
        if *place == u32::MAX {
            *place = u32::try_from(corners.len()).unwrap_or(u32::MAX);
            corners.push(points[*corner as usize]);
        }
        *corner = *place;
    }
    // Those with their corners on one line only close the surface, and have no direction.
    triangles.retain(|triangle| {
        let [a, b, c] = triangle.map(|corner| corners[corner as usize]);
        (b - a).cross(c - a) != Vector::ZERO
    });
    let hull = Surface { points: corners, triangles };
    // Rounding makes a hull of what is flat, and MuJoCo refuses one without a volume.
    let [low, high] = hull.bounds(&rustaerial_math::Frame::IDENTITY);
    let size = (high - low).norm();
    (volume(&hull) > 1e-7 * size * size * size).then_some(hull)
}

pub(super) fn faces(surface: &Surface) -> Vec<Triangle> {
    let point = |corner: u32| surface.points.get(corner as usize).copied();
    let faces = surface.triangles.iter();
    faces.filter_map(|[a, b, c]| Some([point(*a)?, point(*b)?, point(*c)?])).collect()
}

pub(super) fn volume(surface: &Surface) -> f64 {
    let Some(from) = surface.points.first() else { return 0.0 };
    let six = |[a, b, c]: &Triangle| (*a - *from).dot((*b - *from).cross(*c - *from));
    faces(surface).iter().map(six).sum::<f64>() / 6.0
}

/// How far the points of a convex shape stick out of another one. No point between them
/// can stick out more, so this is exact.
pub(super) fn sticking_out(points: &[Vector], shape: &Surface) -> f64 {
    let faces = faces(shape);
    let height = |point: &Vector| {
        let is_outside = |[a, b, c]: &Triangle| (*b - *a).cross(*c - *a).dot(*point - *a) > 0.0;
        if !faces.iter().any(is_outside) {
            return 0.0;
        }
        let gaps = faces.iter().map(|face| (*point - nearest(*point, face)).norm());
        gaps.fold(f64::INFINITY, f64::min)
    };
    points.iter().map(height).fold(0.0, f64::max)
}

/// A hull with few corners, which are some of those that it has, and how far the others
/// stick out of it.
pub(super) fn simplified(whole: Surface) -> (Surface, f64) {
    if whole.points.len() <= CORNERS {
        return (whole, 0.0);
    }
    // The farthest corners along the axes and between them.
    let mut chosen = Vec::new();
    for index in 0..27_i32 {
        let side = |place: i32| f64::from(index / place % 3 - 1);
        let along = Vector::new(side(1), side(3), side(9));
        let height = |index: &usize| whole.points[*index].dot(along);
        let farthest = (0..whole.points.len()).max_by(|a, b| height(a).total_cmp(&height(b)));
        chosen.extend(farthest.filter(|index| !chosen.contains(index)));
    }
    let of = |chosen: &[usize]| {
        hull(&chosen.iter().map(|index| whole.points[*index]).collect::<Vec<_>>())
    };
    let Some(mut best) = of(&chosen) else { return (whole, 0.0) };
    // Then again and again the farthest one outside of each triangle.
    while chosen.len() < CORNERS {
        let mut outside: Vec<(f64, usize)> = Vec::new();
        for [a, b, c] in faces(&best) {
            let normal = (b - a).cross(c - a);
            let normal = normal * (1.0 / normal.norm());
            let height = |index: usize| normal.dot(whole.points[index] - a);
            let heights = (0..whole.points.len()).map(|index| (height(index), index));
            outside.extend(heights.max_by(|a, b| a.0.total_cmp(&b.0)));
        }
        outside.sort_by(|a, b| b.0.total_cmp(&a.0));
        let before = chosen.len();
        // Few at once, because each changes what is outside.
        let mut left = (CORNERS - before).min(8);
        for (height, index) in outside {
            if left > 0 && height > 0.0 && !chosen.contains(&index) {
                chosen.push(index);
                left -= 1;
            }
        }
        let Some(next) = of(&chosen).filter(|_| chosen.len() > before) else { break };
        best = next;
    }
    let error = sticking_out(&whole.points, &best);
    (best, error)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points of a piece of a tube. Two of them are 1e-17 beside an axis, and without a common
    /// step for all numbers the hull went straight past others.
    #[test]
    fn a_hull_has_all_its_points_inside() {
        let points: [[f32; 3]; 45] = [
            [0.0026330187, -0.044827424, 0.044827424],
            [0.003249256, -0.049787033, 0.049787033],
            [0.0041922187, -0.044725228, 0.0],
            [0.0041922187, -0.044725228, 0.031843062],
            [0.0041922187, -0.044725228, 0.044725228],
            [0.0049389596, -0.045471966, 0.0],
            [0.0058736787, -0.04461502, 0.0],
            [0.0058736787, -0.04461502, 0.04461502],
            [0.0058736787, -0.04461502, 0.1],
            [0.0061453185, -0.046678327, 0.0],
            [0.0065263095, -0.049572244, 0.049572244],
            [0.0065263095, -0.049572244, 0.1],
            [0.00715151, -0.04768452, 0.0],
            [0.0084201405, -0.044108495, 0.044108495],
            [0.008785115, -0.046878915, 0.0],
            [0.009666129, -0.048947696, 0.048947696],
            [0.0116468575, -0.04346666, 0.0],
            [0.0116468575, -0.04346666, 0.04346666],
            [0.0116468575, -0.04346666, 0.1],
            [0.012120443, -0.04523411, 0.0],
            [0.012940953, -0.04829629, 0.04829629],
            [0.012940953, -0.04829629, 0.1],
            [0.014024654, -0.04265951, 0.04265951],
            [0.015037486, -0.043795586, 0.0],
            [0.01587046, -0.04730186, 0.04730186],
            [0.016779093, -0.04226824, 0.0],
            [0.017220754, -0.04157458, 0.0],
            [0.017220754, -0.04157458, 0.04157458],
            [0.017220754, -0.04157458, 0.1],
            [0.01731383, -0.041799285, 0.0],
            [0.01767767, -0.041349255, 0.041349255],
            [0.01767767, -0.041349255, 0.046631258],
            [0.01767767, -0.041349255, 0.1],
            [0.01767767, -0.04267767, 0.1],
            [0.01767767, -0.046688393, 0.046688393],
            [0.01767767, -0.046688393, 0.07648231],
            [0.01767767, -0.046688393, 0.1],
            [0.018018845, -0.041181006, 0.0],
            [0.018018845, -0.041181006, 0.005891474],
            [0.018018845, -0.041181006, 0.015117529],
            [0.018018845, -0.041181006, 0.041181006],
            [-8.266366e-18, -0.045, 0.045],
            [-8.266366e-18, -0.045, 0.1],
            [-9.184851e-18, -0.05, 0.05],
            [-9.184851e-18, -0.05, 0.1],
        ];
        let points = points.map(|own| Vector::from_array(own.map(f64::from)));
        let triangles: Vec<Triangle> =
            points.windows(3).map(|own| [own[0], own[1], own[2]]).collect();
        let hull = hull_of(triangles.iter()).expect("it is not flat");
        let away = sticking_out(&points, &hull);
        assert!(away < 1e-8, "{away}");
    }
}
