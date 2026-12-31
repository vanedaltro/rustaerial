//! What stands beside what: gaps in a surface, and repairs that change no shape.

use rustaerial_math::Vec3;

use crate::Surface;

/// How many pairs of edges and corners are looked at to find corners on edges. A file with
/// more is left as it is, and then has gaps.
const PAIRS: usize = 100_000_000;

/// One side of a triangle.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Edge {
    low: u32,
    high: u32,
    triangle: u32,
    /// Whether the triangle has the higher corner first.
    is_back: bool,
}

impl Edge {
    fn is_beside(&self, other: &Self) -> bool {
        self.low == other.low && self.high == other.high
    }
}

/// All edges, those between the same corners behind each other.
fn sorted(triangles: &[[u32; 3]]) -> Vec<Edge> {
    let mut edges = Vec::with_capacity(3 * triangles.len());
    for (triangle, [a, b, c]) in (0..).zip(triangles) {
        for (from, to) in [(*a, *b), (*b, *c), (*c, *a)] {
            edges.push(Edge {
                low: from.min(to),
                high: from.max(to),
                triangle,
                is_back: from > to,
            });
        }
    }
    edges.sort_unstable();
    edges
}

/// Where a surface is not closed.
pub(super) struct Gap {
    /// How many edges are not used once in each direction.
    pub count: usize,
    /// One of them.
    pub edge: [u32; 2],
    /// Whether all of them have triangles on both sides, which face different ways.
    is_twisted: bool,
}

impl Gap {
    pub fn what(&self) -> &'static str {
        if self.is_twisted {
            "between triangles that face different ways and cannot all be turned to fit"
        } else {
            "with a triangle on one side only"
        }
    }
}

pub(super) fn gap(triangles: &[[u32; 3]]) -> Option<Gap> {
    let edges = sorted(triangles);
    let mut found: Option<Gap> = None;
    for group in edges.chunk_by(Edge::is_beside) {
        let back = group.iter().filter(|edge| edge.is_back).count();
        if 2 * back == group.len() {
            continue;
        }
        let edge = [group[0].low, group[0].high];
        let own = found.get_or_insert(Gap { count: 0, edge, is_twisted: true });
        own.count += 1;
        own.is_twisted &= group.len() % 2 == 0;
    }
    found
}

/// Divides triangles at corners of others that lie on their edges, and says how many edges
/// had some. Programs that cut faces one by one leave such places, which look closed.
pub(super) fn stitch(surface: &mut Surface, width: f64) -> usize {
    let edges = sorted(&surface.triangles);
    let alone = edges.chunk_by(Edge::is_beside).filter(|group| group.len() == 1);
    let alone: Vec<Edge> = alone.map(|group| group[0]).collect();
    let mut corners: Vec<u32> = alone.iter().flat_map(|edge| [edge.low, edge.high]).collect();
    corners.sort_unstable();
    corners.dedup();
    let points = &surface.points;
    let place = |corner: u32| points[corner as usize];
    // Along x, so that each edge has to look at few of them.
    corners.sort_by(|a, b| place(*a).x.total_cmp(&place(*b).x));

    let mut left = PAIRS;
    let mut stitched = 0;
    // The new corners on the edges of each triangle.
    let mut on_edges: Vec<(Edge, Vec<u32>)> = Vec::new();
    for edge in alone {
        let (from, to) = (place(edge.low), place(edge.high));
        let first = corners.partition_point(|own| place(*own).x < from.x.min(to.x) - width);
        let end = corners.partition_point(|own| place(*own).x <= from.x.max(to.x) + width);
        let Some(rest) = left.checked_sub(end - first) else { break };
        left = rest;
        let near = corners[first..end].iter();
        let mut found: Vec<(f64, u32)> = near
            .filter_map(|corner| Some((lies_on(place(*corner), from, to, width)?, *corner)))
            .collect();
        if found.is_empty() {
            continue;
        }
        stitched += 1;
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut found: Vec<u32> = found.into_iter().map(|(_, corner)| corner).collect();
        if edge.is_back {
            found.reverse();
        }
        on_edges.push((edge, found));
    }
    on_edges.sort_by_key(|(edge, _)| edge.triangle);
    for own in on_edges.chunk_by(|(a, _), (b, _)| a.triangle == b.triangle) {
        let index = own[0].0.triangle as usize;
        let triangle = surface.triangles[index];
        let on = [0, 1, 2].map(|k| {
            let (from, to) = (triangle[k], triangle[(k + 1) % 3]);
            let edge =
                own.iter().find(|(edge, _)| edge.low == from.min(to) && edge.high == from.max(to));
            edge.map_or_default(|(_, corners)| corners.clone())
        });
        let parts = divided(triangle, on);
        surface.triangles[index] = parts[0];
        surface.triangles.extend(&parts[1..]);
    }
    stitched
}

/// How far behind `from` a point lies on the line to `to`, if it is between them.
fn lies_on(own: Vec3<f64>, from: Vec3<f64>, to: Vec3<f64>, width: f64) -> Option<f64> {
    let along = to - from;
    let length = along.norm();
    let way = (own - from).dot(along) / length;
    let beside = (own - from - along * (way / length)).norm();
    (way > width && way < length - width && beside <= width).then_some(way)
}

/// A triangle in parts that have all corners `on` its edges, in the order of the edges.
fn divided(triangle: [u32; 3], on: [Vec<u32>; 3]) -> Vec<[u32; 3]> {
    let mut parts = Vec::new();
    let mut open = vec![(triangle, on)];
    while let Some(([a, b, c], [ab, bc, ca])) = open.pop() {
        if !ab.is_empty() {
            let middle = ab.len() / 2;
            let (before, after) = (ab[..middle].to_vec(), ab[middle + 1..].to_vec());
            open.push(([a, ab[middle], c], [before, Vec::new(), ca]));
            open.push(([ab[middle], b, c], [after, bc, Vec::new()]));
        } else if !bc.is_empty() {
            open.push(([b, c, a], [bc, ca, ab]));
        } else if !ca.is_empty() {
            open.push(([c, a, b], [ca, ab, bc]));
        } else {
            parts.push([a, b, c]);
        }
    }
    parts
}

/// Turns triangles so that all face the way of their neighbours, and says how many. In each
/// connected piece the fewer ones are turned. A piece with only one side stays as it is.
pub(super) fn turn(triangles: &mut [[u32; 3]]) -> usize {
    let edges = sorted(triangles);
    // The others beside each triangle, and whether one of both must be turned.
    let mut beside: Vec<[Option<(u32, bool)>; 3]> = vec![[None; 3]; triangles.len()];
    for group in edges.chunk_by(Edge::is_beside) {
        let [one, other] = group else { continue };
        let differs = one.is_back == other.is_back;
        for (own, next) in [(one, other), (other, one)] {
            let mut free = beside[own.triangle as usize].iter_mut();
            if let Some(free) = free.find(|free| free.is_none()) {
                *free = Some((next.triangle, differs));
            }
        }
    }
    let mut turns: Vec<Option<bool>> = vec![None; triangles.len()];
    let mut count = 0;
    for start in 0..triangles.len() {
        if turns[start].is_some() {
            continue;
        }
        turns[start] = Some(false);
        let mut piece = vec![start];
        let mut fits = true;
        let mut next = 0;
        while let Some(&own) = piece.get(next) {
            next += 1;
            let is_turned = turns[own] == Some(true);
            for (other, differs) in beside[own].iter().flatten() {
                let other = *other as usize;
                let wanted = is_turned != *differs;
                match turns[other] {
                    None => {
                        turns[other] = Some(wanted);
                        piece.push(other);
                    }
                    Some(known) => fits &= known == wanted,
                }
            }
        }
        let turned = piece.iter().filter(|own| turns[**own] == Some(true)).count();
        if !fits || turned == 0 {
            continue;
        }
        let others = 2 * turned > piece.len();
        for own in piece {
            if (turns[own] == Some(true)) != others {
                triangles[own].swap(1, 2);
                count += 1;
            }
        }
    }
    count
}

/// The number of the connected surface of each triangle, counted from zero. Triangles are
/// connected by edges; a common corner is not enough.
pub(super) fn connected(triangles: &[[u32; 3]]) -> (Vec<usize>, usize) {
    let mut groups = Groups::new(triangles.len());
    for group in sorted(triangles).chunk_by(Edge::is_beside) {
        for edge in &group[1..] {
            groups.join(group[0].triangle as usize, edge.triangle as usize);
        }
    }
    let mut numbers = vec![usize::MAX; triangles.len()];
    let mut count = 0;
    for index in 0..triangles.len() {
        // The first of a group is its lowest, so it has a number already.
        let first = groups.first(index);
        if first == index {
            numbers[index] = count;
            count += 1;
        } else {
            numbers[index] = numbers[first];
        }
    }
    (numbers, count)
}

/// Puts things together in groups.
pub(super) struct Groups {
    /// Another one of the group with a lower number, or itself.
    to: Vec<usize>,
}

impl Groups {
    pub fn new(count: usize) -> Self {
        Self { to: (0..count).collect() }
    }

    /// The lowest number in the group.
    pub fn first(&mut self, mut own: usize) -> usize {
        while self.to[own] != own {
            self.to[own] = self.to[self.to[own]];
            own = self.to[own];
        }
        own
    }

    pub fn join(&mut self, one: usize, other: usize) {
        let (one, other) = (self.first(one), self.first(other));
        self.to[one.max(other)] = one.min(other);
    }
}

/// How often a closed surface goes around a point: 1 or -1 inside, 0 outside, and something
/// between on the surface itself.
///
/// The angle that each triangle takes up, after A. van Oosterom and J. Strackee, The Solid
/// Angle of a Plane Triangle, IEEE Transactions on Biomedical Engineering 30 (1983).
pub(super) fn winding(points: &[Vec3<f64>], triangles: &[[u32; 3]], from: Vec3<f64>) -> f64 {
    let half_angle = |triangle: &[u32; 3]| {
        let [a, b, c] = triangle.map(|corner| points[corner as usize] - from);
        let (x, y, z) = (a.norm(), b.norm(), c.norm());
        let across = a.dot(b.cross(c));
        across.atan2(x * y * z + a.dot(b) * z + a.dot(c) * y + b.dot(c) * x)
    };
    triangles.iter().map(half_angle).sum::<f64>() / std::f64::consts::TAU
}
