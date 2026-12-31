//! How far a shape sticks out of a part.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use rustaerial_math::Frame;

use super::{Triangle, Vector, fit, hull};
use crate::{Piece, Watch};

/// Triangles in one leaf of the tree.
const LEAF: usize = 6;

/// Directions for asking whether a point is inside. They are not along anything that people
/// draw, because a ray through an edge can count wrong.
const RAYS: [[f64; 3]; 3] =
    [[0.3617, 0.7841, 0.5043], [-0.6529, 0.2087, 0.7281], [0.1373, -0.5471, 0.8257]];

/// How exactly a distance is measured.
#[derive(Clone, Copy)]
pub(super) struct Care<'w> {
    /// The error that is allowed as a part of the distance.
    pub share: f64,
    /// The error that is always allowed, in m.
    pub length: f64,
    /// How wide a gap between two covers can be that still counts as hidden.
    pub gap: f64,
    /// The most points, after which the error can be larger.
    pub work: usize,
    /// Ends the measuring at once. What it gives is then of no use.
    pub watch: &'w Watch,
}

/// A piece that hides what is in it. Where two pieces of a hollow part meet, nothing can
/// touch them, so it does not matter that they fill the hollow.
pub(super) struct Cover {
    piece: Piece,
    /// How far the part sticks out of the piece, which it also hides.
    margin: f64,
    /// Points and normals of the faces, if it is a hull.
    planes: Vec<(Vector, Vector)>,
    /// The box around the hull, with the margin.
    bounds: [Vector; 2],
}

impl Cover {
    pub fn new(piece: Piece, margin: f64) -> Self {
        let mut planes = Vec::new();
        let mut bounds = [Vector::ZERO; 2];
        if let Piece::Hull(shape) = &piece {
            planes.extend(hull::faces(shape).into_iter().map(|[a, b, c]| {
                let normal = (b - a).cross(c - a);
                (a, normal * (1.0 / normal.norm()))
            }));
            let [low, high] = shape.bounds(&Frame::IDENTITY);
            bounds = [low - Vector::splat(margin), high + Vector::splat(margin)];
        }
        Self { piece, margin, planes, bounds }
    }

    /// The triangles of a hull.
    pub fn faces(&self) -> Vec<Triangle> {
        fit::triangles(&self.piece).0
    }

    /// How far a triangle sticks out of the piece.
    pub fn away(&self, triangle: &Triangle) -> f64 {
        fit::sticking_out(triangle, &self.piece)
    }

    /// Whether all these points are hidden, and all between them.
    pub fn hides(&self, points: &[Vector]) -> bool {
        if let Piece::Hull(_) = self.piece {
            let [low, high] = self.bounds;
            return points.iter().all(|point| {
                let (over, under) = (*point - low, high - *point);
                let sides = [over.x, over.y, over.z, under.x, under.y, under.z];
                sides.iter().all(|side| *side >= 0.0)
                    && self
                        .planes
                        .iter()
                        .all(|(on, normal)| (*point - *on).dot(*normal) <= self.margin)
            });
        }
        fit::sticking_out(points, &self.piece) <= self.margin
    }
}

/// The triangles of a part in a tree of boxes, so that the nearest one is found quickly.
pub(crate) struct Part {
    triangles: Vec<Triangle>,
    nodes: Vec<Node>,
}

struct Node {
    low: Vector,
    high: Vector,
    /// The triangles of a leaf, or for others the place of the second child. The first
    /// stands directly behind its parent.
    first: usize,
    /// Zero if it is no leaf.
    count: usize,
}

impl Part {
    /// Triangles without an area are left out, because their neighbours cover them.
    pub fn new(mut triangles: Vec<Triangle>) -> Self {
        triangles.retain(|[a, b, c]| (*b - *a).cross(*c - *a).norm() > 0.0);
        let mut nodes = Vec::with_capacity(triangles.len() / 2 + 1);
        let end = triangles.len();
        build(&mut triangles, 0, end, &mut nodes);
        Self { triangles, nodes }
    }

    /// The number of the nearest triangle, and the distance to it.
    pub fn nearest(&self, point: Vector) -> (usize, f64) {
        let (mut best, mut own) = (f64::INFINITY, 0);
        let mut open = Vec::with_capacity(64);
        open.push((0, 0.0));
        while let Some((index, away)) = open.pop() {
            let Some(node) = self.nodes.get(index) else { continue };
            if away >= best {
                continue;
            }
            if node.count > 0 {
                let triangles = self.triangles.iter().enumerate().skip(node.first);
                for (place, triangle) in triangles.take(node.count) {
                    let gap = point - nearest(point, triangle);
                    if gap.dot(gap) < best {
                        (best, own) = (gap.dot(gap), place);
                    }
                }
                continue;
            }
            let children = [index + 1, node.first].map(|child| (child, self.away(child, point)));
            let [near, far] = children;
            let (near, far) = if near.1 <= far.1 { (near, far) } else { (far, near) };
            open.push(far);
            open.push(near);
        }
        (own, best.sqrt())
    }

    /// The square of the distance to the box of a node.
    fn away(&self, index: usize, point: Vector) -> f64 {
        let Node { low, high, .. } = &self.nodes[index];
        let side = |low: f64, high: f64, at: f64| (low - at).max(at - high).max(0.0);
        let gap = Vector::new(
            side(low.x, high.x, point.x),
            side(low.y, high.y, point.y),
            side(low.z, high.z, point.z),
        );
        gap.dot(gap)
    }

    /// Whether some triangle whose box meets this one is what `is_it` looks for. Takes the boxes
    /// that it looks at from `left`, and gives `None` if there are not enough.
    pub fn any_near(
        &self,
        [low, high]: [Vector; 2],
        left: &mut usize,
        is_it: impl Fn(&Triangle) -> bool,
    ) -> Option<bool> {
        let meets = |a: Vector, b: Vector| {
            let sides = [(a.x, high.x), (a.y, high.y), (a.z, high.z)];
            let others = [(low.x, b.x), (low.y, b.y), (low.z, b.z)];
            sides.iter().chain(&others).all(|(low, high)| low <= high)
        };
        let mut open = vec![0];
        while let Some(index) = open.pop() {
            let Some(node) = self.nodes.get(index) else { continue };
            *left = left.checked_sub(1)?;
            if !meets(node.low, node.high) {
                continue;
            }
            if node.count == 0 {
                open.extend([index + 1, node.first]);
                continue;
            }
            if self.triangles[node.first..node.first + node.count].iter().any(&is_it) {
                return Some(true);
            }
        }
        Some(false)
    }

    /// Whether the surface goes around a point. A surface with holes has no inside, but
    /// most rays give the answer that a person would give.
    fn is_inside(&self, point: Vector) -> bool {
        let votes = RAYS.iter().filter(|ray| self.windings(point, Vector::from_array(**ray)) != 0);
        votes.count() >= 2
    }

    /// How often a ray leaves the part more often than it enters.
    fn windings(&self, from: Vector, along: Vector) -> i32 {
        let over = Vector::new(1.0 / along.x, 1.0 / along.y, 1.0 / along.z);
        let mut sum = 0;
        let mut open = vec![0];
        while let Some(index) = open.pop() {
            let Some(node) = self.nodes.get(index) else { continue };
            let a = (node.low - from).component_mul(over).to_array();
            let b = (node.high - from).component_mul(over).to_array();
            let (mut enter, mut leave) = (0.0_f64, f64::INFINITY);
            for (a, b) in a.into_iter().zip(b) {
                enter = enter.max(a.min(b));
                leave = leave.min(a.max(b));
            }
            if enter > leave {
                continue;
            }
            if node.count == 0 {
                open.extend([index + 1, node.first]);
                continue;
            }
            for triangle in &self.triangles[node.first..node.first + node.count] {
                sum += crossing(from, along, triangle);
            }
        }
        sum
    }

    /// The largest distance of a point on `faces` from the part, without the points that a
    /// cover hides. The first number is what
    /// was found, and the second is never too small. They differ by no more than `care`
    /// allows, unless the first is above `enough`.
    ///
    /// The triangle that can have the farthest point is cut into four, until the most that
    /// is possible meets the largest distance that was found. Two rules limit what is
    /// possible in a triangle. The distance changes by no more than the way between two
    /// points. And the distance from one triangle of the part is the largest at a corner,
    /// because a triangle is convex.
    pub(super) fn reach(
        &self,
        faces: &[Triangle],
        covers: &[&Cover],
        care: Care<'_>,
        enough: f64,
    ) -> [f64; 2] {
        let mut open = BinaryHeap::new();
        let mut best = 0.0_f64;
        let add = |open: &mut BinaryHeap<Open>, best: &mut f64, triangle: Triangle| {
            let [a, b, c] = triangle;
            let middle = (a + b + c) * (1.0 / 3.0);
            let farthest = |from: &dyn Fn(Vector) -> Vector| {
                let ways = triangle.iter().map(|corner| (*corner - from(*corner)).norm());
                ways.fold(0.0, f64::max)
            };
            let radius = farthest(&|_| middle);
            let (place, distance) = self.nearest(middle);
            if distance + radius <= *best {
                return;
            }
            let Some(own) = self.triangles.get(place) else { return };
            let most = farthest(&|corner| nearest(corner, own)).min(distance + radius);
            if most <= *best {
                return;
            }
            if self.is_inside(middle) {
                // Everything that is nearer than the surface is inside too.
                if radius > distance {
                    open.push(Open { most: most.min(radius - distance), triangle });
                }
                return;
            }
            // Covers are convex, so each hides all between corners that it hides. Between
            // two covers there can only be a narrow gap.
            let is_hidden = |points: &[Vector]| covers.iter().any(|cover| cover.hides(points));
            let is_narrow = radius <= care.gap;
            if is_hidden(&triangle)
                || is_narrow && triangle.iter().all(|corner| is_hidden(&[*corner]))
            {
                return;
            }
            if !is_hidden(&[middle]) {
                *best = best.max(distance);
            }
            open.push(Open { most, triangle });
        };
        for triangle in faces {
            add(&mut open, &mut best, *triangle);
            if best > enough || care.watch.is_cancelled() {
                return [best, f64::INFINITY];
            }
        }
        let mut done = faces.len();
        while let Some(Open { most, triangle: [a, b, c] }) = open.pop() {
            let is_exact = most <= best * (1.0 + care.share) + care.length;
            if is_exact || best > enough || done > care.work || care.watch.is_cancelled() {
                return [best, most.max(best)];
            }
            let [ab, bc, ca] = [a + b, b + c, c + a].map(|sum| sum * 0.5);
            for part in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
                add(&mut open, &mut best, part);
            }
            done += 4;
        }
        [best, best]
    }
}

/// A triangle whose farthest point is not known yet.
struct Open {
    most: f64,
    triangle: Triangle,
}

impl Ord for Open {
    fn cmp(&self, other: &Self) -> Ordering {
        self.most.total_cmp(&other.most)
    }
}

impl PartialOrd for Open {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for Open {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}

impl Eq for Open {}

/// Adds the node of these triangles and all below it. Halves have the same size, so it is
/// never deep.
fn build(triangles: &mut [Triangle], first: usize, end: usize, nodes: &mut Vec<Node>) {
    if first == end {
        return;
    }
    let own = &mut triangles[first..end];
    let mut bounds = [Vector::splat(f64::INFINITY), Vector::splat(f64::NEG_INFINITY)];
    for point in own.iter().flatten() {
        bounds = crate::surface::around(bounds, [*point, *point]);
    }
    let [low, high] = bounds;
    let index = nodes.len();
    let count = end - first;
    if count <= LEAF {
        nodes.push(Node { low, high, first, count });
        return;
    }
    nodes.push(Node { low, high, first: 0, count: 0 });
    let sides = (high - low).to_array();
    let longest = (0..3).max_by(|a, b| sides[*a].total_cmp(&sides[*b])).unwrap_or(0);
    let place = |[a, b, c]: &Triangle| (*a + *b + *c).to_array()[longest];
    own.select_nth_unstable_by(count / 2, |a, b| place(a).total_cmp(&place(b)));
    let middle = first + count / 2;
    build(triangles, first, middle, nodes);
    nodes[index].first = nodes.len();
    build(triangles, middle, end, nodes);
}

/// 1 if a ray leaves through the triangle, -1 if it enters, and 0 if it misses it. After
/// Möller and Trumbore, "Fast, minimum storage ray-triangle intersection", 1997.
fn crossing(from: Vector, along: Vector, [a, b, c]: &Triangle) -> i32 {
    let (first, second) = (*b - *a, *c - *a);
    let across = along.cross(second);
    let volume = first.dot(across);
    let arm = from - *a;
    let u = arm.dot(across) / volume;
    let other = arm.cross(first);
    let v = along.dot(other) / volume;
    let is_hit = u >= 0.0 && v >= 0.0 && u + v <= 1.0 && second.dot(other) / volume > 0.0;
    match is_hit {
        // The normal points against the ray where the volume is above zero.
        true if volume > 0.0 => -1,
        true => 1,
        false => 0,
    }
}

/// The point of a triangle that is the nearest. After Christer Ericson, "Real-Time
/// Collision Detection", 2005, section 5.1.5: which corner, edge or side sees the point.
pub(super) fn nearest(point: Vector, [a, b, c]: &Triangle) -> Vector {
    let (ab, ac) = (*b - *a, *c - *a);
    let seen = |from: &Vector| (ab.dot(point - *from), ac.dot(point - *from));
    let ((d1, d2), (d3, d4), (d5, d6)) = (seen(a), seen(b), seen(c));
    if d1 <= 0.0 && d2 <= 0.0 {
        return *a;
    }
    if d3 >= 0.0 && d4 <= d3 {
        return *b;
    }
    if d6 >= 0.0 && d5 <= d6 {
        return *c;
    }
    let (on_ab, on_ac, on_bc) = (d1 * d4 - d3 * d2, d5 * d2 - d1 * d6, d3 * d6 - d5 * d4);
    if on_ab <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return *a + ab * (d1 / (d1 - d3));
    }
    if on_ac <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return *a + ac * (d2 / (d2 - d6));
    }
    if on_bc <= 0.0 && d4 >= d3 && d5 >= d6 {
        return *b + (*c - *b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let sum = on_ab + on_ac + on_bc;
    *a + ab * (on_ac / sum) + ac * (on_ab / sum)
}
