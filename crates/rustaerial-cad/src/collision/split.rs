//! Cuts a part into pieces that are nearly convex.
//!
//! Each step cuts the piece whose hull sticks out the most, with the plane that leaves the
//! least volume in both hulls. That makes too many pieces, because one plane rarely fits
//! two arms, so the pairs whose common hull sticks out the least are joined again. The idea
//! is that of Mamou and Ghorbel, "A simple and efficient approach for 3D mesh approximate
//! convex decomposition", 2009. No surface has to be closed for this.

use std::collections::{HashMap, HashSet};

use super::measure::{Care, Cover, Part};
use super::{Triangle, Vector, fit, flat, hull, others};
use crate::surface::around;
use crate::{Piece, Watch, many};

/// The most triangles for the search. A part with more is made coarser for it, but not for
/// the pieces.
const COARSE: usize = 6_000;

/// Planes that are tried at equal distances along each direction, and between the axes.
const STEPS: [u8; 2] = [6, 4];

struct Plane {
    normal: Vector,
    offset: f64,
}

/// Planes that divide space, in a tree.
enum Node {
    /// The number of a cell.
    Leaf(usize),
    /// The nodes below and above a plane.
    Cut(Plane, [usize; 2]),
}

/// What of the coarse part is in one cell.
struct Cell {
    /// Its leaf in the tree.
    node: usize,
    triangles: Vec<Triangle>,
    /// How far its hull sticks out.
    reach: f64,
    /// Whether no plane divides it.
    is_done: bool,
}

/// Which cells belong together.
struct Group {
    cells: Vec<usize>,
    bounds: [Vector; 2],
    reach: f64,
}

/// What is asked for.
pub(super) struct Goal<'w> {
    pub pieces: usize,
    pub error: f64,
    pub watch: &'w Watch,
}

impl Goal<'_> {
    /// How far a hull sticks out of the part and of all covers, exactly enough to choose.
    /// The result is measured better. Above `enough` it is only known that it is above that.
    fn reach(&self, part: &Part, hull: &Cover, covers: &[&Cover], enough: f64) -> f64 {
        let length = 0.2 * self.error;
        let care = Care { share: 0.1, length, gap: self.error, work: 1_000, watch: self.watch };
        part.reach(&hull.faces(), covers, care, enough)[0]
    }

    /// The hull of some triangles. Those in one plane have none, and get the box that they will
    /// have in the end. It can cover a hole, as with the end of a tube.
    fn hull(&self, triangles: &[Triangle]) -> Cover {
        let hull = hull::hull_of(triangles.iter()).map(Piece::Hull);
        Cover::new(hull.unwrap_or_else(|| flat(triangles)), 1e-3 * self.error)
    }
}

/// Divides the triangles of a part. Those of each piece are together, cut at the planes.
/// `None` if it was cancelled.
pub(super) fn split(
    part: &Part,
    triangles: Vec<Triangle>,
    goal: &Goal<'_>,
) -> Option<Vec<Vec<Triangle>>> {
    let (coarse, blur) = coarser(&triangles, goal.error);
    let mut nodes = vec![Node::Leaf(0)];
    let mut hulls = vec![Some(goal.hull(&coarse))];
    let mut cells = vec![Cell { node: 0, triangles: coarse, reach: 0.0, is_done: false }];
    // For one piece there is nothing to choose.
    let most = if goal.pieces == 1 { 1 } else { 2 * goal.pieces };
    // How many cells there were when all were measured. Each cut makes hulls smaller, which
    // then hide less of the others.
    let mut measured = 0;
    loop {
        if goal.watch.is_cancelled() {
            return None;
        }
        if cells.len() >= 2 * measured {
            measured = cells.len();
            let reaches = many::map(measured, |index| {
                let Some(hull) = &hulls[index] else { return 0.0 };
                goal.reach(part, hull, &others(&hulls, &[index]), f64::INFINITY)
            });
            for (cell, reach) in cells.iter_mut().zip(reaches) {
                cell.reach = reach;
            }
        }
        let open = (0..cells.len()).filter(|index| !cells[*index].is_done);
        let worst = open.max_by(|a, b| cells[*a].reach.total_cmp(&cells[*b].reach));
        let worst = worst.filter(|worst| cells[*worst].reach > goal.error);
        let Some(worst) = worst.filter(|_| cells.len() < most) else {
            if worst.is_some() || measured == cells.len() {
                break;
            }
            measured = 0;
            continue;
        };
        let Some((plane, [below, above])) = best_cut(&cells[worst].triangles, goal.error) else {
            cells[worst].is_done = true;
            continue;
        };
        let (first, second, last) = (nodes.len(), nodes.len() + 1, cells.len());
        nodes[cells[worst].node] = Node::Cut(plane, [first, second]);
        nodes.extend([Node::Leaf(worst), Node::Leaf(last)]);
        hulls[worst] = Some(goal.hull(&below));
        hulls.push(Some(goal.hull(&above)));
        cells[worst] = Cell { node: first, triangles: below, reach: 0.0, is_done: false };
        cells.push(Cell { node: second, triangles: above, reach: 0.0, is_done: false });
        for index in [worst, last] {
            let covers = others(&hulls, &[index]);
            if let Some(hull) = &hulls[index] {
                cells[index].reach = goal.reach(part, hull, &covers, f64::INFINITY);
            }
        }
    }
    let groups = join(part, &cells, hulls, goal)?;
    let mut pieces = dispatch(triangles, &nodes, &groups, cells.len());
    if goal.watch.is_cancelled() {
        return None;
    }
    if blur > 0.0 {
        let coarse = groups.iter().map(|group| {
            let triangles = group.cells.iter().flat_map(|cell| &cells[*cell].triangles);
            Some(Cover::new(Piece::Hull(hull::hull_of(triangles)?), blur))
        });
        tidy(&mut pieces, &coarse.collect::<Vec<_>>());
    }
    pieces.retain(|piece| !piece.is_empty());
    Some(pieces)
}

/// Cuts all triangles at the planes, and gives each group what is in its cells.
fn dispatch(
    triangles: Vec<Triangle>,
    nodes: &[Node],
    groups: &[Group],
    cells: usize,
) -> Vec<Vec<Triangle>> {
    let mut group_of = vec![0; cells];
    for (number, group) in groups.iter().enumerate() {
        for cell in &group.cells {
            group_of[*cell] = number;
        }
    }
    let mut pieces = vec![Vec::new(); groups.len()];
    let near = nearly_zero(&triangles);
    for triangle in triangles {
        let mut open = vec![(0, triangle)];
        while let Some((node, triangle)) = open.pop() {
            match &nodes[node] {
                Node::Leaf(cell) => pieces[group_of[*cell]].push(triangle),
                Node::Cut(plane, [below, above]) => {
                    let mut halves = [Vec::new(), Vec::new()];
                    cut(&triangle, plane, near, &mut halves);
                    let [low, high] = halves;
                    open.extend(low.into_iter().map(|own| (*below, own)));
                    open.extend(high.into_iter().map(|own| (*above, own)));
                }
            }
        }
    }
    pieces
}

/// Moves what is far from the coarse hull of its piece to the piece that it is nearest to.
/// The planes were chosen for the coarse part, so the edge of a leg can reach over a plane
/// by a little, and would make the hull behind it reach to that leg.
fn tidy(pieces: &mut [Vec<Triangle>], hulls: &[Option<Cover>]) {
    let targets = many::map(pieces.len(), |own| {
        let Some(hull) = &hulls[own] else { return Vec::new() };
        let far = pieces[own].iter().enumerate().filter(|(_, triangle)| !hull.hides(&triangle[..]));
        let moves = far.filter_map(|(place, triangle)| {
            let away = |piece: usize| Some((hulls[piece].as_ref()?.away(triangle), piece));
            let nearest = (0..hulls.len()).filter_map(away).min_by(|a, b| a.0.total_cmp(&b.0));
            Some((place, nearest?.1))
        });
        moves.collect::<Vec<_>>()
    });
    for (own, moves) in targets.into_iter().enumerate() {
        // From the end, so that the places of the others stay right.
        for (place, target) in moves.into_iter().rev() {
            let triangle = pieces[own].swap_remove(place);
            pieces[target].push(triangle);
        }
    }
}

/// Joins groups until there are few enough, and as long as nothing gets worse than allowed.
/// `hulls` has the hull of each cell, and at the end that of each group that is left.
fn join(
    part: &Part,
    cells: &[Cell],
    mut hulls: Vec<Option<Cover>>,
    goal: &Goal<'_>,
) -> Option<Vec<Group>> {
    let group = |(index, cell): (usize, &Cell)| {
        let bounds = bounds(&cell.triangles);
        Some(Group { cells: vec![index], bounds, reach: cell.reach })
    };
    let mut groups: Vec<Option<Group>> = cells.iter().enumerate().map(group).collect();
    let hull = |members: &[usize]| {
        let triangles = members.iter().flat_map(|cell| &cells[*cell].triangles);
        goal.hull(&triangles.copied().collect::<Vec<_>>())
    };
    // How far the hulls of pairs stick out, and up to which distance that was measured. It
    // stays right when others are joined, because they then hide more and not less.
    let mut known: HashMap<(usize, usize), (f64, f64)> = HashMap::new();
    loop {
        if goal.watch.is_cancelled() {
            return None;
        }
        let left: Vec<(usize, &Group)> = groups
            .iter()
            .enumerate()
            .filter_map(|(own, group)| Some((own, group.as_ref()?)))
            .collect();
        let too_many = left.len() > goal.pieces;
        // A hole that no piece can leave free makes the smallest error a little larger. Then
        // more pieces elsewhere are of no use.
        let worst = left.iter().map(|(_, group)| group.reach).fold(0.0, f64::max);
        let allowed = if worst < 2.0 * goal.error { 1.1 * worst } else { 0.0 };
        let allowed = goal.error.max(allowed);

        let pairs = |touching: bool| {
            let mut pairs = Vec::new();
            for (place, (a, first)) in left.iter().enumerate() {
                for (b, second) in &left[place + 1..] {
                    if !touching || overlap(first.bounds, second.bounds, goal.error) {
                        pairs.push((*a, *b));
                    }
                }
            }
            pairs
        };
        let mut pairs_left = pairs(true);
        if pairs_left.is_empty() && too_many {
            pairs_left = pairs(false);
        }
        // Most pairs fit badly, and it is enough to know that. Only if nothing else is left
        // it matters how badly. What is allowed is always less than this, or a pair could pass of
        // which only the beginning was measured.
        let mut enough = 2.5 * goal.error;
        let best = loop {
            let is_open = |pair: &(usize, usize)| {
                known.get(pair).is_none_or(|(reach, limit)| reach > limit && *limit < enough)
            };
            let new: Vec<_> = pairs_left.iter().copied().filter(is_open).collect();
            let reaches = many::map(new.len(), |index| {
                let (a, b) = new[index];
                let members = [&groups[a], &groups[b]].into_iter().flatten();
                let members: Vec<usize> = members.flat_map(|own| &own.cells).copied().collect();
                let covers = others(&hulls, &[a, b]);
                (goal.reach(part, &hull(&members), &covers, enough), enough)
            });
            known.extend(new.into_iter().zip(reaches));
            let reach = |pair: &(usize, usize)| known.get(pair).map_or(f64::INFINITY, |own| own.0);
            let best =
                pairs_left.iter().min_by(|a, b| reach(a).total_cmp(&reach(b)).then(a.cmp(b)));
            let Some(best) = best else { break None };
            if reach(best) <= enough || !too_many {
                break Some((*best, reach(best)));
            }
            enough *= 2.0;
        };
        let Some(((a, b), reach)) = best.filter(|(_, reach)| too_many || *reach <= allowed) else {
            break;
        };
        let (Some(first), Some(second)) = (groups[a].take(), groups[b].take()) else { break };
        let members = [first.cells, second.cells].concat();
        (hulls[a], hulls[b]) = (None, None);
        hulls.push(Some(hull(&members)));
        let bounds = around(first.bounds, second.bounds);
        groups.push(Some(Group { cells: members, bounds, reach }));
    }
    Some(groups.into_iter().flatten().collect())
}

fn bounds(triangles: &[Triangle]) -> [Vector; 2] {
    let start = [Vector::splat(f64::INFINITY), Vector::splat(f64::NEG_INFINITY)];
    triangles.iter().flatten().fold(start, |own, point| around(own, [*point, *point]))
}

fn overlap([a, b]: [Vector; 2], [c, d]: [Vector; 2], gap: f64) -> bool {
    let pairs = [(a.x, d.x), (a.y, d.y), (a.z, d.z), (c.x, b.x), (c.y, b.y), (c.z, b.z)];
    pairs.iter().all(|(low, high)| *low <= high + gap)
}

/// What is no distance at the size of these triangles. Points of STL files have 24 bits.
fn nearly_zero(triangles: &[Triangle]) -> f64 {
    let [low, high] = bounds(triangles);
    let far = [low, high].iter().map(|own| own.norm()).fold(0.0, f64::max);
    1e-6 * far.max((high - low).norm())
}

/// The plane that leaves the least volume, and what is on its two sides.
fn best_cut(triangles: &[Triangle], error: f64) -> Option<(Plane, [Vec<Triangle>; 2])> {
    let near = nearly_zero(triangles);
    let planes = planes(triangles, error);
    let halves = |plane: &Plane| {
        let mut halves = [Vec::new(), Vec::new()];
        for triangle in triangles {
            cut(triangle, plane, near, &mut halves);
        }
        halves
    };
    let costs = many::map(planes.len(), |index| {
        let (plane, balance) = &planes[index];
        let halves = halves(plane);
        if halves.iter().any(Vec::is_empty) {
            return f64::INFINITY;
        }
        let volume = |half: &Vec<Triangle>| match hull::hull_of(half.iter()) {
            Some(hull) => hull::volume(&hull),
            None => sheet(half, error),
        };
        // Many planes are equally good for a ring. The middle one leads on.
        (volume(&halves[0]) + volume(&halves[1])) * (1.0 + 0.02 * balance)
    });
    let best = (0..planes.len()).min_by(|a, b| costs[*a].total_cmp(&costs[*b]))?;
    if costs[best].is_infinite() {
        return None;
    }
    let plane = planes.into_iter().nth(best)?.0;
    let halves = halves(&plane);
    Some((plane, halves))
}

/// What triangles in one plane count when planes are compared: the volume of the box around
/// them, as if they were as thick as the error that is allowed. Otherwise all planes would be
/// equally good for them.
fn sheet(triangles: &[Triangle], error: f64) -> f64 {
    let Piece::Box { half_lengths, .. } = flat(triangles) else { return 0.0 };
    let mut sides = half_lengths.to_array();
    sides.sort_by(f64::total_cmp);
    4.0 * sides[1] * sides[2] * error
}

/// Planes to try, each with how far it is from the middle, from 0 to 1. They lie in large
/// flat faces, because there a part changes its outline, and at equal distances.
fn planes(triangles: &[Triangle], error: f64) -> Vec<(Plane, f64)> {
    let mut directions: Vec<(Vector, u8)> =
        fit::directions(triangles).into_iter().map(|own| (own, STEPS[0])).collect();
    let half = std::f64::consts::FRAC_1_SQRT_2;
    for [x, y, z] in [
        [half, half, 0.0],
        [half, -half, 0.0],
        [half, 0.0, half],
        [half, 0.0, -half],
        [0.0, half, half],
        [0.0, half, -half],
    ] {
        let own = Vector::new(x, y, z);
        if directions.iter().all(|(other, _)| !fit::is_along(*other, own)) {
            directions.push((own, STEPS[1]));
        }
    }
    let mut found = Vec::new();
    for (normal, steps) in directions {
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut flat: Vec<(f64, f64)> = Vec::new();
        for [a, b, c] in triangles {
            for point in [a, b, c] {
                let place = normal.dot(*point);
                (low, high) = (low.min(place), high.max(place));
            }
            let twice = (*b - *a).cross(*c - *a);
            let area = twice.norm();
            if area > 0.0 && fit::is_along(twice * (1.0 / area), normal) {
                flat.push((normal.dot(*a), area));
            }
        }
        let width = high - low;
        if width <= 0.5 * error {
            continue;
        }
        // Faces at the same place count together.
        let mut places: Vec<(f64, f64)> = Vec::new();
        flat.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (place, area) in flat {
            match places.last_mut() {
                Some((own, sum)) if place - *own < 1e-3 * width => *sum += area,
                _ => places.push((place, area)),
            }
        }
        places.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut offsets: Vec<f64> = places.iter().take(6).map(|(place, _)| *place).collect();
        offsets.extend((1..steps).map(|n| low + width * f64::from(n) / f64::from(steps)));
        for offset in offsets {
            let balance = (2.0 * (offset - low) / width - 1.0).abs();
            if balance < 0.98 {
                found.push((Plane { normal, offset }, balance));
            }
        }
    }
    found
}

/// Puts what of a triangle is below and above a plane into two lists. One in the plane goes
/// to the side on which its part is.
fn cut(triangle: &Triangle, plane: &Plane, near: f64, halves: &mut [Vec<Triangle>; 2]) {
    let heights = triangle.map(|corner| {
        let height = plane.normal.dot(corner) - plane.offset;
        if height.abs() <= near { 0.0 } else { height }
    });
    let is_above = heights.iter().any(|height| *height > 0.0);
    let is_below = heights.iter().any(|height| *height < 0.0);
    if !(is_above && is_below) {
        let [a, b, c] = triangle;
        let looks_down = (*b - *a).cross(*c - *a).dot(plane.normal) < 0.0;
        let side = if is_above || is_below { is_above } else { looks_down };
        halves[usize::from(side)].push(*triangle);
        return;
    }
    for (side, half) in halves.iter_mut().enumerate() {
        let own = |height: f64| if side == 1 { height } else { -height };
        let mut corners: Vec<Vector> = Vec::with_capacity(4);
        for index in 0..3 {
            let next = (index + 1) % 3;
            let (from, to) = (own(heights[index]), own(heights[next]));
            if from >= 0.0 {
                corners.push(triangle[index]);
            }
            if from * to < 0.0 {
                let (a, b) = (triangle[index], triangle[next]);
                // In the same order for both sides, so that both get the same point.
                let part = heights[index] / (heights[index] - heights[next]);
                corners.push(a + (b - a) * part);
            }
        }
        for index in 2..corners.len() {
            half.push([corners[0], corners[index - 1], corners[index]]);
        }
    }
}

/// The same shape with fewer triangles: corners that are close to each other become one.
/// Also returns how far they were moved, about.
fn coarser(triangles: &[Triangle], error: f64) -> (Vec<Triangle>, f64) {
    if triangles.len() <= COARSE {
        return (triangles.to_vec(), 0.0);
    }
    let [low, high] = bounds(triangles);
    let mut own = triangles.to_vec();
    let mut size = (0.25 * error).max((high - low).norm() / 512.0);
    loop {
        // The whole numbers of the place of a corner, in steps of `size`.
        let place = |point: &Vector| {
            let own = (*point - low) * (1.0 / size);
            #[allow(clippy::cast_possible_truncation, reason = "at most 512 steps")]
            [own.x, own.y, own.z].map(|side| side as i64)
        };
        let mut first: HashMap<[i64; 3], Vector> = HashMap::new();
        let mut seen = HashSet::new();
        let mut kept = Vec::new();
        for triangle in &own {
            let mut places = triangle.each_ref().map(place);
            let corners = [0, 1, 2].map(|n| *first.entry(places[n]).or_insert(triangle[n]));
            places.sort_unstable();
            if places[0] != places[1] && places[1] != places[2] && seen.insert(places) {
                kept.push(corners);
            }
        }
        own = kept;
        if own.len() <= COARSE {
            return (own, size);
        }
        size *= 1.4;
    }
}
