//! Several closed surfaces in one part: solids beside each other, hollows, and what is
//! there twice.

use rustaerial_math::Vec3;

use super::edges::{connected, winding};
use super::part;
use crate::collision::Tree;
use crate::{Surface, many};

/// How many of the largest surfaces are compared with all others.
const AROUND: usize = 1000;

/// How many triangles are looked at to find out what is inside of what. They take about a
/// second.
const LOOKS: usize = 30_000_000;

/// How many pairs of triangles are compared to find surfaces that go through each other.
const PAIRS: usize = 30_000_000;

/// Edges that go less deep than this part of the smaller surface are not counted. A pin in
/// a hole does that where both are drawn with flat sides.
const SHALLOW: f64 = 0.01;

/// The same for a surface that goes through itself. It is much less, because the triangles of a
/// fine mesh are small, and none can reach deeper than its size.
const ITSELF: f64 = 1e-3;

/// So many triangles of a surface are compared with the others at once, and so many boxes are
/// looked at for that.
const CHUNK: usize = 1024;
const BOXES: usize = 1_000 * CHUNK;

/// So many of these are looked at together, and so many boxes for one surface. After each
/// group it can end, at the same place on every computer.
const GROUP: usize = 32;
const ALL_BOXES: usize = 200 * BOXES;

/// A connected surface.
struct Part {
    triangles: Vec<[u32; 3]>,
    /// Below zero if it faces inwards.
    volume: f64,
    low: Vec3<f64>,
    high: Vec3<f64>,
    /// Its farthest corners along each axis.
    ends: [Vec3<f64>; 6],
}

/// How one surface lies to another.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Relation {
    Apart,
    Inside,
    Across,
}

/// What counts for the volume: the closed surface without those that would count twice.
/// Turns surfaces round that face inwards although nothing is around them.
pub(super) fn solids(surface: &mut Surface, problems: &mut Vec<String>) -> Surface {
    let (numbers, count) = connected(&surface.triangles);
    let mut parts = parts(surface, &numbers, count);
    let mut order: Vec<usize> = (0..count).collect();
    order.sort_by(|a, b| parts[*b].volume.abs().total_cmp(&parts[*a].volume.abs()));

    // 1 for a solid, -1 for a hollow, 0 for what does not count.
    let mut signs = vec![0_i32; count];
    let mut turned = vec![false; count];
    let (mut within, mut across) = (0.0, 0.0);
    let mut left = LOOKS;
    let mut pairs = PAIRS;
    let mut is_complete = count <= AROUND;
    let mut is_compared = true;
    let mut through_itself = 0;
    for (place, &own) in order.iter().enumerate() {
        match crosses_itself(&surface.points, &parts[own]) {
            Some(true) => through_itself += 1,
            Some(false) => {}
            None => is_compared = false,
        }
        let mut around = 0;
        for &other in &order[..place.min(AROUND)] {
            match relation(&surface.points, &parts[own], &parts[other], &mut left) {
                Some(Relation::Inside) => around += signs[other],
                Some(Relation::Across) => across += parts[own].volume.abs(),
                Some(Relation::Apart) => {
                    match cross(&surface.points, &parts[own], &parts[other], &mut pairs) {
                        Some(true) => across += parts[own].volume.abs(),
                        Some(false) => {}
                        None => is_compared = false,
                    }
                }
                None => is_complete = false,
            }
        }
        signs[own] = match (parts[own].volume >= 0.0, around) {
            (true, 1) => {
                within += parts[own].volume;
                0
            }
            // Without a full look, a hollow could be meant.
            (false, 0) if is_complete || count == 1 => {
                turned[own] = true;
                1
            }
            (true, _) => 1,
            (false, _) => -1,
        };
    }

    let cubic = |volume: f64| crate::write::rounded(volume * 1e6, 4);
    if turned.contains(&true) {
        for (own, _) in parts.iter_mut().zip(&turned).filter(|(_, turned)| **turned) {
            own.triangles.iter_mut().for_each(|triangle| triangle.swap(1, 2));
        }
        for (triangle, number) in surface.triangles.iter_mut().zip(&numbers) {
            if turned[*number] {
                triangle.swap(1, 2);
            }
        }
        let turned = turned.iter().filter(|turned| **turned).count();
        let what = crate::names::count(turned, "closed surface");
        problems.push(format!("had {what} turned that faced inwards"));
    }
    if within > 0.0 {
        problems.push(format!(
            "has closed surfaces inside of others that face the same way; they are taken as \
             solid, not as hollow, so their {} cm3 count once",
            cubic(within)
        ));
    }
    let is_complete = is_complete && is_compared;
    if across > 0.0 {
        let much = if is_complete { format!("up to {} cm3", cubic(across)) } else { "some".into() };
        problems.push(format!(
            "has closed surfaces that go through each other, so {much} of its volume can count \
             twice; join them in the program that made it"
        ));
    }
    if through_itself > 0 {
        let what = crate::names::count(through_itself, "closed surface");
        let verb = if through_itself == 1 { "goes" } else { "go" };
        problems.push(format!(
            "has {what} that {verb} through itself, so some of its volume counts twice or is \
             missing; repair it in the program that made it"
        ));
    }
    if !is_complete {
        let what = crate::names::count(count, "separate surface");
        problems.push(format!(
            "has {what} with too many triangles to look at all of them; if some go through each \
             other, its volume counts something twice"
        ));
    }
    let counted = parts.into_iter().zip(signs).filter(|(_, sign)| *sign != 0);
    let triangles = counted.flat_map(|(part, _)| part.triangles).collect();
    Surface { points: surface.points.clone(), triangles }
}

fn parts(surface: &Surface, numbers: &[usize], count: usize) -> Vec<Part> {
    let mut parts: Vec<Part> = (0..count)
        .map(|_| Part {
            triangles: Vec::new(),
            volume: 0.0,
            low: Vec3::splat(f64::INFINITY),
            high: Vec3::splat(f64::NEG_INFINITY),
            ends: [Vec3::ZERO; 6],
        })
        .collect();
    for (triangle, number) in surface.triangles.iter().zip(numbers) {
        parts[*number].triangles.push(*triangle);
    }
    for own in &mut parts {
        // From a corner of its own, so that no digits are lost far from the origin.
        let origin = surface.points[own.triangles[0][0] as usize];
        own.volume = own.triangles.iter().map(|t| part(&surface.points, *t, origin)).sum();
        for point in own.triangles.iter().flatten().map(|corner| surface.points[*corner as usize]) {
            let (place, low, high) = (point.to_array(), own.low.to_array(), own.high.to_array());
            for axis in 0..3 {
                if place[axis] < low[axis] {
                    own.ends[axis] = point;
                }
                if place[axis] > high[axis] {
                    own.ends[axis + 3] = point;
                }
            }
            [own.low, own.high] = crate::surface::around([own.low, own.high], [point, point]);
        }
    }
    parts
}

/// Whether an edge of one surface goes through a triangle of the other, as with a rod through
/// a plate, where no corner is inside of anything. `None` if that takes too long.
fn cross(points: &[Vec3<f64>], own: &Part, other: &Part, left: &mut usize) -> Option<bool> {
    let low = own.low.to_array().into_iter().zip(other.low.to_array());
    let high = own.high.to_array().into_iter().zip(other.high.to_array());
    let common: Vec<[f64; 2]> =
        low.zip(high).map(|((a, b), (c, d))| [a.max(b), c.min(d)]).collect();
    if common.iter().any(|[low, high]| low >= high) {
        return Some(false);
    }
    let depth = SHALLOW * (own.high - own.low).norm().min((other.high - other.low).norm());
    // Those that reach into the common box, by where they begin along x.
    let near = |part: &Part, is_own: bool| -> Vec<Reach> {
        let all = part.triangles.iter().map(|triangle| Reach::new(points, *triangle, is_own));
        all.filter(|reach| {
            let sides = reach.low.iter().zip(reach.high).zip(&common);
            sides.into_iter().all(|((low, high), [from, to])| *low <= *to && high >= *from)
        })
        .collect()
    };
    let mut all = near(own, true);
    all.extend(near(other, false));
    all.sort_by(|a, b| a.low[0].total_cmp(&b.low[0]));
    let mut open: Vec<Reach> = Vec::new();
    for next in all {
        open.retain(|before| before.high[0] >= next.low[0]);
        *left = left.checked_sub(open.len())?;
        for before in open.iter().filter(|before| before.is_own != next.is_own) {
            let meets = |axis: usize| {
                before.low[axis] <= next.high[axis] && next.low[axis] <= before.high[axis]
            };
            if (1..3).all(meets)
                && (goes_through(before.corners, next.corners, depth)
                    || goes_through(next.corners, before.corners, depth))
            {
                return Some(true);
            }
        }
        open.push(next);
    }
    Some(false)
}

/// Whether a surface goes through itself. `None` if that takes too long.
fn crosses_itself(points: &[Vec3<f64>], own: &Part) -> Option<bool> {
    // Less than two tetrahedra cannot.
    if own.triangles.len() < 8 {
        return Some(false);
    }
    let depth = ITSELF * (own.high - own.low).norm();
    let place = |triangle: &[u32; 3]| triangle.map(|corner| points[corner as usize]);
    let tree = Tree::new(own.triangles.iter().map(place).collect());
    let look = |chunk: usize| {
        let mut left = BOXES;
        let mut found = Some(false);
        for triangle in own.triangles[chunk * CHUNK..].iter().take(CHUNK).map(place) {
            let Reach { low, high, .. } = Reach::of(triangle, true);
            let bounds = [low, high].map(Vec3::from_array);
            // Each pair is met from both sides. Those beside each other have common corners.
            let is_through = |other: &[Vec3<f64>; 3]| {
                !triangle.iter().any(|corner| other.contains(corner))
                    && goes_through(triangle, *other, depth)
            };
            found = tree.any_near(bounds, &mut left, is_through);
            if found != Some(false) {
                break;
            }
        }
        (found, BOXES - left)
    };
    let count = own.triangles.len().div_ceil(CHUNK);
    let mut boxes = 0;
    for first in (0..count).step_by(GROUP) {
        let results = many::map(GROUP.min(count - first), |own| look(first + own));
        boxes += results.iter().map(|own| own.1).sum::<usize>();
        // One place is enough, wherever others were not looked at.
        if results.iter().any(|own| own.0 == Some(true)) {
            return Some(true);
        }
        if boxes > ALL_BOXES || results.iter().any(|own| own.0.is_none()) {
            return None;
        }
    }
    Some(false)
}

/// A triangle and the box around it.
struct Reach {
    corners: [Vec3<f64>; 3],
    low: [f64; 3],
    high: [f64; 3],
    is_own: bool,
}

impl Reach {
    fn new(points: &[Vec3<f64>], triangle: [u32; 3], is_own: bool) -> Self {
        Self::of(triangle.map(|corner| points[corner as usize]), is_own)
    }

    fn of(corners: [Vec3<f64>; 3], is_own: bool) -> Self {
        let [a, b, c] = corners.map(Vec3::to_array);
        let low = [0, 1, 2].map(|k| a[k].min(b[k]).min(c[k]));
        let high = [0, 1, 2].map(|k| a[k].max(b[k]).max(c[k]));
        Self { corners, low, high, is_own }
    }
}

/// Whether an edge of the first triangle goes through the second one, and ends farther than
/// `depth` from it on both sides.
fn goes_through(edges: [Vec3<f64>; 3], [a, b, c]: [Vec3<f64>; 3], depth: f64) -> bool {
    let normal = (b - a).cross(c - a);
    let area = normal.norm();
    if area <= 0.0 {
        return false;
    }
    (0..3).any(|k| {
        let (from, to) = (edges[k], edges[(k + 1) % 3]);
        let [above, below] = [from, to].map(|end| (end - a).dot(normal) / area);
        if above.min(below) > -depth || above.max(below) < depth {
            return false;
        }
        let point = from + (to - from) * (above / (above - below));
        // Inside of it, and not along its rim, where surfaces only touch. The rounding of a
        // file is far less than this. Something that goes through has more edges than one.
        let inner = |(start, end): (Vec3<f64>, Vec3<f64>)| {
            (end - start).cross(point - start).dot(normal) > 1e-4 * area * area
        };
        [(a, b), (b, c), (c, a)].into_iter().all(inner)
    })
}

/// How the smaller `own` lies to `other`, as far as their corners tell. `None` if that takes
/// too long.
fn relation(points: &[Vec3<f64>], own: &Part, other: &Part, left: &mut usize) -> Option<Relation> {
    let is_beside = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).any(|(a, b)| *a >= b);
    if is_beside(own.low.to_array(), other.high.to_array())
        || is_beside(other.low.to_array(), own.high.to_array())
    {
        return Some(Relation::Apart);
    }
    *left = left.checked_sub(6 * (own.triangles.len() + other.triangles.len()))?;
    let looks = |ends: &[Vec3<f64>; 6], around: &Part| {
        let turns = ends.map(|point| winding(points, &around.triangles, point).abs());
        // What lies on the surface says nothing.
        (turns.iter().any(|own| *own > 0.99), turns.iter().any(|own| *own < 0.01))
    };
    Some(match (looks(&own.ends, other), looks(&other.ends, own)) {
        ((true, false), _) => Relation::Inside,
        ((true, true), _) | (_, (true, _)) => Relation::Across,
        _ => Relation::Apart,
    })
}
