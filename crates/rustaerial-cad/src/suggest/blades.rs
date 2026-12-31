//! Finds propellers that are drawn in several parts, such as folding ones: some blades, and
//! mostly a hub. Alone, each blade looks like a small propeller beside the right place.

use rustaerial_math::Vec3;

use super::round::{self, Kind, Round};
use super::words::{self, Meaning};
use super::{Thing, rotors::TRIANGLES};
use crate::{Assembly, Surface};

type Vector = Vec3<f64>;

/// The most assemblies, and the most round things, around which blades are looked for.
const PLACES: usize = 300;

/// The most corners of all blades that are looked at around hubs. Copies of a part count each.
const CORNERS: usize = 1_000_000;

/// Parts that are one propeller together.
pub(super) struct Propeller {
    /// All of them that have a shape.
    pub parts: Vec<usize>,
    /// The part around them, if nothing else is in it.
    pub owner: Option<usize>,
    /// Its middle, axis and size, in the axes of the file.
    pub round: Round,
    /// How many of its parts are blades.
    pub blades: usize,
}

/// Looks in assemblies that are called propeller, and then around hubs and motors, whose
/// middles and axes are the `hubs`.
pub(super) fn propellers(
    assembly: &Assembly,
    things: &[Thing],
    hubs: impl Iterator<Item = (Vector, Vector)>,
) -> Vec<Propeller> {
    let mut found: Vec<Propeller> = Vec::new();
    let mut has_parts = vec![false; assembly.parts.len()];
    for parent in assembly.parts.iter().filter_map(|part| part.parent) {
        has_parts[parent] = true;
    }
    let is_named = |own: &usize| {
        has_parts[*own] && words::meaning(&assembly.parts[*own].name) == Some(Meaning::Propeller)
    };
    // The outer ones come first, and have the hub too.
    for owner in (0..has_parts.len()).filter(is_named).take(PLACES) {
        let inner = things.iter().filter(|own| assembly.is_within(own.part, owner));
        let has_others = inner.clone().any(|own| !own.may_turn());
        let parts: Vec<usize> = inner.filter(|own| own.may_turn()).map(|own| own.part).collect();
        if found.iter().any(|group| parts.iter().any(|part| group.parts.contains(part))) {
            continue;
        }
        if let Some((round, blades)) = together(assembly, &parts) {
            let owner = (!has_others).then_some(owner);
            found.push(Propeller { parts, owner, round, blades });
        }
    }
    let mut left = CORNERS;
    let single = things.iter().filter(|own| {
        own.meaning == Some(Meaning::Propeller)
            && !found.iter().any(|group| group.parts.contains(&own.part))
    });
    let single = single.map_while(|own| {
        let surface = assembly.shape_of(own.part)?.surface.as_ref();
        left = left.checked_sub(surface.map_or(0, |surface| surface.points.len()))?;
        Some((own.part, points(assembly, own.part)))
    });
    let mut single: Vec<(usize, Vec<Vector>)> = single.collect();
    for (center, axis) in hubs.take(PLACES) {
        let around = single.iter().filter(|(_, points)| {
            let reach = Reach::new(points, center, axis);
            reach.is_some_and(|own| own.is_blade(own.far))
        });
        let parts: Vec<usize> = around.map(|own| own.0).collect();
        if let Some((round, blades)) = together(assembly, &parts) {
            single.retain(|own| !parts.contains(&own.0));
            found.push(Propeller { parts, owner: None, round, blades });
        }
    }
    found
}

impl Thing {
    /// Whether it can be a part of a propeller, because its name says nothing else.
    fn may_turn(&self) -> bool {
        matches!(self.meaning, None | Some(Meaning::Propeller))
    }
}

/// What these parts are together, if that is a propeller with several blades: its size, and how
/// many there are.
pub(super) fn together(assembly: &Assembly, parts: &[usize]) -> Option<(Round, usize)> {
    let surfaces = parts.iter().filter_map(|part| assembly.shape_of(*part)?.surface.as_ref());
    let count: usize = surfaces.map(|own| own.triangles.len()).sum();
    if parts.len() < 2 || count > TRIANGLES {
        return None;
    }
    let mut whole = Surface::default();
    for part in parts {
        let Some(surface) = assembly.shape_of(*part).and_then(|own| own.surface.as_ref()) else {
            continue;
        };
        let first = u32::try_from(whole.points.len()).ok()?;
        whole.points.extend(points(assembly, *part));
        whole.triangles.extend(surface.triangles.iter().map(|own| own.map(|k| k + first)));
    }
    // Blades can also be drawn with some angle that they fold to, and are not alike then.
    let round = round::round(&whole).filter(|own| own.kind != Kind::Drum);
    let round = round.or_else(|| round::flat(&whole))?;
    let mut blades = 0;
    for part in parts {
        let points = points(assembly, *part);
        let Some(own) = Reach::new(&points, round.center, round.axis) else { continue };
        if own.far < 0.35 * round.radius {
            // A hub, a nut or a cap.
            continue;
        }
        if !own.is_blade(round.radius) || own.height.abs() > 0.15 * round.radius {
            return None;
        }
        blades += 1;
    }
    (blades > 1).then_some((round, blades))
}

/// The corners of a part, in the axes of the file.
fn points(assembly: &Assembly, part: usize) -> Vec<Vector> {
    let surface = assembly.shape_of(part).and_then(|shape| shape.surface.as_ref());
    let points = surface.map_or(&[][..], |surface| &surface.points);
    points.iter().map(|point| assembly.parts[part].frame.point_to_parent(*point)).collect()
}

/// How something lies around an axis, as seen along that.
struct Reach {
    /// How far its farthest corner is from the axis.
    far: f64,
    /// Where it begins on the way to that corner. Below zero if it is on both sides.
    near: f64,
    /// How far it goes to the side of that way.
    side: f64,
    /// Where its middle is along the axis.
    height: f64,
}

impl Reach {
    /// `None` for something without corners.
    fn new(points: &[Vector], center: Vector, axis: Vector) -> Option<Self> {
        let heights = points.iter().map(|point| axis.dot(*point - center));
        let [low, high] = heights
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], own| [a.min(own), b.max(own)]);
        let ways =
            || points.iter().map(|point| *point - center).map(|own| own - axis * axis.dot(own));
        let farthest = ways().max_by(|a, b| a.norm().total_cmp(&b.norm()))?;
        let far = farthest.norm();
        let way = farthest * (1.0 / far);
        let near = ways().map(|own| own.dot(way)).fold(far, f64::min);
        let side = ways().map(|own| axis.cross(way).dot(own).abs()).fold(0.0, f64::max);
        Some(Self { far, near, side, height: f64::midpoint(low, high) })
    }

    /// Whether it is like one blade of a propeller with this radius: long, narrow, and from near
    /// the middle to the tip. A whole propeller is on both sides of its axis, and begins too far
    /// from that of another one or of the vehicle.
    fn is_blade(&self, radius: f64) -> bool {
        self.far > 0.8 * radius
            && self.side < 0.35 * radius
            && (-0.2 * radius..0.2 * radius).contains(&self.near)
    }
}
