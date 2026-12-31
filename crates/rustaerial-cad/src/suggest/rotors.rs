//! Finds rotors: by propellers, else by motors, else by the holes for motors.

use std::f64::consts::TAU;

use rustaerial_math::{Frame, Vec3};

use super::round::{self, Kind, Round};
use super::words::Meaning;
use super::{Thing, axes, blades, things};
use crate::{Assembly, AxesSettings, Confidence, FeatureKind, Rotor, Spin, many};

type Vector = Vec3<f64>;

/// The most shapes that are looked at without a name that says something, and the most
/// triangles of each. More are not needed for a vehicle, and would take long.
const SHAPES: usize = 2_000;
pub(super) const TRIANGLES: usize = 200_000;

/// The most round things, and the most holes, that are compared with each other.
const THINGS: usize = 3_000;

/// The holes for motors are on circles with these diameters, in m.
const BOLT_CIRCLES: [f64; 6] = [0.009, 0.012, 0.016, 0.019, 0.025, 0.030];

/// Where a rotor could be.
#[derive(Clone, Debug)]
pub(super) struct Place {
    /// Its propeller, or else its motor, in the list of parts.
    pub part: Option<usize>,
    pub center: Vector,
    /// Length one, to where the thrust points.
    pub axis: Vector,
    pub radius: f64,
    /// Which way it turns, if the blades show it.
    spin: Option<Spin>,
    confidence: Confidence,
    reason: String,
}

/// All rotors, and the parts that are propellers and motors.
#[derive(Debug, Default)]
pub(super) struct Found {
    pub places: Vec<Place>,
    pub propellers: Vec<(usize, String)>,
    pub motors: Vec<(usize, String)>,
}

/// A thing that is round about an axis, in the axes of the file.
struct Turned<'t> {
    thing: &'t Thing,
    round: Round,
    /// How many things have the same shape, with this one.
    copies: usize,
}

impl Turned<'_> {
    /// Whether another one has the same size and stands parallel. Left and right propellers
    /// are mirrored, and some programs write each copy anew, so the shape is not compared.
    fn is_copy(&self, other: &Self) -> bool {
        let is_near = |a: f64, b: f64| (a - b).abs() <= 0.01 * a.max(b);
        is_near(self.round.radius, other.round.radius)
            && is_near(self.round.height, other.round.height)
            && self.round.axis.dot(other.round.axis).abs() > 0.99
    }
}

pub(super) fn find(assembly: &Assembly, things: &[Thing], up: Vector) -> Found {
    let turned = turned(assembly, things);
    let mut found = Found::default();
    propellers(assembly, &turned, things, up, &mut found);
    motors(assembly, &turned, things, up, &mut found);
    if found.places.is_empty() {
        found.places = holes(assembly, up);
    }
    found
}

/// A rotor at one part: around its axis if it is round, and across its thinnest side
/// otherwise. A blade gets the one of its propeller, and a motor alone the usual diameter for
/// its size.
pub(super) fn at(assembly: &Assembly, part: usize, up: Vector) -> Option<Place> {
    let inner = (0..assembly.parts.len()).filter(|own| assembly.is_within(*own, part));
    let shown: Vec<usize> = inner.filter(|own| assembly.parts[*own].shape.is_some()).collect();
    let place = |part: usize, round: &Round| Place {
        part: Some(part),
        center: round.center,
        axis: along(round.axis, up),
        radius: if round.kind == Kind::Drum { 5.0 * round.radius } else { round.radius },
        spin: spin(round),
        confidence: Confidence::Low,
        reason: format!("placed at '{}'", assembly.parts[part].path),
    };
    let things = things(assembly);
    let mut groups = blades::propellers(assembly, &things, hubs(&turned(assembly, &things)));
    let group = groups.iter().position(|group| {
        group.owner == Some(part) || shown.iter().all(|own| group.parts.contains(own))
    });
    if let Some(group) = group.filter(|_| !shown.is_empty()).map(|own| groups.swap_remove(own)) {
        return Some(place(group.owner.unwrap_or(part), &group.round));
    }
    if let Some((round, _)) = blades::together(assembly, &shown) {
        return Some(place(part, &round));
    }
    let surfaces = shown.into_iter().filter_map(|own| {
        let surface = assembly.shape_of(own)?.surface.as_ref()?;
        let [low, high] = surface.bounds(&Frame::IDENTITY);
        Some((own, surface, (high - low).norm()))
    });
    // The largest shape in it is the one that is meant, and not a nut.
    let (own, surface, _) = surfaces.max_by(|a, b| a.2.total_cmp(&b.2))?;
    let found = if surface.triangles.len() > TRIANGLES { None } else { round::round(surface) };
    let found = found.or_else(|| round::flat(surface))?;
    Some(place(part, &found.placed(&assembly.parts[own].frame)))
}

/// Which way a propeller turns, if its blades are twisted: those that rise against the clock
/// push the air down when they turn that way.
fn spin(round: &Round) -> Option<Spin> {
    match round.kind {
        Kind::Blades { slope, .. } if (0.05..1.5).contains(&slope.abs()) => {
            Some(if slope > 0.0 { Spin::Ccw } else { Spin::Cw })
        }
        _ => None,
    }
}

/// The middles and axes of what blades can be fixed to.
fn hubs(turned: &[Turned]) -> impl Iterator<Item = (Vector, Vector)> {
    let drums = turned.iter().filter(|own| own.round.kind == Kind::Drum);
    drums.map(|own| (own.round.center, own.round.axis))
}

/// What is round of all things.
fn turned<'t>(assembly: &Assembly, things: &'t [Thing]) -> Vec<Turned<'t>> {
    // Things of the same shape are only looked at once.
    let mut shapes: Vec<usize> = things.iter().filter_map(|own| own.shape).collect();
    shapes.sort_unstable();
    shapes.dedup();
    shapes.truncate(SHAPES);
    let rounds = many::map(shapes.len(), |index| {
        let surface = assembly.shapes[shapes[index]].surface.as_ref()?;
        let is_named = things.iter().any(|own| {
            own.shape == Some(shapes[index])
                && matches!(own.meaning, Some(Meaning::Propeller | Meaning::Motor))
        });
        if surface.triangles.len() > TRIANGLES && !is_named {
            return None;
        }
        round::round(surface).or_else(|| round::flat(surface).filter(|_| is_named))
    });
    let seen = things.iter().filter_map(|thing| {
        let shape = thing.shape?;
        let own = rounds[shapes.binary_search(&shape).ok()?]?;
        let round = own.placed(&assembly.parts[thing.part].frame);
        Some(Turned { thing, round, copies: 1 })
    });
    let mut seen: Vec<Turned> = seen.take(THINGS).collect();
    let copies: Vec<usize> =
        seen.iter().map(|own| seen.iter().filter(|other| other.is_copy(own)).count()).collect();
    for (own, copies) in seen.iter_mut().zip(copies) {
        own.copies = copies;
    }
    seen
}

fn propellers(
    assembly: &Assembly,
    turned: &[Turned],
    things: &[Thing],
    up: Vector,
    found: &mut Found,
) {
    let has_named = turned.iter().any(|own| own.thing.meaning == Some(Meaning::Propeller));
    let groups = blades::propellers(assembly, things, hubs(turned));
    for own in &groups {
        let blades::Propeller { parts, owner, round, blades } = own;
        let mut reason = format!(
            "its name says that it is a propeller, it is drawn with {blades} single blades"
        );
        if spin(round).is_some() {
            reason += " that are twisted";
        }
        let named = things.iter().filter(|own| own.meaning == Some(Meaning::Propeller));
        let named = named.map(|own| own.part).filter(|part| parts.contains(part));
        // The part around all of them stands for them, or else each blade for itself.
        let all: Vec<usize> = owner.map_or_else(|| named.collect(), |owner| vec![owner]);
        let Some(first) = all.first().copied() else { continue };
        found.propellers.extend(all.into_iter().map(|part| (part, reason.clone())));
        let is_alike = matches!(round.kind, Kind::Blades { count, .. } if count > 0);
        found.places.push(Place {
            part: Some(first),
            center: round.center,
            axis: along(round.axis, up),
            radius: round.radius,
            spin: spin(round),
            confidence: if is_alike { Confidence::High } else { Confidence::Medium },
            reason: format!("'{}': {reason}", assembly.parts[first].path),
        });
    }
    for own in turned {
        if groups.iter().any(|group| group.parts.contains(&own.thing.part)) {
            continue;
        }
        let Kind::Blades { count, .. } = own.round.kind else { continue };
        let Round { radius, axis, center, .. } = own.round;
        let is_named = own.thing.meaning == Some(Meaning::Propeller);
        let is_pitched = spin(&own.round).is_some();
        let is_repeated = own.copies >= 2;
        // Many things are flat and alike after half a turn. So without a name, they must also
        // be twisted, and stand around a middle.
        if !is_named {
            let same = turned.iter().filter(|other| other.is_copy(own));
            let same: Vec<Vector> = same.map(|other| other.round.center).collect();
            let is_nameless = own.thing.meaning.is_none() && !own.thing.helps;
            if has_named || !is_nameless || !is_pitched || !is_ring(&same, axis, radius) {
                continue;
            }
        }
        let mut why = Vec::new();
        if is_named {
            why.push("its name says that it is a propeller".to_owned());
        }
        if count > 0 {
            why.push(format!("it is flat and has {count} equal blades"));
        }
        if is_pitched {
            why.push("its blades are twisted like those of a propeller".to_owned());
        }
        if is_repeated {
            why.push(format!("there are {} of this size", own.copies));
        }
        let confidence = match (is_named, count > 0) {
            (true, true) => Confidence::High,
            (false, true) => Confidence::Medium,
            _ => Confidence::Low,
        };
        let reason = why.join(", ");
        found.propellers.push((own.thing.owner, reason.clone()));
        found.places.push(Place {
            part: Some(own.thing.owner),
            center,
            axis: along(axis, up),
            radius,
            spin: spin(&own.round),
            confidence,
            reason: format!("'{}': {reason}", assembly.parts[own.thing.owner].path),
        });
    }
    // The solids of one propeller are one rotor. The largest stands for them.
    let mut places = std::mem::take(&mut found.places);
    places.sort_by(|a, b| b.radius.total_cmp(&a.radius));
    for own in places {
        let is_same = |other: &Place| {
            let gap = own.center - other.center;
            let beside = own.axis.cross(gap).norm();
            beside < 0.1 * other.radius && gap.norm() < 0.15 * other.radius
        };
        if !found.places.iter().any(is_same) {
            found.places.push(own);
        }
    }
    found.places.sort_by_key(|own| own.part);
}

/// Parts that are motors by name, or because a propeller is on their axis.
fn motors(assembly: &Assembly, turned: &[Turned], things: &[Thing], up: Vector, found: &mut Found) {
    let drums = || turned.iter().filter(|own| own.round.kind == Kind::Drum);
    let is_under = |own: &Turned, place: &Place| {
        let gap = own.round.center - place.center;
        let Round { radius, height, axis, .. } = own.round;
        axis.dot(place.axis).abs() > 0.999
            && place.axis.cross(gap).norm() < 0.05 * place.radius
            && gap.norm() < place.radius
            && (0.08..0.5).contains(&(radius / place.radius))
            // Screws and nuts are thin, and washers are flat.
            && radius > 0.004
            && height > 0.25 * radius
    };
    for own in things.iter().filter(|own| own.meaning == Some(Meaning::Motor)) {
        found.motors.push((own.owner, "its name says that it is a motor".into()));
    }
    // Legs can stand there too, so names count more.
    let unnamed = drums().filter(|own| own.thing.meaning.is_none() && !own.thing.helps);
    let has_named = !found.motors.is_empty();
    for own in unnamed.filter(|_| !has_named) {
        let is_blade =
            found.propellers.iter().any(|(part, _)| assembly.is_within(own.thing.part, *part));
        if !is_blade
            && found.places.iter().any(|place| place.part.is_some() && is_under(own, place))
        {
            let reason = "it is round and on the axis of a propeller";
            found.motors.push((own.thing.owner, reason.into()));
        }
    }
    if !found.places.is_empty() {
        return;
    }
    // Without propellers, each motor has a rotor.
    let mut places: Vec<Place> = Vec::new();
    let add = |places: &mut Vec<Place>, own: &Turned, confidence, reason: &str| {
        let Round { center, axis, radius, .. } = own.round;
        let part = own.thing.owner;
        let is_same = |other: &Place| axis.cross(center - other.center).norm() < radius;
        if !places.iter().any(is_same) {
            let reason = format!("'{}': {reason}", assembly.parts[part].path);
            let axis = along(axis, up);
            let part = Some(part);
            places.push(Place { part, center, axis, radius, spin: None, confidence, reason });
        }
    };
    // Wires make it uneven, so it need not be round.
    for own in turned.iter().filter(|own| own.thing.meaning == Some(Meaning::Motor)) {
        let reason = "its name says that it is a motor";
        add(&mut places, own, Confidence::Medium, reason);
    }
    if places.is_empty() {
        // The largest round things that stand around a middle.
        let mut sets: Vec<Vec<&Turned>> = Vec::new();
        let unnamed = drums().filter(|own| own.thing.meaning.is_none() && !own.thing.helps);
        for own in unnamed {
            let Round { radius, height, .. } = own.round;
            let is_motor_like =
                (0.004..0.1).contains(&radius) && (0.4..4.0).contains(&(height / radius));
            if !is_motor_like || own.copies < 3 {
                continue;
            }
            match sets.iter_mut().find(|set| set[0].is_copy(own)) {
                Some(set) => set.push(own),
                None => sets.push(vec![own]),
            }
        }
        sets.sort_by(|a, b| b[0].round.radius.total_cmp(&a[0].round.radius));
        for set in sets {
            let centers: Vec<Vector> = set.iter().map(|own| own.round.center).collect();
            if is_ring(&centers, set[0].round.axis, 5.0 * set[0].round.radius) {
                let reason = format!("one of {} equal round parts around a middle", set.len());
                for own in &set {
                    add(&mut places, own, Confidence::Low, &reason);
                }
                break;
            }
        }
        found.motors.extend(places.iter().filter_map(|own| Some((own.part?, own.reason.clone()))));
    }
    size_by_gaps(&mut places);
    found.places = places;
}

/// Gives rotors without a propeller the diameter that fits between them.
fn size_by_gaps(places: &mut [Place]) {
    let centers: Vec<Vector> = places.iter().map(|own| own.center).collect();
    let Some(gap) = smallest_gap(&centers) else {
        for own in places {
            own.radius *= 5.0;
            own.reason += "; the diameter is five times that of the motor, which is usual";
        }
        return;
    };
    for own in places {
        own.radius = 0.45 * gap;
        own.reason += "; the diameter is what fits between the rotors, so set the right one";
    }
}

fn smallest_gap(centers: &[Vector]) -> Option<f64> {
    let gaps = centers
        .iter()
        .enumerate()
        .flat_map(|(index, a)| centers[index + 1..].iter().map(move |b| (*a - *b).norm()));
    gaps.min_by(f64::total_cmp).filter(|gap| *gap > 0.0)
}

/// Whether places are like the motors of a vehicle: 3 to 12 at about one height, each
/// with another one at the other side or next to it, and far enough apart.
fn is_ring(centers: &[Vector], axis: Vector, apart: f64) -> bool {
    if !(3..=12).contains(&centers.len()) {
        return false;
    }
    #[allow(clippy::cast_precision_loss, reason = "at most 12")]
    let middle =
        centers.iter().fold(Vector::ZERO, |sum, own| sum + *own) * (1.0 / centers.len() as f64);
    let ways: Vec<f64> = centers.iter().map(|own| axis.cross(*own - middle).norm()).collect();
    let heights = centers.iter().map(|own| axis.dot(*own - middle).abs());
    let most = ways.iter().copied().fold(0.0, f64::max);
    smallest_gap(centers).is_some_and(|gap| gap > apart)
        && heights.fold(0.0, f64::max) < 0.3 * most
        && ways.iter().all(|way| *way > 0.6 * most)
}

/// Four holes on a circle that motors have, at several places around a middle.
fn holes(assembly: &Assembly, up: Vector) -> Vec<Place> {
    let mut centers: Vec<(Vector, Vector, f64)> = Vec::new();
    let mut looked = 0;
    for part in &assembly.parts {
        let holes = part.features.iter().filter(|own| {
            own.kind == FeatureKind::Hole
                && own.radius.is_some_and(|radius| (0.0007..0.0023).contains(&radius))
        });
        let holes: Vec<(Vector, Vector)> = holes
            .map(|own| {
                let frame = part.frame * own.frame;
                (frame.position, frame.axis_z())
            })
            .take(THINGS / 10)
            .collect();
        looked += holes.len();
        if looked > THINGS {
            break;
        }
        // Holes across from each other, around the same middle.
        let mut pairs: Vec<(Vector, Vector, Vector, f64)> = Vec::new();
        for (index, (a, axis)) in holes.iter().enumerate() {
            for (b, other) in &holes[index + 1..] {
                let way = *b - *a;
                let length = way.norm();
                let is_circle = BOLT_CIRCLES.iter().any(|own| (own - length).abs() < 0.0004);
                let is_flat = way.dot(*axis).abs() < 1e-4;
                if is_circle && is_flat && axis.dot(*other).abs() > 0.999 {
                    pairs.push(((*a + *b) * 0.5, *axis, way * (1.0 / length), length));
                }
            }
        }
        for (index, (middle, axis, way, length)) in pairs.iter().enumerate() {
            let crosses = pairs[index + 1..].iter().any(|(other, _, across, _)| {
                (*other - *middle).norm() < 0.0004 && way.dot(*across).abs() < 0.1
            });
            // An arm and the plate under it can both have them.
            let is_new =
                centers.iter().all(|(own, _, _)| axis.cross(*own - *middle).norm() > 0.005);
            if crosses && is_new {
                centers.push((*middle, *axis, *length));
            }
        }
    }
    let only: Vec<Vector> = centers.iter().map(|own| own.0).collect();
    let Some((_, axis, _)) = centers.first() else { return Vec::new() };
    if !is_ring(&only, *axis, 0.05) {
        return Vec::new();
    }
    let place = |(center, axis, length): &(Vector, Vector, f64)| Place {
        part: None,
        center: *center,
        axis: along(*axis, up),
        radius: 0.0,
        spin: None,
        confidence: Confidence::Low,
        reason: format!(
            "four holes on a circle of {} mm, as for a motor, at {} places around a middle",
            crate::write::rounded(length / 1e-3, 3),
            centers.len()
        ),
    };
    let mut places: Vec<Place> = centers.iter().map(place).collect();
    size_by_gaps(&mut places);
    places
}

/// The direction of an axis that points more to `up` than away from it. For one that lies
/// level, the choice says nothing.
fn along(axis: Vector, up: Vector) -> Vector {
    if axis.dot(up) < 0.0 { -axis } else { axis }
}

/// The rotors as suggestions, with names and directions of turning.
pub(super) fn suggestions(
    assembly: &Assembly,
    places: &[Place],
    settings: &AxesSettings,
) -> Vec<Rotor> {
    let Some(middle) = axes::middle(places) else { return Vec::new() };
    let [front, left] =
        [settings.front.vector(), settings.up.vector().cross(settings.front.vector())];
    // Against the clock from the front, as seen from above.
    let angle = |own: &Place| {
        let way = own.center - middle;
        way.dot(left).atan2(way.dot(front)).rem_euclid(TAU)
    };
    let mut order: Vec<&Place> = places.iter().collect();
    order.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
    let names = names(&order.iter().map(|own| angle(own)).collect::<Vec<_>>());
    let is_known = order.iter().all(|own| own.spin.is_some());
    order
        .iter()
        .zip(names)
        .enumerate()
        .map(|(index, (own, name))| {
            // Neighbours turn against each other, and the one in front to the left turns
            // clockwise, as in PX4.
            let usual = if index.is_multiple_of(2) { Spin::Cw } else { Spin::Ccw };
            let mut reason = own.reason.clone();
            let mut confidence = own.confidence;
            if own.spin.is_some() {
                reason += "; it turns the way in which its blades push the air down";
            } else {
                reason += "; nothing shows which way it turns, so it is against its neighbours";
                confidence = confidence.min(Confidence::Medium);
            }
            if is_known && order.len() % 2 == 0 && !is_balanced(&order) {
                reason += "; not as many turn one way as the other";
                confidence = confidence.min(Confidence::Medium);
            }
            Rotor {
                name,
                part: own.part.map(|part| assembly.parts[part].path.clone()),
                position: own.center.to_array().map(|side| tidy(side, 1e-6)),
                axis: own.axis.to_array().map(|side| tidy(side, 1e-4)),
                spin: own.spin.unwrap_or(usual),
                diameter: crate::write::rounded(2.0 * own.radius, 3),
                ct: None,
                cp: None,
                max_thrust: None,
                inertia: None,
                confirmed: false,
                confidence: Some(confidence),
                reason,
            }
        })
        .collect()
}

fn is_balanced(places: &[&Place]) -> bool {
    2 * places.iter().filter(|own| own.spin == Some(Spin::Cw)).count() == places.len()
}

/// Without the last digits, which are noise. Adding zero makes -0 the same as 0.
pub(super) fn tidy(value: f64, step: f64) -> f64 {
    let steps = (1.0 / step).round();
    (value * steps).round() / steps + 0.0
}

/// Four rotors have names that say where they are, if there is one in each corner.
fn names(angles: &[f64]) -> Vec<String> {
    let corners = ["front_left", "rear_left", "rear_right", "front_right"];
    let is_in = |(index, angle): (usize, &f64)| {
        let quarter = TAU / 4.0;
        #[allow(clippy::cast_precision_loss, reason = "below four")]
        let start = quarter * index as f64;
        (start + 0.1..start + quarter - 0.1).contains(angle)
    };
    if angles.len() == 4 && angles.iter().enumerate().all(is_in) {
        return corners.map(str::to_owned).to_vec();
    }
    (1..=angles.len()).map(|number| format!("rotor_{number}")).collect()
}
