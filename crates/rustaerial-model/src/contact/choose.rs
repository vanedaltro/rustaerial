//! Which shapes can touch.
//!
//! Adapted from `mj_collision`, `filterBodyPair` and `mj_maxContact` in
//! `engine_collision_driver.c` of MuJoCo 4.2.0, see THIRD-PARTY.md. MuJoCo asks these
//! questions in every step. None of the answers changes, so here the builder asks them.

use std::collections::{HashMap, HashSet};

use rustaerial_math::Real;

use super::{ConstraintOptions, ContactMode, ContactParameters, Form, PairSpec, ShapeSpec, mix};
use crate::Body;

/// Two shapes that can touch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShapePair {
    /// The two shapes. A contact has its normal from the first to the second.
    pub shapes: [usize; 2],
    /// What holds for their contacts, in
    /// [`Model::contact_parameters`](crate::Model::contact_parameters).
    pub parameters: usize,
}

/// The result of [`choose`].
pub(crate) struct Choice {
    pub pairs: Vec<ShapePair>,
    pub parameters: Vec<ContactParameters<f64>>,
    /// The most contacts at one moment that all pairs can have together.
    pub most_contacts: usize,
}

/// The most contacts that two shapes can have at one moment, zero if they can never
/// touch: there is none between two planes or height fields.
///
/// `several` is [`ConstraintOptions::several_contacts`].
#[must_use]
pub fn most_contacts_between(first: Form, second: Form, several: bool) -> usize {
    use Form::{Box, Capsule, Ellipsoid, HeightField, Plane, Sphere};
    match (first.min(second), first.max(second)) {
        (Plane, Plane | HeightField) | (HeightField, HeightField) => 0,
        (HeightField, _) => 50,
        (_, Sphere | Ellipsoid) | (Sphere | Ellipsoid, _) => 1,
        (Plane | Capsule, Capsule) => 2,
        (Box, Box) => 8,
        (Plane, _) | (Capsule, Box) => 4,
        _ if !several => 1,
        (Capsule, _) => 2,
        _ => 4,
    }
}

/// How many pairs of shapes [`choose`] looks at, at most. For a model that is too
/// large, this is much faster than to choose.
pub(crate) fn tested_pairs(shapes: &[ShapeSpec], is_moving: impl Fn(usize) -> bool) -> usize {
    let can_touch = |shape: &&ShapeSpec| shape.collision_type != 0 || shape.collision_affinity != 0;
    let all = shapes.iter().filter(can_touch);
    let moving = all.clone().filter(|shape| is_moving(shape.body.0)).count();
    all.count().saturating_mul(moving)
}

/// Chooses the pairs. They are in MuJoCo's order without `midphase`, which changes only
/// the order for bodies with several shapes: by the numbers of the two bodies,
/// for two bodies first the explicit pairs, and then by the numbers of the shapes.
///
/// `numbers` turns the number of a body handle into that of the compiled body.
/// `exclusions` are pairs of such handles.
pub(crate) fn choose<T: Real>(
    bodies: &[Body<T>],
    numbers: &[usize],
    shapes: &[ShapeSpec],
    pairs: &[PairSpec],
    exclusions: &[[usize; 2]],
    options: &ConstraintOptions<f64>,
) -> Choice {
    let mut choice = Choice { pairs: Vec::new(), parameters: Vec::new(), most_contacts: 0 };
    if options.contact == ContactMode::Off {
        return choice;
    }
    let body_of = |shape: usize| numbers[shapes[shape].body.0];
    let in_order = |[a, b]: [usize; 2]| [a.min(b), a.max(b)];
    let mut found: Vec<Found> = Vec::new();

    let mut is_explicit = HashSet::new();
    for (number, pair) in pairs.iter().enumerate() {
        is_explicit.insert(in_order(pair.shapes));
        found.push(Found {
            bodies: in_order(pair.shapes.map(body_of)),
            explicit: Some(number),
            shapes: pair.shapes,
        });
    }

    let excluded: HashSet<[usize; 2]> =
        exclusions.iter().map(|pair| in_order(pair.map(|body| numbers[body]))).collect();
    let welds = welds(bodies);
    let may_touch = |a: usize, b: usize| {
        let (weld, other) = (welds[a], welds[b]);
        // The parent of the body that moves with this one.
        let parent = |weld: usize| welds[bodies[weld].parent];
        let is_parent = weld != 0 && other != 0 && (weld == parent(other) || other == parent(weld));
        weld != other
            && !(options.skip_parents && is_parent)
            && !excluded.contains(&in_order([a, b]))
    };
    // Most shapes of a large scene cannot move, so do not even look at two of them.
    let (moving, fixed): (Vec<usize>, Vec<usize>) = (0..shapes.len())
        .filter(|&shape| shapes[shape].collision_type != 0 || shapes[shape].collision_affinity != 0)
        .partition(|&shape| welds[body_of(shape)] != 0);
    for (index, &first) in moving.iter().enumerate() {
        for &second in moving[index + 1..].iter().chain(&fixed) {
            let (a, b) = (&shapes[first], &shapes[second]);
            let fits = a.collision_type & b.collision_affinity != 0
                || b.collision_type & a.collision_affinity != 0;
            let pair = in_order([first, second]);
            if fits
                && may_touch(body_of(first), body_of(second))
                && (is_explicit.is_empty() || !is_explicit.contains(&pair))
            {
                let bodies = in_order([body_of(first), body_of(second)]);
                found.push(Found { bodies, explicit: None, shapes: pair });
            }
        }
    }
    found.sort_by_key(|found| {
        let Found { bodies, explicit, shapes: [a, b] } = *found;
        // First the shape of the first body.
        let shapes = if body_of(a) == bodies[0] { [a, b] } else { [b, a] };
        (bodies, explicit.is_none(), explicit, shapes)
    });

    // Most pairs of a model have the same values.
    let mut known = HashMap::new();
    for Found { explicit, shapes: [a, b], bodies } in found {
        let several = options.several_contacts;
        let form = |shape: usize| shapes[shape].solid.form();
        let most = most_contacts_between(form(a), form(b), several);
        if most == 0 {
            continue;
        }
        let [a, b] = if body_of(a) == bodies[0] { [a, b] } else { [b, a] };
        let [a, b] = if form(a) <= form(b) { [a, b] } else { [b, a] };
        let parameters = match explicit {
            Some(pair) => mix::of_pair(&pairs[pair], options),
            None => mix::of_shapes(&shapes[a], &shapes[b], options),
        };
        let parameters = *known.entry(bits(&parameters)).or_insert_with(|| {
            choice.parameters.push(parameters);
            choice.parameters.len() - 1
        });
        choice.pairs.push(ShapePair { shapes: [a, b], parameters });
        choice.most_contacts = choice.most_contacts.saturating_add(most);
    }
    choice
}

/// A pair before its values are known.
struct Found {
    /// The smaller number first.
    bodies: [usize; 2],
    explicit: Option<usize>,
    /// The smaller number first, or for explicit pairs as they were given.
    shapes: [usize; 2],
}

/// For each body the one that it moves with: itself, if it has joints, or else that of
/// its parent. This is 0 for all that cannot move.
pub(super) fn welds<T>(bodies: &[Body<T>]) -> Vec<usize> {
    let mut welds = Vec::with_capacity(bodies.len());
    for (number, body) in bodies.iter().enumerate() {
        // Parents come first.
        let weld = if number == 0 || !body.joints.is_empty() { number } else { welds[body.parent] };
        welds.push(weld);
    }
    welds
}

/// All values as numbers that can be compared exactly.
fn bits(parameters: &ContactParameters<f64>) -> [u64; 17] {
    let ContactParameters { dimensions, friction, softness, friction_reference, margin, gap } =
        parameters;
    let mut bits = [0; 17];
    let values = friction
        .iter()
        .chain(&softness.reference)
        .chain(&softness.impedance)
        .chain(friction_reference)
        .chain([margin, gap]);
    for (bits, value) in bits.iter_mut().zip(values) {
        *bits = value.to_bits();
    }
    bits[16] = dimensions.count() as u64;
    bits
}
