//! What holds for a contact between two shapes, from the values of both.
//!
//! Adapted from `mj_contactParam`, `mj_mixFriction`, `mj_mixSolRef`, `mj_mixSolImp`
//! and `mj_assignFriction` in `engine_core_constraint.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use std::cmp::Ordering;

use super::{
    ConstraintOptions, ContactParameters, FrictionMix, PairSpec, ShapeSpec, Softness, SoftnessMix,
};

/// The least friction, MuJoCo's `mjMINMU`. A cone needs some width.
const LEAST_FRICTION: f64 = 1e-5;

/// The values for two shapes without an explicit pair.
pub(super) fn of_shapes(
    first: &ShapeSpec,
    second: &ShapeSpec,
    options: &ConstraintOptions<f64>,
) -> ContactParameters<f64> {
    let (dimensions, [slide, spin, roll], softness) = match first.priority.cmp(&second.priority) {
        Ordering::Greater => (first.dimensions, first.friction, first.softness),
        Ordering::Less => (second.dimensions, second.friction, second.softness),
        Ordering::Equal => (
            first.dimensions.max(second.dimensions),
            mix_friction(first.friction, second.friction, options.friction_mix),
            mix_softness(&first.softness, &second.softness, options.softness_mix),
        ),
    };
    finish(
        ContactParameters {
            dimensions,
            friction: [slide, slide, spin, roll, roll],
            softness,
            friction_reference: [0.0; 2],
            margin: first.margin + second.margin,
            gap: first.gap + second.gap,
        },
        options,
    )
}

/// The values of an explicit pair.
pub(super) fn of_pair(pair: &PairSpec, options: &ConstraintOptions<f64>) -> ContactParameters<f64> {
    finish(pair.parameters, options)
}

fn finish(
    mut parameters: ContactParameters<f64>,
    options: &ConstraintOptions<f64>,
) -> ContactParameters<f64> {
    if let Some(replace) = options.replace {
        parameters.margin = replace.margin;
        parameters.softness = replace.softness;
        parameters.friction_reference = replace.softness.reference;
        parameters.friction = replace.friction;
    }
    parameters.friction = parameters.friction.map(|value| value.max(LEAST_FRICTION));
    parameters
}

pub(super) fn mix_friction(first: [f64; 3], second: [f64; 3], mix: FrictionMix) -> [f64; 3] {
    std::array::from_fn(|i| match mix {
        FrictionMix::Max => first[i].max(second[i]),
        FrictionMix::Geometric => (first[i] * second[i]).sqrt(),
        FrictionMix::Min => first[i].min(second[i]),
    })
}

pub(super) fn mix_softness(
    first: &Softness<f64>,
    second: &Softness<f64>,
    mix: SoftnessMix,
) -> Softness<f64> {
    let (a, b) = (&first.impedance, &second.impedance);
    let mut impedance = std::array::from_fn(|i| f64::midpoint(a[i], b[i]));
    let mut reference = None;
    if mix == SoftnessMix::Series {
        impedance[0] = mean_of_series(a[0], b[0]);
        impedance[1] = mean_of_series(a[1], b[1]);
        reference = in_series(first.reference, second.reference);
    }
    let reference = reference.unwrap_or_else(|| average(first.reference, second.reference));
    Softness { reference, impedance }
}

/// The harmonic mean, or zero if one of the two is not above zero.
fn mean_of_series(a: f64, b: f64) -> f64 {
    if a > 0.0 && b > 0.0 {
        let (low, high) = (a.min(b), a.max(b));
        2.0 * low / (1.0 + low / high)
    } else {
        0.0
    }
}

/// The mean of two times and damping ratios. Stiffness and damping have a minus sign,
/// so there the smaller number is the harder one.
fn average([a, b]: [f64; 2], [c, d]: [f64; 2]) -> [f64; 2] {
    if a > 0.0 && c > 0.0 {
        [f64::midpoint(a, c), f64::midpoint(b, d)]
    } else {
        [a.min(c), b.min(d)]
    }
}

/// Two springs with dampers, one behind the other. `None` if one of them has numbers
/// of different signs.
fn in_series(first: [f64; 2], second: [f64; 2]) -> Option<[f64; 2]> {
    let is_time = |[a, b]: [f64; 2]| a > 0.0 && b > 0.0;
    let is_stiffness = |[a, b]: [f64; 2]| a <= 0.0 && b <= 0.0;
    if ![first, second].iter().all(|&r| is_time(r) || is_stiffness(r)) {
        return None;
    }
    let minus = |damping: f64| if damping > 0.0 { -damping } else { 0.0 };
    // Without stiffness there is only a damper.
    match (first[0] == 0.0, second[0] == 0.0) {
        (true, true) => return Some([0.0, minus(mean_of_series(-first[1], -second[1]))]),
        (true, false) => return Some([0.0, minus(-first[1])]),
        (false, true) => return Some([0.0, minus(-second[1])]),
        (false, false) => {}
    }
    // One divided by the square root of the stiffness, and the damping ratio.
    let time_and_ratio = |r: [f64; 2]| {
        if is_time(r) {
            (r[0] * r[1], r[1])
        } else {
            let time = 1.0 / (-r[0]).sqrt();
            (time, -r[1] * time / 2.0)
        }
    };
    let ((s, z), (t, y)) = (time_and_ratio(first), time_and_ratio(second));
    let longest = s.max(t);
    if longest.is_nan() || longest <= 0.0 {
        return None;
    }
    let (c, d) = ((s / longest).powi(2), (t / longest).powi(2));
    let ratio = (c * z + d * y) / (c + d);
    let time = longest * f64::midpoint(c, d).sqrt();
    Some(if is_time(first) && is_time(second) {
        [time / ratio, ratio]
    } else {
        [-(1.0 / time).powi(2), minus(2.0 / time * ratio)]
    })
}
