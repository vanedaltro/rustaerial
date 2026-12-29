//! The mass of a body, from `inertial` or from its shapes. The rules, and how the
//! principal axes are chosen, are those of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{Quat, SymMat3, Vec3};
use rustaerial_model::MassProperties;

use super::Context;
use super::bodies::{Body, Item};
use super::shapes::Solid;
use crate::pose::{Pose, attitude};
use crate::settings::{MassSource, Settings};
use crate::value::Layers;

/// The smallest mass of a shape that counts, the smallest principal moment of a
/// tensor, and the smallest square of the length of an axis. MuJoCo's `mjEPS`.
pub(super) const LEAST: f64 = 1e-14;

/// Moments that differ by less than this part of the largest one keep their order.
const SAME_MOMENT: f64 = 1e-12;

/// The mass of a body, and where it comes from.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Mass {
    pub properties: MassProperties<f64>,
    /// Whether it is that of the shapes.
    pub is_from_shapes: bool,
    /// Whether the settings changed it, for example because it was too small.
    pub is_adjusted: bool,
}

/// Whether a body takes its mass from its shapes.
pub(super) fn is_from_shapes(source: MassSource, has_inertial: bool) -> bool {
    match source {
        MassSource::InertialFirst => !has_inertial,
        MassSource::ShapesFirst => true,
        MassSource::InertialOnly => false,
    }
}

/// The mass of a body with the shapes that it has now.
///
/// The builder checks that it is possible.
pub(super) fn of_body(context: &mut Context<'_, '_>, body: &Body<'_>) -> Mass {
    let Some(Item { element, scope }) = &body.item else { return Mass::default() };
    let settings = &context.sources[scope.source].settings;
    // Without anything that has mass, its place does not matter. MuJoCo takes this
    // one, which shows if a smallest mass is set.
    let Pose { position, attitude } = body.own_pose;
    let nothing = MassProperties { center: position, attitude, ..MassProperties::default() };
    let given = body.inertials.first().map(|item| from_inertial(context, item));
    // Two in the same place are reported by `check`.
    if let [first, second, ..] = body.inertials.as_slice()
        && first.element.holder().map(|e| e.id()) != second.element.holder().map(|e| e.id())
    {
        let text = format!("a body can have only one, and has one at {}", first.element.place());
        context.report.error(second.element, text);
    }

    let is_from_shapes = is_from_shapes(settings.mass_source, given.is_some());
    let mut properties = given.unwrap_or(nothing);
    if is_from_shapes {
        let [first, last] = settings.mass_groups;
        let counts = |solid: &&Solid<'_>| {
            (first..=last).contains(&solid.shape.group) && solid.mass.mass > LEAST
        };
        let masses: Vec<_> = body.solids.iter().filter(counts).map(|solid| solid.mass).collect();
        match masses[..] {
            [] => {}
            // Its own axes are the principal ones.
            [only] => properties = only,
            _ => {
                properties = sum(&masses);
                // Infinite places are reported with the shapes.
                if properties.center.is_finite() && has_no_moment(&properties, settings) {
                    let text = "the shapes of this body have no moment of inertia about some axis";
                    context.report.error(*element, text);
                }
            }
        }
    }
    let changed = adjusted(properties, settings);
    Mass { properties: changed, is_from_shapes, is_adjusted: changed != properties }
}

/// The limits of the settings for the mass of a body.
fn adjusted(mass: MassProperties<f64>, settings: &Settings) -> MassProperties<f64> {
    let Vec3 { x, y, z } = mass.principal;
    let [x, y, z] = [x, y, z].map(|value| value.max(settings.least_inertia));
    let is_possible = x + y >= z && x + z >= y && y + z >= x;
    let principal = if settings.balance_inertia && !is_possible {
        Vec3::splat((x + y + z) / 3.0)
    } else {
        Vec3::new(x, y, z)
    };
    MassProperties { mass: mass.mass.max(settings.least_mass), principal, ..mass }
}

/// Whether the mass that was found from a tensor is thinner than a body can be. It
/// does not matter if the settings then give the moment a smallest value, as long
/// as it is not clearly below zero.
fn has_no_moment(mass: &MassProperties<f64>, settings: &Settings) -> bool {
    let Vec3 { x: largest, z: least, .. } = mass.principal;
    let is_negative = least < -LEAST * largest.max(1.0);
    least.is_nan() || least < LEAST && (settings.least_inertia <= 0.0 || is_negative)
}

fn from_inertial(context: &mut Context<'_, '_>, item: &Item<'_>) -> MassProperties<f64> {
    let Item { element, scope } = item;
    let settings = &context.sources[scope.source].settings;
    let report = &mut *context.report;
    let layers = Layers::only(*element);
    layers.require(&["pos", "mass"], report);
    let pose = scope.frame.then(Pose::read(&layers, settings, report));
    let mass = layers.number("mass", report).unwrap_or_default();
    let diagonal: Option<[f64; 3]> = layers.numbers("diaginertia", report);
    let Some([xx, yy, zz, xy, xz, yz]) = layers.numbers("fullinertia", report) else {
        let principal = Vec3::from_array(diagonal.unwrap_or_default());
        return MassProperties { mass, center: pose.position, principal, attitude: pose.attitude };
    };
    if diagonal.is_some() {
        report.error(*element, "only one of 'diaginertia' and 'fullinertia' can be given");
    }
    if attitude(&layers, settings, report).is_some() {
        report.error(*element, "'fullinertia' has its own axes, so no attitude can be given");
    }
    let found = from_tensor(mass, Vec3::ZERO, SymMat3 { xx, yy, zz, xy, xz, yz });
    if has_no_moment(&found, settings) {
        let text = "the inertia must have three principal moments above zero";
        report.error_at(*element, "fullinertia", text);
    }
    // The frames around it can still turn it.
    in_frame(&pose, found)
}

fn from_tensor(mass: f64, center: Vec3<f64>, tensor: SymMat3<f64>) -> MassProperties<f64> {
    let (principal, attitude) = principal_axes(tensor, 0.0);
    MassProperties { mass, center, principal, attitude }
}

/// Several masses as one. Together they must have some mass.
pub(super) fn sum(masses: &[MassProperties<f64>]) -> MassProperties<f64> {
    let mut mass = 0.0;
    let mut center = Vec3::ZERO;
    for part in masses {
        mass += part.mass;
        center += part.center * part.mass;
    }
    let center = center * (1.0 / mass);
    let mut tensor = SymMat3::ZERO;
    for part in masses {
        let offset = part.center - center;
        let far = SymMat3::diagonal(Vec3::splat(offset.dot(offset))) - SymMat3::outer(offset);
        tensor = tensor + part.tensor() + far * part.mass;
    }
    from_tensor(mass, center, tensor)
}

/// The same mass as seen from around a frame.
pub(super) fn in_frame(frame: &Pose, mass: MassProperties<f64>) -> MassProperties<f64> {
    let own = Pose { position: mass.center, attitude: mass.attitude };
    let Pose { position, attitude } = frame.then(own);
    MassProperties { center: position, attitude, ..mass }
}

/// The principal moments of a tensor, the largest first, and the attitude of
/// their axes. `tolerance` is how much of the largest number may stay beside the
/// diagonal.
///
/// Adapted from `mjuu_eig3`. When two moments are equal any axes across the third
/// one would do, but the inertia-box fluid model depends on them, so the choice
/// must be the same.
pub(super) fn principal_axes(tensor: SymMat3<f64>, tolerance: f64) -> (Vec3<f64>, Quat<f64>) {
    let SymMat3 { xx, yy, zz, xy, xz, yz } = tensor;
    let scale = [xx, yy, zz, xy, xz, yz].into_iter().fold(0.0, |most: f64, v| most.max(v.abs()));
    // About 16 roundings.
    let most_beside = scale * tolerance.max(4e-15);
    let about = |axis: usize, w: f64, value: f64| {
        let mut elements = [w, 0.0, 0.0, 0.0];
        elements[axis + 1] = value;
        Quat::from_array(elements)
    };

    let mut attitude = Quat::IDENTITY;
    let mut moments = [xx, yy, zz];
    // It ends after a few turns, but not if there are infinite numbers.
    for _ in 0..500 {
        let turned = tensor.rotated(attitude.to_matrix().transpose());
        moments = [turned.xx, turned.yy, turned.zz];
        let (xy, xz, yz) = (turned.xy.abs(), turned.xz.abs(), turned.yz.abs());
        // The largest number beside the diagonal, and the axis that removes it.
        let (row, column, axis, beside) = if xy > xz && xy > yz {
            (0, 1, 2, turned.xy)
        } else if xz > yz {
            (0, 2, 1, turned.xz)
        } else {
            (1, 2, 0, turned.yz)
        };
        if beside.abs() <= most_beside {
            break;
        }
        let ratio = (moments[column] - moments[row]) / (2.0 * beside);
        let root = (1.0 + ratio * ratio).sqrt();
        let tangent = if ratio >= 0.0 { 1.0 / (ratio + root) } else { -1.0 / (root - ratio) };
        let half = tangent / (1.0 + (1.0 + tangent * tangent).sqrt());
        let cosine = 1.0 / (1.0 + half * half).sqrt();
        let sine = if axis == 1 { half } else { -half } * cosine;
        attitude = (attitude * about(axis, cosine, sine)).normalized();
    }

    let same = scale * tolerance.max(SAME_MOMENT);
    for first in [0, 1, 0] {
        if moments[first] + same < moments[first + 1] {
            moments.swap(first, first + 1);
            let quarter = std::f64::consts::FRAC_1_SQRT_2;
            attitude = (attitude * about((first + 2) % 3, quarter, quarter)).normalized();
        }
    }
    (Vec3::from_array(moments), attitude)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn principal_axes_give_the_tensor_again() {
        let tensors = [
            SymMat3 { xx: 1.0, yy: 2.0, zz: 2.5, xy: 0.3, xz: -0.2, yz: 0.1 },
            SymMat3 { xx: 2.0, yy: 2.0, zz: 2.0, xy: 0.5, xz: 0.5, yz: 0.5 },
            SymMat3::diagonal(Vec3::new(1.0, 2.0, 3.0)),
            SymMat3::ZERO,
        ];
        for tensor in tensors {
            let (moments, attitude) = principal_axes(tensor, 0.0);
            assert!(moments.x >= moments.y - 1e-12 && moments.y >= moments.z - 1e-12);
            let again = SymMat3::diagonal(moments).rotated(attitude.to_matrix());
            let difference = (again - tensor).to_mat3();
            for row in [difference.x, difference.y, difference.z] {
                assert!(row.norm() < 1e-14, "{difference:?}");
            }
        }
        let broken = SymMat3 { xy: f64::INFINITY, ..SymMat3::ZERO };
        principal_axes(broken, 0.0);
    }
}
