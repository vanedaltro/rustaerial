//! What is impossible in the description of a shape, pair or limit.

use rustaerial_math::{MINIMUM, Real};

use super::{
    ConstraintOptions, ContactParameters, FrictionLoss, HeightFieldSpec, Limit, PairSpec,
    ShapeSpec, Softness, Solid, Visibility, most_contacts_between,
};
use crate::builder::{fits, fits_and_not_negative, is_attitude};
use crate::{JointKind, Range};

type Check = Result<(), &'static str>;

/// The most contacts of a copy at one moment that a user can ask for.
const MOST_CONTACTS: usize = 1 << 20;

pub(crate) fn check_options<T: Real>(options: &ConstraintOptions<f64>) -> Check {
    let o = options;
    if !fits::<T>(&[o.friction_ratio]) || o.friction_ratio <= MINIMUM {
        return Err("the friction ratio must be finite and above zero");
    }
    if !fits_and_not_negative::<T>(&[o.tolerance, o.line_tolerance, o.convex_tolerance]) {
        return Err("tolerances must be finite and not negative");
    }
    if o.contact_capacity.is_some_and(|most| most == 0 || most > MOST_CONTACTS) {
        return Err("the most contacts must be from 1 to 1048576");
    }
    if let Some(replace) = o.replace {
        if !fits::<T>(&[replace.margin]) {
            return Err("the margin for all contacts must be finite");
        }
        check_friction::<T>(&replace.friction)?;
        check_softness::<T>(&replace.softness)?;
    }
    Ok(())
}

/// Checks a shape without its name. `is_moving` says whether its body can move, and
/// `meshes` and `fields` are how many there are.
pub(crate) fn check_shape<T: Real>(
    shape: &ShapeSpec,
    is_moving: bool,
    meshes: usize,
    fields: usize,
) -> Check {
    if !fits::<T>(&shape.position.to_array()) {
        return Err("position must be finite");
    }
    if !is_attitude(shape.attitude) {
        return Err("attitude must be finite and not zero");
    }
    if is_moving && shape.solid == Solid::Plane {
        return Err("a plane is only possible on a body that cannot move");
    }
    check_solid::<T>(shape.solid, meshes, fields)?;
    if let Visibility::Within(lengths) = shape.visibility
        && !fits_and_not_negative::<T>(&lengths)
    {
        return Err("the part that rays see must be finite and not negative");
    }
    check_friction::<T>(&shape.friction)?;
    check_softness::<T>(&shape.softness)?;
    check_distances::<T>(shape.margin, shape.gap)
}

/// Checks the size of a shape or zone.
pub(crate) fn check_solid<T: Real>(solid: Solid, meshes: usize, fields: usize) -> Check {
    let sizes = match solid {
        Solid::HeightField(field) if field >= fields => {
            return Err("there is no such height field");
        }
        Solid::Mesh(mesh) if mesh >= meshes => return Err("there is no such convex mesh"),
        Solid::Plane | Solid::HeightField(_) | Solid::Mesh(_) => vec![],
        Solid::Sphere { radius } => vec![radius],
        Solid::Capsule { radius, half_length } | Solid::Cylinder { radius, half_length } => {
            vec![radius, half_length]
        }
        Solid::Ellipsoid { semi_axes: size } | Solid::Box { half_lengths: size } => {
            size.to_array().to_vec()
        }
    };
    if !fits::<T>(&sizes) || sizes.iter().any(|&size| T::from_f64(size) <= T::ZERO) {
        return Err("sizes must be finite and above zero");
    }
    Ok(())
}

/// Checks an explicit pair without its name.
pub(crate) fn check_pair<T: Real>(pair: &PairSpec, shapes: &[ShapeSpec]) -> Check {
    let [a, b] = pair.shapes;
    let (Some(first), Some(second)) = (shapes.get(a), shapes.get(b)) else {
        return Err("there is no such shape");
    };
    if a == b {
        return Err("a shape cannot touch itself");
    }
    if most_contacts_between(first.solid.form(), second.solid.form(), true) == 0 {
        return Err("planes and height fields cannot touch each other");
    }
    let ContactParameters { friction, softness, friction_reference, margin, gap, .. } =
        &pair.parameters;
    check_friction::<T>(friction)?;
    check_softness::<T>(softness)?;
    if !fits::<T>(friction_reference) {
        return Err("softness must be finite");
    }
    check_distances::<T>(*margin, *gap)
}

/// Checks two bodies that may not touch, by their handles.
pub(crate) fn check_exclusion(exclusion: [usize; 2], bodies: usize) -> Check {
    if exclusion.into_iter().any(|body| body > bodies) {
        return Err("there is no such body");
    }
    Ok(())
}

pub(crate) fn check_field<T: Real>(field: &HeightFieldSpec) -> Check {
    let HeightFieldSpec { rows, columns, half_lengths: [x, y], depth, heights } = field;
    if *rows < 2 || *columns < 2 {
        return Err("a height field needs at least two rows and two columns");
    }
    if rows.checked_mul(*columns) != Some(heights.len()) {
        return Err("there must be one height for each row and column");
    }
    let sizes = [*x, *y, *depth];
    if !fits::<T>(&sizes) || sizes.iter().any(|&size| T::from_f64(size) <= T::ZERO) {
        return Err("sizes must be finite and above zero");
    }
    if !fits_and_not_negative::<T>(heights) {
        return Err("heights must be finite and not negative");
    }
    Ok(())
}

pub(crate) fn check_limit<T: Real>(limit: &Limit<f64>, kind: JointKind) -> Check {
    if kind == JointKind::Free {
        return Err("a free joint cannot have limits");
    }
    let Range { lower, upper } = limit.range.cast::<T>();
    if !(lower.is_finite() && upper.is_finite() && lower < upper) {
        return Err("the limits must be finite and go from a smaller to a larger number");
    }
    if !fits::<T>(&[limit.margin]) {
        return Err("the margin of the limits must be finite");
    }
    check_softness::<T>(&limit.softness)
}

pub(crate) fn check_friction_loss<T: Real>(loss: &FrictionLoss<f64>) -> Check {
    if !fits_and_not_negative::<T>(&[loss.force]) {
        return Err("friction loss must be finite and not negative");
    }
    check_softness::<T>(&loss.softness)
}

fn check_friction<T: Real>(friction: &[f64]) -> Check {
    if fits_and_not_negative::<T>(friction) {
        Ok(())
    } else {
        Err("friction must be finite and not negative")
    }
}

pub(crate) fn check_softness<T: Real>(softness: &Softness<f64>) -> Check {
    if fits::<T>(&softness.reference) && fits::<T>(&softness.impedance) {
        Ok(())
    } else {
        Err("softness must be finite")
    }
}

fn check_distances<T: Real>(margin: f64, gap: f64) -> Check {
    if fits::<T>(&[margin, gap]) { Ok(()) } else { Err("margin and gap must be finite") }
}
