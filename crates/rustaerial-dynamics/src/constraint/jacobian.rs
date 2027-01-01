//! How the velocities of the joints move the shapes of a contact against each other, and
//! the mass matrix.

use std::ops::Range;

use rustaerial_math::{Mat3, Real, SpatialInertia, SpatialMotion, Vec3};
use rustaerial_model::{Body, BodyMotion, ContactMode, JointKind, Model, State};

use super::lines::{Size, visit_possible};
use super::matrix::Layout;
use crate::collision::Contact;
use crate::kinematics::free_motion;
use crate::tendon::{Carriers, Tendons};
use crate::tree::{Axis, Link};

/// What one velocity does to a contact: a column of its Jacobian.
#[derive(Clone, Copy, Debug)]
pub(super) struct Column<T> {
    pub velocity: usize,
    /// How much the second shape moves against the first, in the axes of the contact:
    /// along them, then about them.
    pub motion: [T; 6],
}

/// Calls `visit` for each body that moves the two against each other, with 0 or 1 for the
/// one that it carries. Those with larger numbers come first. What carries both is left
/// out, because it moves them alike.
fn visit_carriers<T: Real>(
    model: &Model<T>,
    [mut a, mut b]: [usize; 2],
    mut visit: impl FnMut(usize, &Body<T>, usize),
) {
    while a != b {
        let (side, at) = if a > b { (0, &mut a) } else { (1, &mut b) };
        let body = &model.bodies()[*at];
        visit(*at, body, side);
        *at = body.parent;
    }
}

/// Calls `visit` for each body that carries one of the two or both, and says which. Those with
/// larger numbers come first.
pub(super) fn visit_both<T: Real>(
    model: &Model<T>,
    mut ends: [usize; 2],
    mut visit: impl FnMut(usize, &Body<T>, [bool; 2]),
) {
    loop {
        let at = ends[0].max(ends[1]);
        if at == 0 {
            return;
        }
        let body = &model.bodies()[at];
        let carries = ends.map(|end| end == at);
        visit(at, body, carries);
        ends = ends.map(|end| if end == at { body.parent } else { end });
    }
}

/// How a unit velocity moves its body, in the axes of the body.
pub(super) fn unit_motion<T: Real>(
    model: &Model<T>,
    body: &Body<T>,
    rotation: Mat3<T>,
    axes: &[Axis<T>],
    velocity: usize,
) -> SpatialMotion<T> {
    let joint = &model.joints()[body.joints.start];
    if joint.kind == JointKind::Free {
        let mut unit = [T::ZERO; 6];
        unit[velocity - joint.velocity] = T::ONE;
        return free_motion(rotation, &unit);
    }
    axes[velocity].motion
}

/// Adds the columns of a contact, those of larger velocities first.
pub(super) fn add_columns<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    axes: &[Axis<T>],
    contact: &Contact<T>,
    columns: &mut Vec<Column<T>>,
) {
    visit_carriers(model, contact.bodies, |number, body, side| {
        if body.velocities.is_empty() {
            return;
        }
        let pose = &bodies[number].pose;
        let point = pose.point_to_child(contact.position);
        let sign = if side == 0 { -T::ONE } else { T::ONE };
        for velocity in body.velocities.clone().rev() {
            let motion = unit_motion(model, body, pose.rotation, axes, velocity);
            let turn = |v: Vec3<T>| contact.frame * (pose.rotation * v) * sign;
            let (along, about) = (turn(motion.at_point(point)), turn(motion.angular));
            let motion = [along.x, along.y, along.z, about.x, about.y, about.z];
            columns.push(Column { velocity, motion });
        }
    });
}

/// Which velocities can be coupled in a model.
#[derive(Clone, Debug, Default)]
pub(super) struct Couplings {
    /// The last velocity that each is coupled with by the masses.
    pub by_mass: Vec<usize>,
    /// The same with all contacts that are possible.
    pub widest: Vec<usize>,
    /// The most columns that a contact can have.
    pub columns: usize,
    /// How much memory the lines need.
    pub lines: Size,
}

impl Couplings {
    pub fn new<T: Real>(model: &Model<T>) -> Self {
        let mut by_mass: Vec<usize> = (0..model.velocity_count()).collect();
        // The last velocity of each body and of all that hangs on it.
        let mut ends = vec![0; model.bodies().len()];
        for (number, body) in model.bodies().iter().enumerate().skip(1).rev() {
            for velocity in body.velocities.clone() {
                ends[number] = ends[number].max(velocity);
                by_mass[velocity] = ends[number].max(body.velocities.end - 1);
            }
            ends[body.parent] = ends[body.parent].max(ends[number]);
        }
        // The armature of a tendon is part of the mass matrix.
        let mut carriers = Carriers::new(model);
        let mut moved = Vec::new();
        for (number, tendon) in model.tendons().iter().enumerate() {
            if tendon.armature != T::ZERO {
                moved.clear();
                carriers.add_velocities(model, number, &mut moved);
                let mut last = None;
                for &velocity in &moved {
                    couple(&mut by_mass, velocity..velocity + 1, &mut last);
                }
            }
        }
        let (mut widest, mut columns) = (by_mass.clone(), 0);
        if model.options().constraints.contact == ContactMode::Solve {
            for pair in model.shape_pairs() {
                let bodies = pair.shapes.map(|shape| model.shapes()[shape].body);
                let mut last = None;
                let mut count = 0;
                visit_carriers(model, bodies, |_, body, _| {
                    count += body.velocities.len();
                    couple(&mut widest, body.velocities.clone(), &mut last);
                });
                columns = columns.max(count);
            }
        }
        let mut lines = Size::default();
        visit_possible(model, |count, velocities| {
            lines.add(count, velocities.len());
            let mut last = None;
            for &velocity in velocities {
                couple(&mut widest, velocity..velocity + 1, &mut last);
            }
        });
        Self { by_mass, widest, columns, lines }
    }
}

/// Couples velocities with the last one of a contact, which is the first that comes here.
pub(super) fn couple(coupled: &mut [usize], velocities: Range<usize>, last: &mut Option<usize>) {
    if velocities.is_empty() {
        return;
    }
    let last = *last.get_or_insert(velocities.end - 1);
    for own in &mut coupled[velocities] {
        *own = last.max(*own);
    }
}

/// Fills in the mass matrix with the method of composite rigid bodies (RBDA section 6.2).
/// `added` is the inertia that acts on each velocity alone, and `whole` is memory for the
/// inertia of each body with all that hangs on it.
#[allow(clippy::too_many_arguments, reason = "these are the parts of a workspace")]
pub(super) fn fill_mass_matrix<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    links: &[Link<T>],
    axes: &[Axis<T>],
    added: &[T],
    whole: &mut [SpatialInertia<T>],
    layout: &Layout,
    matrix: &mut [T],
) {
    matrix.fill(T::ZERO);
    for (whole, mass) in whole.iter_mut().zip(&state.masses) {
        *whole = mass.rigid_inertia().into();
    }
    for (number, body) in model.bodies().iter().enumerate().skip(1).rev() {
        for column in body.velocities.clone() {
            let motion = unit_motion(model, body, bodies[number].pose.rotation, axes, column);
            // What a unit acceleration needs, here and then at each carrier.
            let mut force = whole[number] * motion;
            let (mut at, mut carrier) = (number, body);
            while at != 0 {
                for row in carrier.velocities.clone().take_while(|row| *row <= column) {
                    let rotation = bodies[at].pose.rotation;
                    let motion = unit_motion(model, carrier, rotation, axes, row);
                    matrix[layout.at(row, column)] = motion.dot(force);
                }
                force = links[at].frame.force_to_parent(force);
                at = carrier.parent;
                carrier = &model.bodies()[at];
            }
            matrix[layout.at(column, column)] += added[column];
        }
        if body.parent != 0 {
            let passed = links[number].frame.inertia_to_parent(&whole[number]);
            whole[body.parent] += passed;
        }
    }
}

/// Adds the armature of tendons to the mass matrix.
#[inline(never)]
pub(super) fn add_armature<T: Real>(
    model: &Model<T>,
    tendons: &Tendons<T>,
    layout: &Layout,
    matrix: &mut [T],
) {
    for (number, tendon) in model.tendons().iter().enumerate() {
        if tendon.armature == T::ZERO {
            continue;
        }
        let terms = tendons.terms(number);
        for (at, column) in terms.iter().enumerate() {
            for row in &terms[at..] {
                matrix[layout.at(row.velocity, column.velocity)] +=
                    tendon.armature * row.along * column.along;
            }
        }
    }
}
