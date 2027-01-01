//! The constraints that are active at one moment, and what they cost.
//!
//! Adapted from `mj_instantiateFriction`, `mj_instantiateLimit`, `mj_diagApprox`,
//! `mj_makeImpedance`, `mj_referenceConstraint` and `mj_constraintUpdate` in
//! `engine_core_constraint.c` and from `primalConeFactor` in `engine_solver.c` of
//! MuJoCo 4.2.0, see THIRD-PARTY.md.

use std::ops::Range;

use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BodyMotion, Cone, ContactMode, Dimensions, Joint, JointKind, Limit, Model, State,
};

use super::jacobian::{Column, add_columns};
use super::softness::{Reaction, least_regularization, max};
use super::weights::Weights;
use crate::collision::{Contact, parameters};
use crate::kinematics::attitude;
use crate::tree::Axis;

/// What a constraint does at one error, `J a - r`. `V` is a number or six of them, and `M`
/// the matrix that belongs to it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Response<T, V, M> {
    pub cost: T,
    /// Minus the derivative of the cost.
    pub force: V,
    /// The second derivative. Where it jumps, that of one of the sides.
    pub curvature: M,
}

/// A constraint on a single number: an end of a joint's range, or friction loss.
#[derive(Clone, Copy, Debug)]
pub(super) struct Row<T> {
    /// The first velocity of the joint that it acts on.
    pub velocity: usize,
    /// How much each of the `count` velocities adds.
    pub along: [T; 3],
    pub count: usize,
    /// What is added to the acceleration to get the error, minus `r`.
    pub offset: T,
    /// One divided by the regularisation.
    pub stiffness: T,
    /// The largest force of friction loss, or `None` for a limit, which only pushes.
    pub most: Option<T>,
}

impl<T: Real> Row<T> {
    pub fn respond(&self, error: T) -> Response<T, T, T> {
        respond(self.stiffness, self.most, error)
    }
}

/// What a spring does that only pushes, or with `most` one that gives way at that force.
#[inline]
pub(super) fn respond<T: Real>(stiffness: T, most: Option<T>, error: T) -> Response<T, T, T> {
    let none = Response { cost: T::ZERO, force: T::ZERO, curvature: T::ZERO };
    match most {
        None if error >= T::ZERO => none,
        // The joint slides.
        Some(most) if stiffness * error.abs() >= most => {
            let cost = most * (error.abs() - T::HALF * most / stiffness);
            Response { cost, force: if error > T::ZERO { -most } else { most }, ..none }
        }
        _ => Response {
            cost: T::HALF * stiffness * error * error,
            force: -stiffness * error,
            curvature: stiffness,
        },
    }
}

/// The constraint of a contact.
#[derive(Clone, Debug)]
pub(super) struct Block<T> {
    /// Its number in the list of contacts.
    pub contact: usize,
    pub dimensions: usize,
    cone: Cone,
    /// Its columns in the list of all contacts.
    pub columns: Range<usize>,
    /// What is added to the accelerations in the axes of the contact to get the error,
    /// minus `r`: along the normal and the tangents, then about them.
    pub offset: [T; 6],
    /// One divided by the regularisation: of each edge of a pyramid, or of each axis.
    pub stiffness: [T; 6],
    pub friction: [T; 5],
    /// The friction of the cone in which all axes count the same.
    ratio: T,
}

/// That of a contact, in its axes.
pub(super) type ContactResponse<T> = Response<T, [T; 6], [[T; 6]; 6]>;

impl<T: Real> ContactResponse<T> {
    const NONE: Self = Self { cost: T::ZERO, force: [T::ZERO; 6], curvature: [[T::ZERO; 6]; 6] };
}

impl<T: Real> Block<T> {
    pub fn respond(&self, error: &[T; 6]) -> ContactResponse<T> {
        match self.cone {
            _ if self.dimensions == 1 => self.push(error, 1),
            Cone::Pyramidal => self.pyramid(error),
            Cone::Elliptic => self.ellipse(error),
        }
    }

    /// All axes as springs, if the shapes come closer.
    fn push(&self, error: &[T; 6], axes: usize) -> ContactResponse<T> {
        let mut all = ContactResponse::NONE;
        if error[0] < T::ZERO {
            for axis in 0..axes {
                all.force[axis] = -self.stiffness[axis] * error[axis];
                all.curvature[axis][axis] = self.stiffness[axis];
                all.cost += T::HALF * self.stiffness[axis] * error[axis] * error[axis];
            }
        }
        all
    }

    /// Each edge of the pyramid only pushes.
    fn pyramid(&self, error: &[T; 6]) -> ContactResponse<T> {
        let mut all = ContactResponse::NONE;
        let stiffness = self.stiffness[0];
        for axis in 1..self.dimensions {
            for friction in [self.friction[axis - 1], -self.friction[axis - 1]] {
                let error = error[0] + friction * error[axis];
                if error < T::ZERO {
                    let push = -stiffness * error;
                    all.force[0] += push;
                    all.force[axis] += friction * push;
                    all.cost -= T::HALF * push * error;
                    all.curvature[0][0] += stiffness;
                    all.curvature[0][axis] += friction * stiffness;
                    all.curvature[axis][0] += friction * stiffness;
                    all.curvature[axis][axis] += friction * friction * stiffness;
                }
            }
        }
        all
    }

    fn ellipse(&self, error: &[T; 6]) -> ContactResponse<T> {
        let ratio = self.ratio;
        // In these numbers the cone is round.
        let normal = error[0] * ratio;
        let mut across = [T::ZERO; 5];
        for axis in 1..self.dimensions {
            across[axis - 1] = error[axis] * self.friction[axis - 1];
        }
        let size = across.iter().fold(T::ZERO, |sum, value| sum + *value * *value).sqrt();
        if normal >= ratio * size {
            return ContactResponse::NONE;
        }
        if ratio * normal + size <= T::ZERO {
            return self.push(error, self.dimensions);
        }
        // It slides: the force is on the surface of the cone, and the cost is that of a
        // spring along `ray`.
        let stiffness = self.stiffness[0] / (T::ONE + ratio * ratio);
        let mut ray = [T::ONE; 6];
        for axis in 1..6 {
            ray[axis] = -across[axis - 1] / size * self.friction[axis - 1];
        }
        let distance = error[0] - size;
        // The ray turns with the direction in which the contact slides.
        let turning = -stiffness * distance / size;
        let mut all = ContactResponse::NONE;
        all.cost = T::HALF * stiffness * distance * distance;
        for i in 0..self.dimensions {
            all.force[i] = -stiffness * distance * ray[i];
            for j in 0..self.dimensions {
                let mut curvature =
                    (stiffness - if i > 0 && j > 0 { turning } else { T::ZERO }) * ray[i] * ray[j];
                if i == j && i > 0 {
                    curvature += turning * self.friction[i - 1] * self.friction[i - 1];
                }
                all.curvature[i][j] = curvature;
            }
        }
        all
    }
}

pub(super) fn add_friction_losses<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    weights: &Weights<T>,
    rows: &mut Vec<Row<T>>,
) {
    for held in model.friction_losses() {
        let joint = &model.joints()[held.joint];
        let reaction = Reaction::new(model, &held.loss.softness, T::ZERO);
        for velocity in joint.velocity..joint.velocity + joint.kind.velocities() {
            let weight = weights.velocities[velocity];
            rows.push(Row {
                velocity,
                along: [T::ONE, T::ZERO, T::ZERO],
                count: 1,
                offset: reaction.damping * state.velocities[velocity],
                stiffness: T::ONE / reaction.regularization(weight),
                most: Some(held.loss.force),
            });
        }
    }
}

/// An end of the range of a joint.
#[derive(Clone, Copy, Debug)]
pub(super) struct End<T> {
    /// The distance to it, minus the margin. It pushes if this is below zero.
    pub error: T,
    /// How much each of the `count` velocities of the joint changes that distance.
    along: [T; 3],
    count: usize,
}

impl<T: Real> End<T> {
    /// Whether it acts. Values that are not a number count too, so that the step fails.
    pub fn is_active(&self) -> bool {
        let is_away = self.error >= T::ZERO;
        !is_away
    }

    /// How fast the distance changes with the velocities of the state.
    pub fn speed(&self, joint: &Joint<T>, state: &State<T>) -> T {
        let velocities = &state.velocities[joint.velocity..][..self.count];
        velocities.iter().zip(self.along).fold(T::ZERO, |sum, (&v, along)| sum + v * along)
    }
}

/// The ends of the range of a joint, the lower one first. A ball joint has only one.
pub(super) fn ends<T: Real>(
    joint: &Joint<T>,
    limit: &Limit<T>,
    state: &State<T>,
) -> [Option<End<T>>; 2] {
    let end = |distance: T, along: [T; 3], count| {
        Some(End { error: distance - limit.margin, along, count })
    };
    let (zero, one) = (T::ZERO, T::ONE);
    if joint.kind == JointKind::Ball {
        let turn = attitude(&state.positions, joint.position).rotation_vector();
        let angle = turn.norm();
        // Without a turn there is no direction, and also no limit.
        let axis = if angle > zero { turn * (one / angle) } else { Vec3::ZERO };
        let most = max(limit.range.lower, limit.range.upper);
        return [end(most - angle, (-axis).to_array(), 3), None];
    }
    let position = state.positions[joint.position];
    [
        end(position - limit.range.lower, [one, zero, zero], 1),
        end(limit.range.upper - position, [-one, zero, zero], 1),
    ]
}

pub(super) fn add_limits<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    weights: &Weights<T>,
    rows: &mut Vec<Row<T>>,
) {
    for limited in model.limits() {
        let joint = &model.joints()[limited.joint];
        let limit = &limited.limit;
        for end in ends(joint, limit, state).into_iter().flatten().filter(End::is_active) {
            let End { error, along, count } = end;
            let reaction = Reaction::new(model, &limit.softness, error);
            let speed = end.speed(joint, state);
            let weight = weights.velocities[joint.velocity];
            rows.push(Row {
                velocity: joint.velocity,
                along,
                count,
                offset: reaction.damping * speed + reaction.stiffness * error,
                stiffness: T::ONE / reaction.regularization(weight),
                most: None,
            });
        }
    }
}

pub(super) fn add_contacts<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    axes: &[Axis<T>],
    contacts: &[Contact<T>],
    weights: &Weights<T>,
    blocks: &mut Vec<Block<T>>,
    columns: &mut Vec<Column<T>>,
) {
    let options = &model.options().constraints;
    if options.contact != ContactMode::Solve {
        return;
    }
    for (number, contact) in contacts.iter().enumerate() {
        let parameters = parameters(model, contact.pair);
        let [a, b] = contact.bodies;
        // Two bodies that move together feel nothing.
        if contact.distance >= parameters.margin || weights.carriers[a] == weights.carriers[b] {
            continue;
        }
        let error = contact.distance - parameters.margin;
        let reaction = Reaction::new(model, &parameters.softness, error);
        let speeds = relative_velocity(contact, bodies);
        let friction = parameters.friction;
        let slide = friction[0];
        let moving = weights.bodies[a] + weights.bodies[b];
        let is_pyramid = options.cone == Cone::Pyramidal;
        let is_smooth = parameters.dimensions == Dimensions::Frictionless;

        let damping = if is_pyramid {
            reaction.damping
        } else {
            let own = parameters.friction_reference;
            reaction.friction_damping(model, own, &parameters.softness)
        };
        let mut offset = speeds.map(|speed| damping * speed);
        offset[0] = reaction.damping * speeds[0] + reaction.stiffness * error;

        let weight =
            if is_pyramid && !is_smooth { moving + slide * slide * moving } else { moving };
        let normal = reaction.regularization(weight);
        let least = least_regularization(moving);
        let dimensions = parameters.dimensions.count();
        // The softness across the normal, for the first tangent.
        let mut across = normal / options.friction_ratio;
        if !is_pyramid {
            // For a tangent with more friction it is less.
            let most = friction[..dimensions - 1].iter().fold(slide, |most, own| max(most, *own));
            across = max(across, least * (most / slide) * (most / slide));
        }
        let ratio = slide * (across / normal).sqrt();
        let stiffness = if is_smooth {
            [T::ONE / normal; 6]
        } else if is_pyramid {
            // All edges push along the normal, so together they are that much harder.
            let least = friction[..dimensions - 1].iter().fold(T::ZERO, |sum, _| sum + least);
            [T::ONE / (T::TWO * max(ratio * ratio * normal, least)); 6]
        } else {
            std::array::from_fn(|axis| {
                if axis == 0 {
                    return T::ONE / normal;
                }
                // All axes slide at the same time.
                let own = friction[axis - 1];
                own * own / (across * slide * slide)
            })
        };
        let first = columns.len();
        add_columns(model, bodies, axes, contact, columns);
        blocks.push(Block {
            contact: number,
            columns: first..columns.len(),
            dimensions,
            cone: options.cone,
            offset,
            stiffness,
            friction,
            ratio,
        });
    }
}

/// The velocity of the second body of a contact against the first, in the axes of the
/// contact: along them, and then about them.
pub(crate) fn relative_velocity<T: Real>(contact: &Contact<T>, bodies: &[BodyMotion<T>]) -> [T; 6] {
    let [first, second] = contact.bodies.map(|body| {
        let BodyMotion { pose, velocity } = &bodies[body];
        let point = pose.point_to_child(contact.position);
        (pose.rotation * velocity.at_point(point), pose.rotation * velocity.angular)
    });
    let along = (contact.frame * (second.0 - first.0)).to_array();
    let about = (contact.frame * (second.1 - first.1)).to_array();
    [along[0], along[1], along[2], about[0], about[1], about[2]]
}
