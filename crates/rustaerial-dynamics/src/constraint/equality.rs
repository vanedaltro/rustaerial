//! The lines of equalities.
//!
//! Adapted from `mj_instantiateEquality`, `mj_Jdotv` and `diagApprox` in
//! `engine_core_constraint.c` and from `mj_rnePostConstraint` in `engine_core_smooth.c` of
//! MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{Frame, Mat3, Quat, Real, SpatialForce, Vec3};
use rustaerial_model::{
    BodyMotion, Equality, EqualityKind, HeldPlace, Model, Mount, Polynomial, State,
};

use super::Constraints;
use super::jacobian::{Column, unit_motion, visit_both};
use super::lines::{Hold, Lines, Source, Term};
use super::softness::Reaction;
use super::tendon;
use super::weights::Weights;
use crate::tendon::Tendons;
use crate::tree::{Axis, Link};

/// Calls `visit` for each equality with the number of its lines and their velocities.
pub(super) fn visit_possible<T: Real>(model: &Model<T>, visit: &mut impl FnMut(usize, &[usize])) {
    let mut velocities = Vec::new();
    for Equality { kind, .. } in model.equalities() {
        velocities.clear();
        match kind {
            EqualityKind::Connect(places) | EqualityKind::Weld { places, .. } => {
                visit_both(model, places.map(|place| place.body), |_, body, _| {
                    velocities.extend(body.velocities.clone().rev());
                });
            }
            EqualityKind::Joints { follower, leader, .. } => {
                let joints = [Some(*follower), *leader].into_iter().flatten();
                velocities.extend(joints.map(|joint| model.joints()[joint].velocity));
                velocities.sort_unstable_by(|a, b| b.cmp(a));
            }
            // `tendon` visits them.
            EqualityKind::Tendons { .. } => continue,
        }
        visit(kind.rows(), &velocities);
    }
}

/// What the equalities look at.
pub(super) struct Scene<'a, T: Real> {
    pub model: &'a Model<T>,
    pub state: &'a State<T>,
    pub bodies: &'a [BodyMotion<T>],
    pub links: &'a [Link<T>],
    pub axes: &'a [Axis<T>],
    pub tendons: &'a Tendons<T>,
    pub weights: &'a Weights<T>,
}

/// Adds the lines of all equalities that hold in this state.
// Most models have none, and then this should not be in the way of the rest.
#[inline(never)]
pub(super) fn add_equalities<T: Real>(scene: &Scene<'_, T>, lines: &mut Lines<T>) {
    let Scene { model, state, .. } = scene;
    for (number, equality) in model.equalities().iter().enumerate() {
        if !state.equalities[number] {
            continue;
        }
        let source = Source::Equality(number);
        match &equality.kind {
            EqualityKind::Connect(places) => {
                let places = held(places, &state.held_places[number]);
                scene.hold(source, equality, &places, None, lines);
            }
            EqualityKind::Weld { places, torque_scale } => {
                let places = held(places, &state.held_places[number]);
                scene.hold(source, equality, &places, Some(*torque_scale), lines);
            }
            EqualityKind::Joints { follower, leader, polynomial } => {
                scene.follow(source, equality, [Some(*follower), *leader], polynomial, lines);
            }
            EqualityKind::Tendons { follower, leader, polynomial } => {
                let what = (source, equality);
                let tied = (*follower, *leader, polynomial);
                tendon::follow(model, (scene.tendons, scene.weights), what, tied, lines);
            }
        }
    }
}

/// The places of an equality with the second one of this copy.
fn held<T: Real>([first, second]: &[Mount<T>; 2], own: &HeldPlace<T>) -> [Mount<T>; 2] {
    let HeldPlace { position, attitude } = *own;
    [*first, Mount { body: second.body, frame: Frame::new(attitude, position), attitude }]
}

/// Where a place is and how it moves, all in world axes.
struct Moving<T> {
    frame: Frame<T>,
    velocity: Vec3<T>,
    turning: Vec3<T>,
    /// The accelerations if no velocity changes. Both places have that of gravity, so it
    /// falls out of their difference.
    drift: Vec3<T>,
    turning_drift: Vec3<T>,
}

impl<T: Real> Scene<'_, T> {
    fn moving(&self, place: &Mount<T>) -> Moving<T> {
        let BodyMotion { pose, velocity } = &self.bodies[place.body];
        let (rotation, point) = (pose.rotation, place.frame.position);
        let rest = self.links[place.body].rest;
        let speed = velocity.at_point(point);
        Moving {
            frame: *pose * place.frame,
            velocity: rotation * speed,
            turning: rotation * velocity.angular,
            drift: rotation * (rest.at_point(point) + velocity.angular.cross(speed)),
            turning_drift: rotation * rest.angular,
        }
    }

    /// Adds the lines that hold two places together, along the axes of the world. With
    /// `scale` also those that hold their attitudes.
    fn hold(
        &self,
        source: Source,
        equality: &Equality<T>,
        places: &[Mount<T>; 2],
        scale: Option<T>,
        lines: &mut Lines<T>,
    ) {
        let [first, second] = places.each_ref().map(|place| self.moving(place));
        let turn = scale.map(|scale| Turn::new([&first.frame, &second.frame], scale));

        let error = first.frame.position - second.frame.position;
        let twist = turn.as_ref().map_or(Vec3::ZERO, Turn::error);
        let size = (error.dot(error) + twist.dot(twist)).sqrt();
        let reaction = Reaction::new(self.model, &equality.softness, size);

        // Only for the time of this call, so that the lines can be written meanwhile.
        let mut columns = std::mem::take(&mut lines.columns);
        columns.clear();
        self.add_columns(places, [first.frame.position, second.frame.position], &mut columns);
        let what = (source, Hold::Equal);
        let weight = |of: &[T]| of[places[0].body] + of[places[1].body];

        let speed = (first.velocity - second.velocity).to_array();
        let drift = (first.drift - second.drift).to_array();
        for (axis, error) in error.to_array().into_iter().enumerate() {
            let terms = columns
                .iter()
                .map(|&Column { velocity, motion }| Term { velocity, along: motion[axis] });
            let numbers = [error, speed[axis], drift[axis]];
            lines.add(what, &reaction, weight(&self.weights.bodies), numbers, terms);
        }
        if let Some(turn) = turn {
            for Column { motion: [.., x, y, z], .. } in &mut columns {
                [*x, *y, *z] = turn.changed(Vec3::new(*x, *y, *z)).to_array();
            }
            let speed = turn.changed(first.turning - second.turning).to_array();
            let drift = turn.drift(&first, &second).to_array();
            for (axis, error) in twist.to_array().into_iter().enumerate() {
                let terms = columns
                    .iter()
                    .map(|&Column { velocity, motion }| Term { velocity, along: motion[3 + axis] });
                let numbers = [error, speed[axis], drift[axis]];
                lines.add(what, &reaction, weight(&self.weights.turns), numbers, terms);
            }
        }
        lines.columns = columns;
    }

    /// Adds how each velocity moves the first place against the second, in world axes: along
    /// them, then about them. Contacts leave out what carries both bodies. Here it counts,
    /// because the two places can be apart, and then a turn moves them differently.
    fn add_columns(
        &self,
        places: &[Mount<T>; 2],
        points: [Vec3<T>; 2],
        columns: &mut Vec<Column<T>>,
    ) {
        let Self { model, bodies, axes, .. } = self;
        visit_both(model, places.each_ref().map(|place| place.body), |number, body, carries| {
            let pose = &bodies[number].pose;
            let [first, second] = points.map(|point| pose.point_to_child(point));
            for velocity in body.velocities.clone().rev() {
                let motion = unit_motion(model, body, pose.rotation, axes, velocity);
                let (along, about) = match carries {
                    [true, true] => (motion.angular.cross(first - second), Vec3::ZERO),
                    [true, false] => (motion.at_point(first), motion.angular),
                    _ => (-motion.at_point(second), -motion.angular),
                };
                let [x, y, z] = (pose.rotation * along).to_array();
                let [a, b, c] = (pose.rotation * about).to_array();
                columns.push(Column { velocity, motion: [x, y, z, a, b, c] });
            }
        });
    }

    /// Adds the line that lets a joint follow another one, or stay where it is.
    fn follow(
        &self,
        source: Source,
        equality: &Equality<T>,
        [follower, leader]: [Option<usize>; 2],
        polynomial: &Polynomial<T>,
        lines: &mut Lines<T>,
    ) {
        let Self { model, state, weights, .. } = self;
        let [own, other] = [follower, leader].map(|joint| {
            joint.map(|joint| {
                let joint = &model.joints()[joint];
                let (at, velocity) = (joint.position, joint.velocity);
                let moved = state.positions[at] - model.reference_positions()[at];
                (velocity, moved, state.velocities[velocity], weights.velocities[velocity])
            })
        });
        let Some((velocity, moved, speed, weight)) = own else { return };
        let one = Term { velocity, along: T::ONE };
        let (wanted, slope) = followed(polynomial, other.map(|(_, moved, ..)| moved));
        let error = moved - wanted;
        let reaction = Reaction::new(model, &equality.softness, error);
        let what = (source, Hold::Equal);
        let Some((velocity, _, other_speed, other_weight)) = other else {
            let numbers = [error, speed, T::ZERO];
            lines.add(what, &reaction, weight, numbers, std::iter::once(one));
            return;
        };
        let mut terms = [one, Term { velocity, along: -slope }];
        if terms[0].velocity < terms[1].velocity {
            terms.swap(0, 1);
        }
        // As in MuJoCo, the bend of the polynomial does not count as drift.
        let numbers = [error, speed - slope * other_speed, T::ZERO];
        lines.add(what, &reaction, weight + other_weight, numbers, terms.into_iter());
    }
}

/// Where a follower should be, and how much that changes with its leader, which has moved this
/// far from its reference.
pub(super) fn followed<T: Real>([a, b, c, d, e]: &Polynomial<T>, moved: Option<T>) -> (T, T) {
    let Some(x) = moved else { return (*a, T::ZERO) };
    let n = T::from_f64;
    let value = *a + x * (*b + x * (*c + x * (*d + x * *e)));
    let slope = *b + x * (n(2.0) * *c + x * (n(3.0) * *d + x * n(4.0) * *e));
    (value, slope)
}

/// How the first of two places is turned against the second, as the vector part of the
/// quaternion between them, times a scale. Which of the two quaternions it is makes no
/// difference, because the lines change their signs with it.
struct Turn<T> {
    /// From the axes of the first place to those of the second.
    between: Quat<T>,
    second: Mat3<T>,
    scale: T,
}

impl<T: Real> Turn<T> {
    fn new([first, second]: [&Frame<T>; 2], scale: T) -> Self {
        let between = Quat::from_matrix(second.rotation.transpose() * first.rotation);
        Self { between, second: second.rotation, scale }
    }

    fn error(&self) -> Vec3<T> {
        self.between.vector() * self.scale
    }

    /// How fast the error changes if the first place turns this fast against the second, in
    /// world axes.
    fn changed(&self, turning: Vec3<T>) -> Vec3<T> {
        let turning = self.second.transpose_mul(turning);
        let Quat { w, .. } = self.between;
        (turning * w + turning.cross(self.between.vector())) * (T::HALF * self.scale)
    }

    /// The acceleration of the error if no velocity changes.
    fn drift(&self, first: &Moving<T>, second: &Moving<T>) -> Vec3<T> {
        let turning = first.turning - second.turning;
        let bend = first.turning_drift - second.turning_drift + first.turning.cross(second.turning);
        let quarter = T::HALF * T::HALF * self.scale;
        self.changed(bend) - self.between.vector() * (quarter * turning.dot(turning))
    }

    /// The torque on the first body in world axes for these forces of the three lines. It is
    /// what turns [`changed`](Self::changed) around.
    fn torque(&self, forces: Vec3<T>) -> Vec3<T> {
        let Quat { w, .. } = self.between;
        self.second * (forces * w + self.between.vector().cross(forces)) * (T::HALF * self.scale)
    }
}

impl<T: Real> Constraints<T> {
    /// Calls `visit` for both bodies of each equality of places that holds now, with the
    /// place in the world, and the force on the body there in world axes. Needs the solution.
    pub fn visit_holding_forces(
        &self,
        model: &Model<T>,
        state: &State<T>,
        bodies: &[BodyMotion<T>],
        mut visit: impl FnMut(usize, Vec3<T>, SpatialForce<T>),
    ) {
        let mut lines = self.lines.list.iter();
        while let Some(line) = lines.next() {
            let Source::Equality(number) = line.source else { continue };
            let mut next = || lines.next().map_or(T::ZERO, |line| line.force);
            let (places, scale) = match &model.equalities()[number].kind {
                EqualityKind::Connect(places) => (places, None),
                EqualityKind::Weld { places, torque_scale } => (places, Some(*torque_scale)),
                EqualityKind::Joints { .. } | EqualityKind::Tendons { .. } => continue,
            };
            let places = held(places, &state.held_places[number]);
            let force = Vec3::new(line.force, next(), next());
            let [first, second] =
                places.each_ref().map(|place| bodies[place.body].pose * place.frame);
            let torque = scale.map_or(Vec3::ZERO, |scale| {
                let forces = Vec3::new(next(), next(), next());
                Turn::new([&first, &second], scale).torque(forces)
            });
            let push = SpatialForce::new(torque, force);
            visit(places[0].body, first.position, push);
            visit(places[1].body, second.position, -push);
        }
    }
}
