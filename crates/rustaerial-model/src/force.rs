use std::fmt::{self, Debug, Formatter};
use std::ops::RangeBounds;

use rustaerial_math::{Frame, Real, SpatialForce, SpatialMatrix, SpatialMotion, Vec3};

use crate::aircraft::AircraftWork;
use crate::{BatteryState, Model, RotorState, Sensor, State};

/// Where a body is and how it moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyMotion<T> {
    /// Its pose in the world.
    pub pose: Frame<T>,
    /// Its velocity, in body axes and about the body origin.
    pub velocity: SpatialMotion<T>,
}

/// At rest at the origin of the world.
impl<T: Real> Default for BodyMotion<T> {
    fn default() -> Self {
        Self { pose: Frame::IDENTITY, velocity: SpatialMotion::ZERO }
    }
}

impl<T: Real> BodyMotion<T> {
    /// The velocity, relative to the air, of a point of the body. Point and
    /// result are in body axes, `wind` is in world axes.
    #[inline]
    #[must_use]
    pub fn air_velocity(&self, point: Vec3<T>, wind: Vec3<T>) -> Vec3<T> {
        self.velocity.at_point(point) - self.pose.rotation.transpose_mul(wind)
    }
}

/// What a force stage may read: one copy at one moment.
///
/// The moment can lie within a step. `state` then holds the time, positions and
/// velocities of that moment, not those at the start of the step.
#[derive(Clone, Copy, Debug)]
pub struct StageInput<'a, T> {
    /// The model.
    pub model: &'a Model<T>,
    /// The state.
    pub state: &'a State<T>,
    /// The motion of every body that follows from the state, by body number.
    pub bodies: &'a [BodyMotion<T>],
    /// How fast the speed of every rotor changes during this step, in rad/s^2.
    pub rotor_accelerations: &'a [T],
}

/// The rotors and batteries at the end of a step, to fill in. They begin as those
/// at its start.
#[derive(Debug)]
pub struct RotorsMut<'a, T> {
    /// By the number of the rotor.
    pub rotors: &'a mut [RotorState<T>],
    /// By the number of the battery.
    pub batteries: &'a mut [BatteryState<T>],
}

/// The forces on one body, in body axes and about the body origin.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyLoad<T> {
    /// The sum of the forces.
    pub force: SpatialForce<T>,
    /// Minus the derivative of the force by the body's velocity. Drag makes it
    /// positive. The implicit integrator adds this times the step to the inertia
    /// of the body; the others ignore it. Lift and the like make it unsymmetric,
    /// which only a standalone free body can use: elsewhere the symmetric part
    /// counts.
    pub damping: SpatialMatrix<T>,
}

impl<T: Real> BodyLoad<T> {
    /// Adds a force that acts at a point, both in body axes.
    #[inline]
    pub fn add_force(&mut self, force: Vec3<T>, point: Vec3<T>) {
        self.force += SpatialForce::at_point(force, point);
    }

    /// Adds a torque in body axes.
    #[inline]
    pub fn add_torque(&mut self, torque: Vec3<T>) {
        self.force.angular += torque;
    }

    /// Adds a force that acts at a point, both in world axes. `pose` is that of
    /// the body.
    #[inline]
    pub fn add_world_force(&mut self, pose: &Frame<T>, force: Vec3<T>, point: Vec3<T>) {
        self.add_force(pose.rotation.transpose_mul(force), pose.point_to_child(point));
    }

    /// Adds a torque in world axes.
    #[inline]
    pub fn add_world_torque(&mut self, pose: &Frame<T>, torque: Vec3<T>) {
        self.add_torque(pose.rotation.transpose_mul(torque));
    }

    /// Adds a force, and its damping if there is one, from a frame fixed to the
    /// body, such as that of a wing. `frame` is the pose of that frame in the body.
    #[inline]
    pub fn add_from(
        &mut self,
        frame: &Frame<T>,
        force: SpatialForce<T>,
        damping: Option<&SpatialMatrix<T>>,
    ) {
        self.force += frame.force_to_parent(force);
        if let Some(damping) = damping {
            self.damping += frame.matrix_to_parent(damping);
        }
    }
}

/// The force along one velocity of a joint.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointLoad<T> {
    /// The sum of the forces.
    pub force: T,
    /// Minus the derivative of the force by this velocity.
    pub damping: T,
}

/// The sums of all forces on one copy, without gravity and without the damping,
/// springs and armature of the joints, which the dynamics add themselves.
#[derive(Clone, Debug, PartialEq)]
pub struct Forces<T> {
    bodies: Vec<BodyLoad<T>>,
    joints: Vec<JointLoad<T>>,
    aircraft: Vec<AircraftWork<T>>,
    wants_damping: bool,
}

impl<T: Real> Forces<T> {
    /// No forces, with space for this model.
    #[must_use]
    pub fn new(model: &Model<T>) -> Self {
        Self {
            bodies: vec![BodyLoad::default(); model.bodies().len()],
            joints: vec![JointLoad::default(); model.velocity_count()],
            aircraft: model.aircraft().iter().map(AircraftWork::new).collect(),
            wants_damping: false,
        }
    }

    /// Sets all forces to zero. `wants_damping` says whether the integrator will
    /// use the damping. Only then it is set to zero too, because it is much larger
    /// than the forces. Otherwise it means nothing.
    pub fn reset(&mut self, wants_damping: bool) {
        if wants_damping {
            self.bodies.fill(BodyLoad::default());
        } else {
            for load in &mut self.bodies {
                load.force = SpatialForce::ZERO;
            }
        }
        self.joints.fill(JointLoad::default());
        for work in &mut self.aircraft {
            work.reset();
        }
        self.wants_damping = wants_damping;
    }

    /// Whether a stage should also give the damping. If not, it can save the
    /// work.
    #[inline]
    #[must_use]
    pub fn wants_damping(&self) -> bool {
        self.wants_damping
    }

    /// The load of each body, by body number. What is added to body 0, the
    /// world, has no effect.
    #[inline]
    #[must_use]
    pub fn bodies(&self) -> &[BodyLoad<T>] {
        &self.bodies
    }

    /// The load of each body, to add to it.
    #[inline]
    pub fn bodies_mut(&mut self) -> &mut [BodyLoad<T>] {
        &mut self.bodies
    }

    /// What each aircraft computed, by its number.
    #[inline]
    #[must_use]
    pub fn aircraft(&self) -> &[AircraftWork<T>] {
        &self.aircraft
    }

    /// The memory of each aircraft, together with the load of each body.
    #[inline]
    pub fn aircraft_mut(&mut self) -> (&mut [AircraftWork<T>], &mut [BodyLoad<T>]) {
        (&mut self.aircraft, &mut self.bodies)
    }

    /// The load along each velocity.
    #[inline]
    #[must_use]
    pub fn joints(&self) -> &[JointLoad<T>] {
        &self.joints
    }

    /// The load along each velocity, to add to it.
    #[inline]
    pub fn joints_mut(&mut self) -> &mut [JointLoad<T>] {
        &mut self.joints
    }

    /// Adds the forces that the user wrote into the state.
    pub fn add_applied(&mut self, input: &StageInput<'_, T>) {
        let State { body_forces, joint_forces, masses, .. } = input.state;
        let bodies = body_forces.iter().zip(masses).zip(input.bodies);
        for (load, ((applied, mass), motion)) in self.bodies.iter_mut().zip(bodies) {
            let rotation = motion.pose.rotation;
            load.add_force(rotation.transpose_mul(applied.linear), mass.center);
            load.add_torque(rotation.transpose_mul(applied.angular));
        }
        for (load, applied) in self.joints.iter_mut().zip(joint_forces) {
            load.force += *applied;
        }
    }
}

/// Something that adds forces, such as air or a rotor.
///
/// A stage keeps nothing between calls: what belongs to a copy is in its
/// [`State`]. One stage therefore serves all copies and threads. It must not
/// allocate memory, and must add the same forces for the same input.
///
/// An integrator may call it several times in a step.
pub trait ForceStage<T: Real>: Send + Sync {
    /// Adds its forces to `forces`.
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>);

    /// Moves the rotors and batteries on by a step of this length, for a model that
    /// has some. An infinite length asks for the speeds that they reach in the end.
    /// `commands` has the force of its actuator for every rotor.
    ///
    /// This is called once in each step, before `apply`. Rotors need a method of
    /// their own, because small ones react much faster than a step.
    fn advance_rotors(
        &self,
        input: &StageInput<'_, T>,
        step: T,
        commands: &[T],
        next: &mut RotorsMut<'_, T>,
    ) {
        let _ = (input, step, commands, next);
    }

    /// Notes in `next`, the [`State::properties`] after this step, what the step after it
    /// needs from the start of this one. `forces` are what [`apply`](Self::apply) left, and
    /// `accelerations` what followed from all forces, one for each velocity.
    ///
    /// This is called once in each step of a model with aircraft. It returns whether this
    /// is the first step, for which nothing was noted yet. Then the start is computed again
    /// with what it noted.
    fn remember(
        &self,
        input: &StageInput<'_, T>,
        forces: &Forces<T>,
        accelerations: &[T],
        next: &mut [T],
    ) -> bool {
        let _ = (input, forces, accelerations, next);
        false
    }

    /// Runs the control systems of aircraft, which read and change their numbers in `next`, the
    /// [`State::properties`] of the step that comes. `input` is the motion that the last step
    /// reached, and `works` has the memory of each aircraft.
    ///
    /// This is called once at the end of each step of a model that has such systems, and twice
    /// at the start of a flight. `elapsed` is the time since the last call, zero at the start.
    /// If it is longer than a timestep, as for a steady state, one call stands for all this time,
    /// and every channel that is on runs.
    fn control(
        &self,
        input: &StageInput<'_, T>,
        works: &mut [AircraftWork<T>],
        elapsed: T,
        next: &mut [T],
    ) {
        let _ = (input, works, elapsed, next);
    }

    /// Notes in `next`, the [`State::properties`], what changes from step to step by itself, as it
    /// is in the end if the motion and everything else stay as they are, such as the speed of an
    /// engine of an aircraft. No step calls this: it is for steady states.
    fn settle(&self, input: &StageInput<'_, T>, next: &mut [T]) {
        let _ = (input, next);
    }

    /// Lets the [`Controller`](crate::Controller)s of the model give the control values for the
    /// step that begins. They also change what they remember in [`State::properties`]. This is
    /// only called for models that have some.
    fn steer(&self, model: &Model<T>, state: &mut State<T>) {
        let _ = (model, state);
    }

    /// Notes in `next`, the [`State::air`] after this step of the length `step`, how turbulence
    /// and the like go on. `next` begins as the numbers at the start of the step. This is called
    /// once in each step, after everything was computed at its start, if the model keeps such
    /// numbers.
    fn advance_air(&self, input: &StageInput<'_, T>, step: T, next: &mut [T]) {
        let _ = (input, step, next);
    }

    /// Writes the true values of a sensor if this stage knows them better than the
    /// dynamics, such as those of the air. Returns whether it did. Later stages and the
    /// dynamics are not asked then.
    fn measure(&self, input: &StageInput<'_, T>, sensor: &Sensor<T>, values: &mut [T]) -> bool {
        let _ = (input, sensor, values);
        false
    }
}

/// The place of a stage in the order, which is that of this list.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum StageKind {
    /// The simple fluid forces.
    Air,
    /// Wings, surfaces and aerodynamic tables.
    Aerodynamics,
    /// Rotors, motors and engines.
    Propulsion,
    /// Controllers. The [`Actuator`](crate::Actuator)s of the model come after
    /// the stages of this kind.
    Control,
    /// Contact with other bodies and the ground.
    Contact,
}

/// The force stages of a model, in their fixed order.
pub struct Stages<T> {
    list: Vec<(StageKind, Box<dyn ForceStage<T>>)>,
}

impl<T> Default for Stages<T> {
    fn default() -> Self {
        Self { list: Vec::new() }
    }
}

impl<T> Debug for Stages<T> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_list().entries(self.list.iter().map(|(kind, _)| kind)).finish()
    }
}

impl<T: Real> Stages<T> {
    /// No stages.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a stage at its place. Stages of one kind act in the order in which
    /// they were added.
    pub fn add(&mut self, kind: StageKind, stage: impl ForceStage<T> + 'static) {
        let place = self.list.partition_point(|(other, _)| *other <= kind);
        self.list.insert(place, (kind, Box::new(stage)));
    }

    /// Whether there are none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.list.is_empty()
    }

    /// Lets every stage add its forces.
    pub fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        self.apply_some(.., input, forces);
    }

    /// Lets every stage move the rotors and batteries on.
    pub fn advance_rotors(
        &self,
        input: &StageInput<'_, T>,
        step: T,
        commands: &[T],
        next: &mut RotorsMut<'_, T>,
    ) {
        for (_, stage) in &self.list {
            stage.advance_rotors(input, step, commands, next);
        }
    }

    /// Lets every stage note what the next step needs. Returns whether one of them wants the
    /// calculation again, see [`ForceStage::remember`].
    pub fn remember(
        &self,
        input: &StageInput<'_, T>,
        forces: &Forces<T>,
        accelerations: &[T],
        next: &mut [T],
    ) -> bool {
        self.list.iter().fold(false, |again, (_, stage)| {
            stage.remember(input, forces, accelerations, next) || again
        })
    }

    /// Lets every stage run its control systems, see [`ForceStage::control`].
    pub fn control(
        &self,
        input: &StageInput<'_, T>,
        works: &mut [AircraftWork<T>],
        elapsed: T,
        next: &mut [T],
    ) {
        for (_, stage) in &self.list {
            stage.control(input, works, elapsed, next);
        }
    }

    /// Lets every stage note where what it changes by itself ends, see [`ForceStage::settle`].
    pub fn settle(&self, input: &StageInput<'_, T>, next: &mut [T]) {
        for (_, stage) in &self.list {
            stage.settle(input, next);
        }
    }

    /// Lets every stage give control values, see [`ForceStage::steer`].
    pub fn steer(&self, model: &Model<T>, state: &mut State<T>) {
        for (_, stage) in &self.list {
            stage.steer(model, state);
        }
    }

    /// Lets every stage move what the copy keeps of the air on.
    pub fn advance_air(&self, input: &StageInput<'_, T>, step: T, next: &mut [T]) {
        for (_, stage) in &self.list {
            stage.advance_air(input, step, next);
        }
    }

    /// Lets the first stage that can do it write the true values of a sensor. Returns
    /// whether there was one.
    pub fn measure(&self, input: &StageInput<'_, T>, sensor: &Sensor<T>, values: &mut [T]) -> bool {
        self.list.iter().any(|(_, stage)| stage.measure(input, sensor, values))
    }

    /// Lets the stages of some kinds add their forces.
    pub fn apply_some(
        &self,
        kinds: impl RangeBounds<StageKind>,
        input: &StageInput<'_, T>,
        forces: &mut Forces<T>,
    ) {
        for (_, stage) in self.list.iter().filter(|(kind, _)| kinds.contains(kind)) {
            stage.apply(input, forces);
        }
    }
}
