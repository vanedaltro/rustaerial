use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BodyMotion, Forces, Integrator, Joint, JointKind, Model, StageInput, StageKind, Stages, State,
    StateError,
};

use crate::actuation::{Actuation, Drive};
use crate::rotors::{self, Rotors};
use crate::step::Memory;
use crate::tree::{Axis, Link};
use crate::{actuation, free, kinematics, tree};

/// Memory for the calculation of one copy, and its results.
///
/// It carries nothing from one call to the next, so one workspace can serve many
/// copies in turn.
#[derive(Clone, Debug)]
pub struct Workspace<T: Real> {
    pub(crate) bodies: Vec<BodyMotion<T>>,
    pub(crate) links: Vec<Link<T>>,
    pub(crate) axes: Vec<Axis<T>>,
    pub(crate) forces: Forces<T>,
    /// Inertia that acts on each velocity alone.
    pub(crate) added: Vec<T>,
    pub(crate) accelerations: Vec<T>,
    pub(crate) actuation: Actuation<T>,
    pub(crate) rotors: Rotors<T>,
    pub(crate) memory: Memory<T>,
}

impl<T: Real> Workspace<T> {
    /// Memory for this model.
    #[must_use]
    pub fn new(model: &Model<T>) -> Self {
        let (bodies, velocities) = (model.bodies().len(), model.velocity_count());
        Self {
            bodies: vec![BodyMotion::default(); bodies],
            links: vec![Link::default(); bodies],
            axes: vec![Axis::default(); velocities],
            forces: Forces::new(model),
            added: vec![T::ZERO; velocities],
            accelerations: vec![T::ZERO; velocities],
            actuation: Actuation::new(model),
            rotors: Rotors::new(model),
            memory: Memory::new(model),
        }
    }

    /// The motion of every body, by body number, from the last calculation.
    #[must_use]
    pub fn bodies(&self) -> &[BodyMotion<T>] {
        &self.bodies
    }

    /// The acceleration for each velocity from the last calculation. After
    /// [`forward()`] it is MuJoCo's `qacc`.
    #[must_use]
    pub fn accelerations(&self) -> &[T] {
        &self.accelerations
    }

    /// What an actuator did in the last calculation. For one that commands a rotor,
    /// this is what it did at the start of the step. `None` if there are fewer.
    #[must_use]
    pub fn actuator(&self, number: usize) -> Option<ActuatorMotion<T>> {
        let &Drive { length, velocity, force, .. } = self.actuation.drives.get(number)?;
        Some(ActuatorMotion { length, velocity, force })
    }

    /// How fast each activation changes, from the last calculation. MuJoCo's
    /// `act_dot`.
    #[must_use]
    pub fn activation_rates(&self) -> &[T] {
        &self.actuation.rates
    }

    /// How fast the speed of each rotor changes, from the last calculation: the
    /// mean over the step that begins in this state.
    #[must_use]
    pub fn rotor_accelerations(&self) -> &[T] {
        &self.rotors.accelerations
    }

    /// Checks that the state is of this model, and makes the workspace again if it
    /// is for a model of another size. [`evaluate`] needs both.
    pub(crate) fn fit(&mut self, model: &Model<T>, state: &State<T>) -> Result<(), StateError> {
        state.check(model)?;
        let sizes = (self.bodies.len(), self.axes.len(), self.memory.position_count());
        if sizes != (model.bodies().len(), model.velocity_count(), model.position_count())
            || self.actuation.sizes() != actuation::sizes_for(model)
            || self.rotors.sizes() != [model.rotors().len(), model.batteries().len()]
        {
            *self = Self::new(model);
        }
        Ok(())
    }
}

/// What an actuator does at one moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ActuatorMotion<T> {
    /// The position of its target times the gear, MuJoCo's `actuator_length`.
    pub length: T,
    /// How fast the length changes, MuJoCo's `actuator_velocity`.
    pub velocity: T,
    /// The force before the gear, MuJoCo's `actuator_force`.
    pub force: T,
}

/// The time over which damping acts implicitly. Zero makes it explicit.
///
/// With implicit damping, MuJoCo solves `(M + h D) a = f`, where `f` are the
/// forces at the start of the step ("Numerical integration" in the chapter
/// "Computation" of its documentation).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Implicit<T> {
    /// For [`Joint::damping`].
    pub joints: T,
    /// For the damping that force stages and actuators give, and for the gyroscopic forces of
    /// free bodies.
    pub stages: T,
}

impl<T: Real> Implicit<T> {
    pub const NONE: Self = Self { joints: T::ZERO, stages: T::ZERO };

    pub fn of_step(model: &Model<T>) -> Self {
        let time = model.options().timestep;
        match model.options().integrator {
            Integrator::Euler if !model.options().implicit_damping => Self::NONE,
            Integrator::Euler => Self { joints: time, stages: T::ZERO },
            Integrator::RungeKutta4 => Self::NONE,
            Integrator::ImplicitFast => Self { joints: time, stages: time },
        }
    }
}

/// Computes the motion of all bodies and the accelerations of all joints,
/// without changing the state. Rotors speed up as in a step from this state.
///
/// Allocates nothing, unless `workspace` was made for a model of another size:
/// then it is made again.
///
/// A state with infinite or NaN values gives such accelerations. Ask
/// [`State::is_finite`] for that.
///
/// # Errors
///
/// [`StateError::WrongSize`] if the state is of another model.
pub fn forward<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    evaluate(model, stages, state, workspace, Implicit::NONE, Moment::Start);
    Ok(())
}

/// Computes only the motion of all bodies, which [`Workspace::bodies`] then gives.
/// Much faster than [`forward()`]. The other results in the workspace mean nothing
/// afterwards.
///
/// # Errors
///
/// [`StateError::WrongSize`] if the state is of another model.
pub fn motion<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    move_bodies(model, state, workspace, is_free_body(model));
    Ok(())
}

/// Like [`forward()`], but gives the accelerations that a step of the model's
/// integrator multiplies with the timestep:
///
/// - [`Integrator::Euler`]: the damping of joints is implicit.
/// - [`Integrator::ImplicitFast`]: also the damping of force stages and
///   actuators, and the gyroscopic forces of standalone free bodies. A free body is standalone
///   if everything attached to it is fixed to it.
/// - [`Integrator::RungeKutta4`]: the same as `forward`, for one of its stages.
///
/// # Errors
///
/// [`StateError::WrongSize`] if the state is of another model.
pub fn step_accelerations<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    evaluate(model, stages, state, workspace, Implicit::of_step(model), Moment::Start);
    Ok(())
}

/// Whether the model is one free body and nothing else.
pub(crate) fn is_free_body<T: Real>(model: &Model<T>) -> bool {
    model.bodies().len() == 2 && matches!(model.joints(), [Joint { kind: JointKind::Free, .. }])
}

/// Which part of a step a calculation is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Moment {
    /// The start, where the rotors are moved on for the whole step.
    Start,
    /// A later one.
    Within,
}

/// Computes the accelerations at one moment of a step.
pub(crate) fn evaluate<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
    moment: Moment,
) {
    let shorter = is_free_body(model);
    evaluate_on_path(model, stages, state, workspace, implicit, moment, shorter);
}

/// Fills in the motion of all bodies.
pub(crate) fn move_bodies<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    shorter: bool,
) {
    if shorter {
        workspace.bodies[1] = kinematics::free_body(&state.positions, &state.velocities);
    } else {
        kinematics::tree(model, state, workspace);
    }
}

/// `shorter` chooses the path for a single free body.
pub(crate) fn evaluate_on_path<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
    moment: Moment,
    shorter: bool,
) {
    move_bodies(model, state, workspace, shorter);
    if moment == Moment::Start && !model.rotors().is_empty() {
        rotors::advance(model, stages, state, workspace, model.options().timestep);
    }
    let Workspace { bodies, forces, rotors, .. } = &mut *workspace;
    forces.reset(implicit.stages > T::ZERO);
    let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
    forces.add_applied(&input);
    // This saves time in models without actuators.
    let has_actuators = !model.actuators().is_empty();
    if has_actuators {
        stages.apply_some(..StageKind::Contact, &input, forces);
        actuation::apply(model, state, workspace);
        let Workspace { bodies, forces, rotors, .. } = &mut *workspace;
        let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
        stages.apply_some(StageKind::Contact.., &input, forces);
    } else {
        stages.apply(&input, forces);
    }
    add_joint_forces(model, state, workspace, implicit);
    if shorter {
        free::solve(model, state, workspace, implicit);
        return;
    }
    let couples = has_actuators && implicit.stages > T::ZERO;
    if couples {
        actuation::turn_balls(model, workspace, implicit.stages);
    }
    tree::solve(model, state, workspace, implicit);
    if couples {
        actuation::solve_chains(model, workspace, implicit.stages);
        actuation::turn_balls_back(model, workspace);
    }
}

/// Adds the springs and damping of joints to the forces, and collects what adds
/// inertia to single velocities.
fn add_joint_forces<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    let loads = workspace.forces.joints_mut();
    for joint in model.joints() {
        let velocities = joint.velocity..joint.velocity + joint.kind.velocities();
        for velocity in velocities.clone() {
            let load = &mut loads[velocity];
            load.force -= joint.damping * state.velocities[velocity];
            workspace.added[velocity] =
                joint.armature + implicit.joints * joint.damping + implicit.stages * load.damping;
        }
        if joint.stiffness != T::ZERO {
            let stretch = displacement(joint, &state.positions, model.spring_positions());
            for (load, stretch) in loads[velocities].iter_mut().zip(stretch) {
                load.force -= joint.stiffness * stretch;
            }
        }
    }
}

/// How far a joint is from the rest position of its spring, along each of its
/// velocities. For an attitude it is the shortest rotation vector, in body axes,
/// as in MuJoCo.
fn displacement<T: Real>(joint: &Joint<T>, positions: &[T], rest: &[T]) -> [T; 6] {
    let at = joint.position;
    let turn = |at| {
        let rest = kinematics::attitude(rest, at).conjugate();
        (rest * kinematics::attitude(positions, at)).rotation_vector()
    };
    let (first, second) = match joint.kind {
        JointKind::Free => {
            (kinematics::vector(positions, at) - kinematics::vector(rest, at), turn(at + 3))
        }
        JointKind::Ball => (turn(at), Vec3::ZERO),
        JointKind::Hinge | JointKind::Slide => {
            (Vec3::new(positions[at] - rest[at], T::ZERO, T::ZERO), Vec3::ZERO)
        }
    };
    let (Vec3 { x, y, z }, Vec3 { x: u, y: v, z: w }) = (first, second);
    [x, y, z, u, v, w]
}

/// How easily the joints and actuators of a model move in one pose: how much a
/// unit force accelerates what it acts on. One divided by this is the mass or
/// inertia that it feels. Reading a model needs it, for damping that is given
/// relative to that inertia.
#[derive(Clone, Debug)]
pub struct Mobility<'m, T: Real> {
    model: &'m Model<T>,
    state: &'m State<T>,
    workspace: Workspace<T>,
}

impl<'m, T: Real> Mobility<'m, T> {
    /// Looks at the pose of a state.
    ///
    /// # Errors
    ///
    /// [`StateError::WrongSize`] if the state is of another model.
    pub fn new(model: &'m Model<T>, state: &'m State<T>) -> Result<Self, StateError> {
        state.check(model)?;
        let mut workspace = Workspace::new(model);
        let stages = Stages::new();
        evaluate_on_path(
            model,
            &stages,
            state,
            &mut workspace,
            Implicit::NONE,
            Moment::Start,
            false,
        );
        Ok(Self { model, state, workspace })
    }

    /// That of a joint, the mean over its velocities. `None` if there are fewer
    /// joints.
    #[must_use]
    pub fn joint(&self, joint: usize) -> Option<T> {
        let joint = self.model.joints().get(joint)?;
        let velocities = joint.kind.velocities();
        let mut sum = T::ZERO;
        for at in 0..velocities {
            sum += self.of(&Drive::along(self.workspace.bodies(), joint, at));
        }
        Some(sum * T::from_f64([1.0, 1.0, 0.0, 1.0 / 3.0, 0.0, 0.0, 1.0 / 6.0][velocities]))
    }

    /// That of the length of an actuator. `None` if there are fewer actuators.
    #[must_use]
    pub fn actuator(&self, actuator: usize) -> Option<T> {
        let actuator = self.model.actuators().get(actuator)?;
        let bodies = self.workspace.bodies();
        Some(self.of(&Drive::of(self.model, actuator, self.state, bodies)))
    }

    fn of(&self, drive: &Drive<T>) -> T {
        tree::mobility(self.model, &self.workspace, drive)
    }
}
