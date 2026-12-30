use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BodyMotion, Forces, Integrator, Joint, JointKind, Model, StageInput, Stages, State, StateError,
};

use crate::step::Memory;
use crate::tree::{Axis, Link};
use crate::{free, kinematics, tree};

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

    /// Checks that the state is of this model, and makes the workspace again if it
    /// is for a model of another size. [`evaluate`] needs both.
    pub(crate) fn fit(&mut self, model: &Model<T>, state: &State<T>) -> Result<(), StateError> {
        state.check(model)?;
        let sizes = (self.bodies.len(), self.axes.len(), self.memory.position_count());
        if sizes != (model.bodies().len(), model.velocity_count(), model.position_count()) {
            *self = Self::new(model);
        }
        Ok(())
    }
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
    /// For the damping that force stages give, and for the gyroscopic forces of
    /// free bodies.
    pub stages: T,
}

impl<T: Real> Implicit<T> {
    pub const NONE: Self = Self { joints: T::ZERO, stages: T::ZERO };

    pub fn of_step(model: &Model<T>) -> Self {
        let time = model.options().timestep;
        match model.options().integrator {
            Integrator::Euler => Self { joints: time, stages: T::ZERO },
            Integrator::RungeKutta4 => Self::NONE,
            Integrator::ImplicitFast => Self { joints: time, stages: time },
        }
    }
}

/// Computes the motion of all bodies and the accelerations of all joints,
/// without changing the state.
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
    evaluate(model, stages, state, workspace, Implicit::NONE, is_free_body(model));
    Ok(())
}

/// Like [`forward()`], but gives the accelerations that a step of the model's
/// integrator multiplies with the timestep:
///
/// - [`Integrator::Euler`]: the damping of joints is implicit.
/// - [`Integrator::ImplicitFast`]: also the damping that force stages give, and
///   the gyroscopic forces of standalone free bodies. A free body is standalone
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
    evaluate(model, stages, state, workspace, Implicit::of_step(model), is_free_body(model));
    Ok(())
}

/// Whether the model is one free body and nothing else.
pub(crate) fn is_free_body<T: Real>(model: &Model<T>) -> bool {
    model.bodies().len() == 2 && matches!(model.joints(), [Joint { kind: JointKind::Free, .. }])
}

/// `shorter` chooses the path for a single free body.
pub(crate) fn evaluate<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
    shorter: bool,
) {
    if shorter {
        workspace.bodies[1] = kinematics::free_body(&state.positions, &state.velocities);
    } else {
        kinematics::tree(model, state, workspace);
    }
    let Workspace { bodies, forces, .. } = &mut *workspace;
    forces.reset(implicit.stages > T::ZERO);
    let input = StageInput { model, state, bodies };
    forces.add_applied(&input);
    stages.apply(&input, forces);
    add_joint_forces(model, state, workspace, implicit);
    if shorter {
        free::solve(model, state, workspace, implicit);
    } else {
        tree::solve(model, state, workspace, implicit);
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
