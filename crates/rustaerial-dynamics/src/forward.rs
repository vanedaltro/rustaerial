use rustaerial_math::{Real, SpatialForce, Vec3};
use rustaerial_model::aircraft::AircraftWork;
use rustaerial_model::{
    BodyLoad, BodyMotion, ConstraintRecord, Forces, Integrator, Joint, JointKind, Model,
    StageInput, StageKind, Stages, State, StateError, Target,
};

use crate::actuation::{Actuation, Drive, turning};
use crate::collision::{Contact, Contacts};
use crate::constraint::{self, Constraints};
use crate::rotors::{self, Rotors};
use crate::sensors::Sensors;
use crate::step::Memory;
use crate::tendon::{TendonMotion, Tendons};
use crate::tree::{Axis, Link};
use crate::{actuation, free, kinematics, tendon, tree};

/// Memory for the calculation of one copy, and its results.
///
/// It carries nothing from one call to the next, so one workspace can serve many
/// copies in turn. A clone gives the same results, but may allocate in its first
/// calculations.
#[derive(Clone, Debug)]
pub struct Workspace<T: Real> {
    /// Which model it is for, see [`Model::id`].
    model: u64,
    pub(crate) bodies: Vec<BodyMotion<T>>,
    pub(crate) links: Vec<Link<T>>,
    pub(crate) axes: Vec<Axis<T>>,
    pub(crate) forces: Forces<T>,
    /// Inertia that acts on each velocity alone.
    pub(crate) added: Vec<T>,
    pub(crate) accelerations: Vec<T>,
    pub(crate) tendons: Tendons<T>,
    pub(crate) actuation: Actuation<T>,
    pub(crate) rotors: Rotors<T>,
    pub(crate) contacts: Contacts<T>,
    pub(crate) constraints: Constraints<T>,
    /// What to remember of the step so far.
    pub(crate) record: ConstraintRecord,
    pub(crate) memory: Memory<T>,
    pub(crate) sensors: Sensors<T>,
}

impl<T: Real> Workspace<T> {
    /// Memory for this model.
    #[must_use]
    pub fn new(model: &Model<T>) -> Self {
        Self {
            contacts: Contacts::new(model),
            constraints: Constraints::new(model),
            ..Self::without_contact(model)
        }
    }

    /// About how many bytes [`new`](Self::new) takes for this model, without taking them.
    /// A small file can ask for a model that needs very many: each contact has a part for
    /// each velocity that moves it, and velocities that can meet have a common matrix.
    #[must_use]
    pub fn bytes_for(model: &Model<T>) -> usize {
        let each = |count: usize, size: usize| count.saturating_mul(size);
        let (bodies, velocities) = (model.bodies().len(), model.velocity_count());
        let one = size_of::<BodyMotion<T>>() + size_of::<Link<T>>();
        let registers = model.aircraft().iter().map(|aircraft| aircraft.registers).sum();
        // The other lists have a few numbers for each.
        let few = 32 * size_of::<T>();
        [
            each(bodies, one + 2 * few),
            each(velocities, size_of::<Axis<T>>() + few),
            each(model.actuators().len(), 2 * few),
            each(model.rotors().len(), few),
            // Each register can also have a program that fills it, and a load.
            each(registers, few),
            each(model.air().start.len(), size_of::<T>()),
            each(each(model.chain_count(), velocities), 2 * size_of::<T>()),
            each(model.contact_capacity(), size_of::<Contact<T>>()),
            Tendons::bytes_for(model),
            Constraints::bytes_for(model),
        ]
        .into_iter()
        .fold(0, usize::saturating_add)
    }

    /// Memory for calculations that leave out contacts and all other constraints.
    fn without_contact(model: &Model<T>) -> Self {
        let (bodies, velocities) = (model.bodies().len(), model.velocity_count());
        let mut workspace = Self {
            model: model.id(),
            bodies: vec![BodyMotion::default(); bodies],
            links: vec![Link::default(); bodies],
            axes: vec![Axis::default(); velocities],
            forces: Forces::new(model),
            added: vec![T::ZERO; velocities],
            accelerations: vec![T::ZERO; velocities],
            tendons: Tendons::new(model),
            actuation: Actuation::new(model),
            rotors: Rotors::new(model),
            contacts: Contacts::none(),
            constraints: Constraints::none(),
            record: ConstraintRecord::default(),
            memory: Memory::new(model),
            sensors: Sensors::new(model),
        };
        tendon::find_lengths(model, &mut workspace);
        workspace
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

    /// How long a tendon was in the last calculation, how fast it changed, and the force of its
    /// spring and damping. `None` if there are fewer.
    #[must_use]
    pub fn tendon(&self, number: usize) -> Option<TendonMotion<T>> {
        self.tendons.motions.get(number).copied()
    }

    /// Calls `visit` for each straight part of each tendon that goes through places in the world,
    /// with the number of the tendon and both ends, for example to draw it. There is none where a
    /// tendon lies on what it goes around.
    ///
    /// The bodies are where [`motion`] or a step of the same model has found them. Without one,
    /// there is nothing to visit.
    pub fn visit_tendons(&mut self, model: &Model<T>, visit: impl FnMut(usize, [Vec3<T>; 2])) {
        let is_ready = self.bodies.len() == model.bodies().len()
            && self.tendons.motions.len() == model.tendons().len();
        if is_ready {
            self.tendons.visit_ways(model, &self.bodies, visit);
        }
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

    /// Where shapes touch, from the last calculation, with the forces there. After
    /// [`forward()`] this is MuJoCo's `contact`, and after a step what was found within
    /// it last.
    #[must_use]
    pub fn contacts(&self) -> &[Contact<T>] {
        &self.contacts.found
    }

    /// The forces on each body from the last calculation, in body axes: those of all stages,
    /// of actuators on bodies, and those in the state. Weight, contacts and what acts along
    /// joints are not among them. [`rotor_accelerations`](Self::rotor_accelerations) belong to
    /// the same moment.
    #[must_use]
    pub fn body_loads(&self) -> &[BodyLoad<T>] {
        self.forces.bodies()
    }

    /// What each aircraft computed in the last calculation, by its number.
    #[must_use]
    pub fn aircraft(&self) -> &[AircraftWork<T>] {
        self.forces.aircraft()
    }

    /// The force of all contacts, joint limits and friction loss along each velocity,
    /// from the last calculation. MuJoCo's `qfrc_constraint`. Empty if the model has no
    /// constraints.
    #[must_use]
    pub fn constraint_forces(&self) -> &[T] {
        &self.constraints.forces
    }

    /// Checks that the state is of this model, and makes the workspace again if it
    /// is for a model of another size, or with contacts or constraints for another model.
    /// [`evaluate`] needs both.
    pub(crate) fn fit(&mut self, model: &Model<T>, state: &State<T>) -> Result<(), StateError> {
        state.check(model)?;
        // A model never changes, so what was made for it fits.
        if self.model == model.id() {
            return Ok(());
        }
        let sizes = (self.bodies.len(), self.axes.len(), self.memory.position_count());
        if sizes != (model.bodies().len(), model.velocity_count(), model.position_count())
            || self.actuation.sizes() != actuation::sizes_for(model)
            || self.rotors.sizes() != [model.rotors().len(), model.batteries().len()]
            || !self.sensors.fits(model)
            || self.memory.property_count() != model.property_start().len()
            || self.memory.air_count() != model.air().start.len()
            // They keep more than sizes: how easily the bodies of the model move, the lengths
            // of its tendons, and the numbers in the functions of aircraft.
            || !(self.tendons.is_empty() && model.tendons().is_empty())
            || !model.aircraft().is_empty()
            || model.has_constraints()
            || !model.shape_pairs().is_empty()
            || self.constraints.is_on()
            || self.contacts.is_on()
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

    pub fn is_none(self) -> bool {
        self.joints == T::ZERO && self.stages == T::ZERO
    }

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
    model.bodies().len() == 2
        && matches!(model.joints(), [Joint { kind: JointKind::Free, .. }])
        // They need what only the longer path fills in.
        && model.tendons().is_empty()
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
    if moment == Moment::Start {
        workspace.record = ConstraintRecord::default();
        if !model.rotors().is_empty() {
            rotors::advance(model, stages, state, workspace, model.options().timestep);
        }
    }
    if workspace.contacts.is_on() {
        let Workspace { bodies, contacts, record, .. } = &mut *workspace;
        contacts.find(model, bodies, moment == Moment::Start, record);
    }
    if !model.tendons().is_empty() {
        let Workspace { bodies, links, axes, tendons, .. } = &mut *workspace;
        tendons.update(model, state, bodies, links, axes);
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
    add_joint_forces(model, state, workspace);
    let has_tendons = !model.tendons().is_empty();
    if has_tendons {
        let Workspace { bodies, links, forces, tendons, .. } = &mut *workspace;
        tendons.add_forces(model, bodies, links, forces);
    }
    if workspace.constraints.is_on() {
        let is_done = add_constraints(model, state, workspace, implicit, shorter);
        if is_done {
            return;
        }
    }
    add_inertia(model, workspace, implicit);
    if shorter {
        free::solve(model, state, workspace, implicit);
        return;
    }
    let couples = has_actuators && implicit.stages > T::ZERO;
    if couples {
        actuation::turn_balls(model, workspace, implicit.stages);
    }
    tree::solve(model, state, workspace, implicit);
    if has_tendons {
        tendon::solve_added(model, workspace, implicit.stages);
    }
    if couples {
        actuation::solve_chains(model, workspace, implicit.stages);
        actuation::turn_balls_back(model, workspace);
    }
}

/// Replaces the accelerations by those without implicit damping, which belong to the
/// forces at this moment. Everything else must be left from [`evaluate`] with `implicit`,
/// and what it kept for the solution is lost.
#[inline(never)]
pub(crate) fn make_explicit<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    if implicit.is_none() {
        return;
    }
    if workspace.constraints.is_active() {
        // The solver began with them.
        let Workspace { accelerations, constraints, .. } = workspace;
        accelerations.copy_from_slice(&constraints.accelerations);
        return;
    }
    let is_damped = model.joints().iter().any(|joint| joint.damping != T::ZERO);
    if implicit.stages == T::ZERO && !is_damped {
        return;
    }
    add_inertia(model, workspace, Implicit::NONE);
    if is_free_body(model) {
        free::solve(model, state, workspace, Implicit::NONE);
    } else {
        solve_explicit(model, state, workspace);
    }
}

/// The accelerations of the longer path without implicit damping.
fn solve_explicit<T: Real>(model: &Model<T>, state: &State<T>, workspace: &mut Workspace<T>) {
    tree::solve(model, state, workspace, Implicit::NONE);
    if !model.tendons().is_empty() {
        tendon::solve_added(model, workspace, T::ZERO);
    }
}

/// Adds the forces of contacts, joint limits and friction loss, if any of them act. The
/// order is that of MuJoCo: these forces follow from the accelerations without them and
/// without implicit damping.
///
/// Returns whether the accelerations are already the result. They are, unless there is
/// implicit damping, or nothing acts.
fn add_constraints<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
    shorter: bool,
) -> bool {
    // The solver needs what only the longer path fills in, and equalities already before it.
    let fills_early = shorter && model.has_equalities();
    if fills_early {
        kinematics::tree(model, state, workspace);
    }
    if !constraint::prepare(model, state, workspace) {
        workspace.constraints.forces.fill(T::ZERO);
        return false;
    }
    if shorter && !fills_early {
        kinematics::tree(model, state, workspace);
    }
    add_inertia(model, workspace, Implicit::NONE);
    solve_explicit(model, state, workspace);
    constraint::solve(model, state, workspace);
    if !workspace.solver().has_converged {
        // Once for each step, also if it has several parts.
        workspace.record.unsolved = 1;
    }
    let Workspace { forces, accelerations, constraints, .. } = workspace;
    if implicit.is_none() {
        accelerations.copy_from_slice(&constraints.accelerations);
        return true;
    }
    for (load, force) in forces.joints_mut().iter_mut().zip(&constraints.forces) {
        load.force += *force;
    }
    false
}

/// Collects what adds inertia to single velocities.
fn add_inertia<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>, implicit: Implicit<T>) {
    let loads = workspace.forces.joints();
    for joint in model.joints() {
        for velocity in joint.velocity..joint.velocity + joint.kind.velocities() {
            workspace.added[velocity] = joint.armature
                + implicit.joints * joint.damping
                + implicit.stages * loads[velocity].damping;
        }
    }
}

/// Adds the springs and damping of joints to the forces.
fn add_joint_forces<T: Real>(model: &Model<T>, state: &State<T>, workspace: &mut Workspace<T>) {
    let loads = workspace.forces.joints_mut();
    for joint in model.joints() {
        let velocities = joint.velocity..joint.velocity + joint.kind.velocities();
        for velocity in velocities.clone() {
            loads[velocity].force -= joint.damping * state.velocities[velocity];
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
pub(crate) fn displacement<T: Real>(joint: &Joint<T>, positions: &[T], rest: &[T]) -> [T; 6] {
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
        let mut workspace = Workspace::without_contact(model);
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
        let Workspace { bodies, tendons, .. } = &self.workspace;
        if turning::is_attitude(self.model, actuator) {
            // The mean over its three outputs.
            let all = turning::axes()
                .map(|axis| self.of(&turning::torque(self.model, actuator, bodies, axis)));
            return Some((all[0] + all[1] + all[2]) * T::from_f64(1.0 / 3.0));
        }
        if let Target::Tendon(tendon) = actuator.target {
            return Some(self.tendon(tendon) * actuator.gear[0] * actuator.gear[0]);
        }
        Some(self.of(&Drive::of(self.model, actuator, self.state, bodies, tendons)))
    }

    /// That of the length of a tendon, which must be there.
    pub(crate) fn tendon(&self, tendon: usize) -> T {
        let Self { model, workspace, .. } = self;
        let tendons = &workspace.tendons;
        let alone = tree::mobility_along(model, workspace, tendons.terms(tendon));
        tendons.mobility(tendon, alone)
    }

    /// That of a single velocity of a joint. Both must be there.
    pub(crate) fn velocity(&self, joint: usize, at: usize) -> T {
        self.of(&Drive::along(self.workspace.bodies(), &self.model.joints()[joint], at))
    }

    /// That of a body against a force on it, in its axes and about its origin.
    pub(crate) fn body(&self, body: usize, force: SpatialForce<T>) -> T {
        let mut drive = Drive::default();
        drive.on_bodies[0] = (body, force);
        self.of(&drive)
    }

    fn of(&self, drive: &Drive<T>) -> T {
        let Self { model, workspace, .. } = self;
        let alone = tree::mobility(model, workspace, drive);
        let less = workspace
            .tendons
            .less_mobility(|velocities| tree::speed_along(model, workspace, drive, velocities));
        alone - less
    }
}
