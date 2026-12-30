use rustaerial_math::{Random, Real, SpatialForce};

use crate::contact::RECORD_SIZE;
use crate::mass::MASS_SIZE;
use crate::propulsion::{BATTERY_SIZE, ROTOR_SIZE};
use crate::{BatteryState, ConstraintRecord, MassProperties, Model, RotorState, StateError};

/// The numbers of one spatial force.
pub(crate) const FORCE_SIZE: usize = 6;

/// Everything that differs between copies of a model, for one copy.
///
/// Its lists have the sizes that the model gives. Physics reads and writes them
/// as plain slices. [`BatchState`](crate::BatchState) stores many copies.
#[derive(Clone, Debug, PartialEq)]
pub struct State<T> {
    /// The time in seconds. Change it with [`advance`](Self::advance) and
    /// [`set_time`](Self::set_time), except for a moment within a step.
    pub time: T,
    /// What rounding took from `time` so far.
    pub time_carry: T,
    /// How many steps were made. Random numbers depend on it.
    pub steps: u64,
    /// What makes the random numbers of this copy differ from others.
    pub key: RandomKey,
    /// The positions of all joints, MuJoCo's `qpos`.
    pub positions: Vec<T>,
    /// The velocities of all joints, MuJoCo's `qvel`.
    pub velocities: Vec<T>,
    /// The internal states of actuators that have one, MuJoCo's `act`.
    pub activations: Vec<T>,
    /// The control value of each actuator, MuJoCo's `ctrl`. They stay until
    /// changed.
    pub controls: Vec<T>,
    /// Forces that the user applies to joints, one for each velocity, MuJoCo's
    /// `qfrc_applied`. They stay until changed.
    pub joint_forces: Vec<T>,
    /// Forces that the user applies to bodies, at the centre of mass and in world
    /// axes, like MuJoCo's `xfrc_applied` (which puts the force first, not the
    /// torque). They stay until changed.
    pub body_forces: Vec<SpatialForce<T>>,
    /// The mass of every body now. Each must pass [`MassProperties::check`] and
    /// have an attitude of length one. [`BatchState::store`](crate::BatchState::store)
    /// takes care of both, a step does not.
    pub masses: Vec<MassProperties<T>>,
    /// The speed and health of every rotor.
    pub rotors: Vec<RotorState<T>>,
    /// The charge, voltage and current of every battery.
    pub batteries: Vec<BatteryState<T>>,
    /// The accelerations that the solver for contacts and joint limits found last, one
    /// for each velocity, MuJoCo's `qacc_warmstart`. The next step starts its search
    /// there. Empty if the model has no [constraints](Model::has_constraints).
    pub warm_start: Vec<T>,
    /// What the copy remembers of its contacts and of the solver. `None` if nothing in
    /// the model can touch and it has no [constraints](Model::has_constraints).
    pub record: Option<ConstraintRecord>,
}

impl<T: Real> State<T> {
    /// The state in which every body is as described, at rest at time zero. Rotors
    /// stand still, and batteries are full.
    #[must_use]
    pub fn new(model: &Model<T>) -> Self {
        Self {
            time: T::ZERO,
            time_carry: T::ZERO,
            steps: 0,
            key: RandomKey::default(),
            positions: model.reference_positions().to_vec(),
            velocities: vec![T::ZERO; model.velocity_count()],
            activations: vec![T::ZERO; model.activation_count()],
            controls: vec![T::ZERO; model.actuators().len()],
            joint_forces: vec![T::ZERO; model.velocity_count()],
            body_forces: vec![SpatialForce::ZERO; model.bodies().len()],
            masses: model.bodies().iter().map(|body| body.mass).collect(),
            rotors: vec![RotorState::default(); model.rotors().len()],
            batteries: model
                .batteries()
                .iter()
                .map(|battery| BatteryState {
                    voltage: battery.full_voltage,
                    ..BatteryState::default()
                })
                .collect(),
            warm_start: vec![T::ZERO; Quantity::WarmStart.size(model)],
            record: (Quantity::Record.size(model) > 0).then(ConstraintRecord::default),
        }
    }

    /// Counts a step and adds its length to the time.
    ///
    /// Kahan summation (W. Kahan, "Further remarks on reducing truncation
    /// errors", *Communications of the ACM* 8(1), 1965): in 32 bit a plain sum
    /// of 2 ms steps would be off by whole seconds after a few hours.
    #[inline]
    pub fn advance(&mut self, timestep: T) {
        let step = timestep - self.time_carry;
        let time = self.time + step;
        self.time_carry = (time - self.time) - step;
        self.time = time;
        self.steps = self.steps.wrapping_add(1);
    }

    /// The random numbers of this step for one purpose. Force stages that need
    /// some must each have their own `stream`. All calls within a step get the
    /// same numbers, also when the integrator calls a stage several times.
    #[must_use]
    pub fn random(&self, stream: u8) -> Random {
        Random::new(self.key.seed, self.key.copy, self.steps, stream)
    }

    /// Sets the time, but not the number of steps.
    pub fn set_time(&mut self, time: T) {
        self.time = time;
        self.time_carry = T::ZERO;
    }

    /// Whether time, its carry, positions, velocities, activations, rotors, batteries
    /// and the start of the solver are finite.
    /// If not, the simulation of this copy has failed.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        let motion = self.positions.iter().chain(&self.velocities).chain(&self.activations);
        let motion = motion.chain(&self.warm_start);
        let time = self.time.is_finite() && self.time_carry.is_finite();
        time && motion.copied().all(Real::is_finite) && self.is_propulsion_finite()
    }

    fn is_propulsion_finite(&self) -> bool {
        let finite = |values: &[T]| values.iter().all(|value| value.is_finite());
        self.rotors.iter().all(|rotor| finite(&rotor.to_array()))
            && self.batteries.iter().all(|battery| finite(&battery.to_array()))
    }

    /// The first quantity with an infinite or NaN value. Looks at everything, not
    /// only at the motion as [`is_finite`](Self::is_finite) does.
    #[must_use]
    pub fn not_finite(&self) -> Option<Quantity> {
        let list = |values: &[T]| values.iter().all(|value| value.is_finite());
        let force = |force: &SpatialForce<T>| force.angular.is_finite() && force.linear.is_finite();
        let mass = |mass: &MassProperties<T>| list(&mass.to_array());
        Quantity::ALL.into_iter().find(|quantity| !match quantity {
            Quantity::Time => self.time.is_finite(),
            Quantity::TimeCarry => self.time_carry.is_finite(),
            Quantity::Positions => list(&self.positions),
            Quantity::Velocities => list(&self.velocities),
            Quantity::Activations => list(&self.activations),
            Quantity::Controls => list(&self.controls),
            Quantity::JointForces => list(&self.joint_forces),
            Quantity::BodyForces => self.body_forces.iter().all(force),
            Quantity::Masses => self.masses.iter().all(mass),
            Quantity::Rotors => self.rotors.iter().all(|rotor| list(&rotor.to_array())),
            Quantity::Batteries => self.batteries.iter().all(|battery| list(&battery.to_array())),
            Quantity::WarmStart => list(&self.warm_start),
            // Whole numbers always are.
            Quantity::Record => true,
        })
    }

    /// Whether the state has the sizes of this model. Another model can have the
    /// same sizes, which this does not notice.
    ///
    /// # Errors
    ///
    /// [`StateError::WrongSize`] with the first quantity that differs.
    #[inline]
    pub fn check(&self, model: &Model<T>) -> Result<(), StateError> {
        check_sizes(|quantity| quantity.size(model), |quantity| self.size(quantity))
    }

    #[inline]
    pub(crate) fn size(&self, quantity: Quantity) -> usize {
        match quantity {
            Quantity::Time | Quantity::TimeCarry => 1,
            Quantity::Positions => self.positions.len(),
            Quantity::Velocities => self.velocities.len(),
            Quantity::Activations => self.activations.len(),
            Quantity::Controls => self.controls.len(),
            Quantity::JointForces => self.joint_forces.len(),
            Quantity::BodyForces => self.body_forces.len() * FORCE_SIZE,
            Quantity::Masses => self.masses.len() * MASS_SIZE,
            Quantity::Rotors => self.rotors.len() * ROTOR_SIZE,
            Quantity::Batteries => self.batteries.len() * BATTERY_SIZE,
            Quantity::WarmStart => self.warm_start.len(),
            Quantity::Record => self.record.map_or(0, |_| RECORD_SIZE),
        }
    }
}

#[inline]
pub(crate) fn check_sizes(
    expected: impl Fn(Quantity) -> usize,
    found: impl Fn(Quantity) -> usize,
) -> Result<(), StateError> {
    for quantity in Quantity::ALL {
        let (expected, found) = (expected(quantity), found(quantity));
        if expected != found {
            return Err(StateError::WrongSize { quantity, expected, found });
        }
    }
    Ok(())
}

/// What the random numbers of a copy depend on besides the step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RandomKey {
    /// The seed of the simulation.
    pub seed: u64,
    /// The number of the copy.
    pub copy: u32,
}

/// The numbers of a [`State`], as [`BatchState`](crate::BatchState) stores them.
///
/// To store something new, add it here and to `State`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Quantity {
    /// The time: 1 number.
    Time,
    /// What rounding took from the time: 1 number.
    TimeCarry,
    /// The positions of all joints.
    Positions,
    /// The velocities of all joints.
    Velocities,
    /// The internal states of actuators.
    Activations,
    /// The control value of each actuator.
    Controls,
    /// The applied force for each velocity.
    JointForces,
    /// For each body 6 numbers: torque, force.
    BodyForces,
    /// For each body 11 numbers: mass, centre, principal moments, attitude of the
    /// principal axes.
    Masses,
    /// For each rotor 3 numbers, those of [`RotorState`] in their order.
    Rotors,
    /// For each battery 4 numbers, those of [`BatteryState`] in their order.
    Batteries,
    /// The accelerations at which the solver starts, if the model has constraints: one
    /// for each velocity.
    WarmStart,
    /// If shapes can touch or the model has constraints 3 numbers, those of
    /// [`ConstraintRecord`]: the first pair that touched, counted from 1, or 0 for none;
    /// the most contacts left out; and the steps that the solver did not finish.
    Record,
}

impl Quantity {
    /// How many there are.
    pub const COUNT: usize = Self::ALL.len();
    /// All of them, in the order in which they are stored.
    pub const ALL: [Self; 13] = [
        Self::Time,
        Self::TimeCarry,
        Self::Positions,
        Self::Velocities,
        Self::Activations,
        Self::Controls,
        Self::JointForces,
        Self::BodyForces,
        Self::Masses,
        Self::Rotors,
        Self::Batteries,
        Self::WarmStart,
        Self::Record,
    ];

    /// How many numbers each copy of this model has.
    #[inline]
    #[must_use]
    pub fn size<T: Real>(self, model: &Model<T>) -> usize {
        match self {
            Self::Time | Self::TimeCarry => 1,
            Self::Positions => model.position_count(),
            Self::Velocities | Self::JointForces => model.velocity_count(),
            Self::Activations => model.activation_count(),
            Self::Controls => model.actuators().len(),
            Self::BodyForces => model.bodies().len() * FORCE_SIZE,
            Self::Masses => model.bodies().len() * MASS_SIZE,
            Self::Rotors => model.rotors().len() * ROTOR_SIZE,
            Self::Batteries => model.batteries().len() * BATTERY_SIZE,
            Self::WarmStart if model.has_constraints() => model.velocity_count(),
            Self::Record if model.has_constraints() || !model.shape_pairs().is_empty() => {
                RECORD_SIZE
            }
            Self::WarmStart | Self::Record => 0,
        }
    }
}
