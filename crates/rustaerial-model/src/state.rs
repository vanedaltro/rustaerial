use rustaerial_math::{Random, Real, SpatialForce, Vec3};

use crate::contact::RECORD_SIZE;
use crate::equality::PLACE_SIZE;
use crate::mass::MASS_SIZE;
use crate::propulsion::{BATTERY_SIZE, ROTOR_SIZE};
use crate::sensor::FAULT_SIZE;
use crate::{
    BatteryState, ConstraintRecord, HeldPlace, MassProperties, Model, RotorState, Sensor,
    SensorFault, SensorStatus, StateError, Variation,
};

/// The stream of random numbers that belongs to sensors.
pub const SENSOR_STREAM: u8 = u8::MAX;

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
    /// The readings of all sensors, MuJoCo's `sensordata`. Each has its part,
    /// [`Sensor::values`].
    pub sensor_values: Vec<T>,
    /// What the errors, rates and delays of sensors need from step to step.
    /// [`SensorMemory`](crate::SensorMemory) explains it.
    pub sensor_memory: Vec<T>,
    /// What is wrong with each sensor. It stays until changed.
    pub sensor_faults: Vec<SensorFault<T>>,
    /// How the copy differs from the model in what a step does not change, such as wind and
    /// motors. It stays until changed.
    pub variation: Variation<T>,
    /// Whether each equality holds, MuJoCo's `eq_active`. It stays until changed. To take a
    /// load or drop it, switch one on or off.
    pub equalities: Vec<bool>,
    /// Where each equality of places has its second place now, in the second body. At first as
    /// the model says. It stays until changed: whoever attaches a load where it is changes it.
    /// Equalities without places have one that means nothing.
    pub held_places: Vec<HeldPlace<T>>,
    /// The named numbers of all aircraft, and what they need from the step before, in SI
    /// units. Each has its part, [`Aircraft::numbers`](crate::aircraft::Aircraft::numbers).
    pub properties: Vec<T>,
    /// What the copy keeps of the air: what can be changed about wind and weather, and what
    /// turbulence and gusts need from step to step. [`air`](crate::air) explains it.
    pub air: Vec<T>,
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
            controls: vec![T::ZERO; model.control_count()],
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
            sensor_values: vec![T::ZERO; model.sensor_value_count()],
            sensor_memory: model.sensor_memory().to_vec(),
            sensor_faults: vec![SensorFault::None; model.sensors().len()],
            variation: Variation::new(model),
            equalities: model.equalities().iter().map(|equality| equality.is_active).collect(),
            held_places: model.equalities().iter().map(HeldPlace::of).collect(),
            properties: model.property_start().to_vec(),
            air: model.air().start.clone(),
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

    /// The random numbers of this step for one purpose. Force stages that need some must
    /// each have their own `stream`, but not [`SENSOR_STREAM`],
    /// nor 254, which belongs to the episodes of `rustaerial-env`, nor 253, which belongs to the
    /// functions of aircraft, nor [`AIR_STREAM`](crate::air::AIR_STREAM). All calls
    /// within a step get the same numbers, also when the integrator calls a stage several times.
    #[must_use]
    pub fn random(&self, stream: u8) -> Random {
        Random::new(self.key.seed, self.key.copy, self.steps, stream)
    }

    /// How the reading of a sensor of the model came about.
    #[must_use]
    pub fn sensor_status(&self, sensor: &Sensor<T>) -> SensorStatus {
        let memory = |at| self.sensor_memory.get(at).copied().unwrap_or_default();
        SensorStatus::new(sensor, self.steps, memory)
    }

    /// The velocity of the steady wind in world axes, that of the model and that of the copy
    /// together. Where the wind [differs](crate::air::AirModel::is_uniform) from place to place,
    /// this is the one at the reference height, and `air_at` of `rustaerial-flight` gives the
    /// whole at a place.
    #[inline]
    #[must_use]
    pub fn wind(&self, model: &Model<T>) -> Vec3<T> {
        model.options().wind + self.variation.wind
    }

    /// Sets the time, but not the number of steps.
    pub fn set_time(&mut self, time: T) {
        self.time = time;
        self.time_carry = T::ZERO;
    }

    /// Whether time, its carry, positions, velocities, activations, rotors, batteries,
    /// the start of the solver and the numbers of aircraft and of the air are finite.
    /// Sensors have no part in the motion, so a step checks them itself.
    /// If not, the simulation of this copy has failed.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        let motion = self.positions.iter().chain(&self.velocities).chain(&self.activations);
        let motion = motion.chain(&self.warm_start);
        let time = self.time.is_finite() && self.time_carry.is_finite();
        time && motion.copied().all(Real::is_finite)
            && self.is_propulsion_finite()
            && self.properties.iter().chain(&self.air).copied().all(Real::is_finite)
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
            Quantity::SensorValues => list(&self.sensor_values),
            Quantity::SensorMemory => list(&self.sensor_memory),
            Quantity::SensorFaults => {
                self.sensor_faults.iter().all(|fault| list(&fault.to_array()))
            }
            Quantity::Variation => self.variation.numbers().all(Real::is_finite),
            Quantity::HeldPlaces => self.held_places.iter().all(|place| list(&place.to_array())),
            Quantity::Properties => list(&self.properties),
            Quantity::Air => list(&self.air),
            // Whole numbers always are.
            Quantity::Record | Quantity::Equalities => true,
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
        check_sizes(&model.state_sizes, &self.sizes())
    }

    /// How many numbers it has of each quantity, in the order of [`Quantity::ALL`]. Every
    /// step asks for them.
    #[inline]
    pub(crate) fn sizes(&self) -> Sizes {
        [
            1,
            1,
            self.positions.len(),
            self.velocities.len(),
            self.activations.len(),
            self.controls.len(),
            self.joint_forces.len(),
            self.body_forces.len() * FORCE_SIZE,
            self.masses.len() * MASS_SIZE,
            self.rotors.len() * ROTOR_SIZE,
            self.batteries.len() * BATTERY_SIZE,
            self.warm_start.len(),
            self.record.map_or(0, |_| RECORD_SIZE),
            self.sensor_values.len(),
            self.sensor_memory.len(),
            self.sensor_faults.len() * FAULT_SIZE,
            self.variation.size(),
            self.equalities.len(),
            self.held_places.len() * PLACE_SIZE,
            self.properties.len(),
            self.air.len(),
        ]
    }
}

/// How many numbers there are of each quantity, in the order of [`Quantity::ALL`].
pub(crate) type Sizes = [usize; Quantity::COUNT];

#[inline]
pub(crate) fn check_sizes(expected: &Sizes, found: &Sizes) -> Result<(), StateError> {
    if expected == found {
        return Ok(());
    }
    let sizes = expected.iter().zip(found);
    let differs = Quantity::ALL.into_iter().zip(sizes).find(|(_, sizes)| sizes.0 != sizes.1);
    differs.map_or(Ok(()), |(quantity, (&expected, &found))| {
        Err(StateError::WrongSize { quantity, expected, found })
    })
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
    /// The readings of all sensors, one after the other.
    SensorValues,
    /// What each sensor remembers, one after the other, in the order that
    /// [`SensorMemory`](crate::SensorMemory) gives.
    SensorMemory,
    /// For each sensor 4 numbers, those of its [`SensorFault`]: 0 for none, 1 for frozen,
    /// 2 for dropped or 3 for biased, and the bias.
    SensorFaults,
    /// How the copy differs from the model, the numbers of [`Variation`] in the order of its
    /// fields: the wind, the factor of the density, 4 factors for each rotor, 3 for each
    /// battery, and one for each drag area and for the delay of each sensor.
    Variation,
    /// For each equality 1 if it holds, and 0 if not.
    Equalities,
    /// For each equality 7 numbers, those of its [`HeldPlace`]: position, attitude.
    HeldPlaces,
    /// The named numbers of all aircraft, and what they remember, one after the other.
    Properties,
    /// What the copy keeps of the air, in the order that [`air`](crate::air) gives.
    Air,
}

impl Quantity {
    /// How many there are.
    pub const COUNT: usize = Self::ALL.len();
    /// All of them, in the order in which they are stored.
    pub const ALL: [Self; 21] = [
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
        Self::SensorValues,
        Self::SensorMemory,
        Self::SensorFaults,
        Self::Variation,
        Self::Equalities,
        Self::HeldPlaces,
        Self::Properties,
        Self::Air,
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
            Self::Controls => model.control_count(),
            Self::BodyForces => model.bodies().len() * FORCE_SIZE,
            Self::Masses => model.bodies().len() * MASS_SIZE,
            Self::Rotors => model.rotors().len() * ROTOR_SIZE,
            Self::Batteries => model.batteries().len() * BATTERY_SIZE,
            Self::WarmStart if model.has_constraints() => model.velocity_count(),
            Self::Record if model.has_constraints() || !model.shape_pairs().is_empty() => {
                RECORD_SIZE
            }
            Self::WarmStart | Self::Record => 0,
            Self::SensorValues => model.sensor_value_count(),
            Self::SensorMemory => model.sensor_memory().len(),
            Self::SensorFaults => model.sensors().len() * FAULT_SIZE,
            Self::Variation => Variation::size_in(model),
            Self::Equalities => model.equalities().len(),
            Self::HeldPlaces => model.equalities().len() * PLACE_SIZE,
            Self::Properties => model.property_start().len(),
            Self::Air => model.air().start.len(),
        }
    }
}
