//! How a copy differs from its model.

use rustaerial_math::{Real, Vec3};

use crate::{Battery, Model};

/// How a copy of a model differs from it in what a step does not change: the air, rotors,
/// batteries, drag and the delays of sensors. So thousands of copies can share one model,
/// although no two of them are the same drone on the same day. Masses and the bias of sensors
/// have their own places in the [`State`](crate::State).
///
/// All but the wind are factors above zero. A new state has the wind zero and all factors
/// one, which gives exactly the model.
///
/// # Example
///
/// A motor that gives 5 % less thrust than its data sheet says has the thrust factor 0.95.
/// Whoever commands it does not know that: the speed that belongs to a commanded thrust is
/// still that of the model, so the thrust is 5 % less than commanded.
#[derive(Clone, Debug, PartialEq)]
pub struct Variation<T> {
    /// The velocity of the air in world axes, in addition to
    /// [`Options::wind`](crate::Options::wind).
    pub wind: Vec3<T>,
    /// The density of the air, for all forces that depend on it. Sensors of pressure do not
    /// follow it.
    pub density: T,
    /// For every rotor.
    pub rotors: Vec<RotorVariation<T>>,
    /// For every battery.
    pub batteries: Vec<BatteryVariation<T>>,
    /// The area of each of [`Model::drags`].
    pub drags: Vec<T>,
    /// The delay of every sensor. A sensor remembers only as much as the delay of the model
    /// needs, so above one it shows the oldest measurement that it has. A sensor without
    /// delay in the model has none.
    pub sensor_delays: Vec<T>,
}

/// The factors of a rotor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorVariation<T> {
    /// Of its thrust coefficient.
    pub thrust: T,
    /// Of its power coefficient, and so of its torque.
    pub torque: T,
    /// Of the speed that its motor has for each volt.
    pub speed_constant: T,
    /// Of the resistance of the windings of its motor. For a rotor that follows its command
    /// with a time constant, of that. Both make it slower in the same proportion.
    pub resistance: T,
}

impl<T: Real> Default for RotorVariation<T> {
    fn default() -> Self {
        Self::from_array([T::ONE; ROTOR_SIZE])
    }
}

/// The factors of a battery.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BatteryVariation<T> {
    /// Of its voltage without current, full and empty.
    pub voltage: T,
    /// Of the charge that it holds.
    pub capacity: T,
    /// Of its internal resistance.
    pub resistance: T,
}

impl<T: Real> Default for BatteryVariation<T> {
    fn default() -> Self {
        Self::from_array([T::ONE; BATTERY_SIZE])
    }
}

impl<T: Real> BatteryVariation<T> {
    /// The battery that a copy has.
    #[inline]
    #[must_use]
    pub fn of(&self, battery: &Battery<T>) -> Battery<T> {
        Battery {
            full_voltage: battery.full_voltage * self.voltage,
            empty_voltage: battery.empty_voltage * self.voltage,
            capacity: battery.capacity * self.capacity,
            resistance: battery.resistance * self.resistance,
        }
    }

    pub(crate) fn from_array([voltage, capacity, resistance]: [T; BATTERY_SIZE]) -> Self {
        Self { voltage, capacity, resistance }
    }

    fn to_array(self) -> [T; BATTERY_SIZE] {
        [self.voltage, self.capacity, self.resistance]
    }
}

impl<T: Real> RotorVariation<T> {
    fn from_array([thrust, torque, speed_constant, resistance]: [T; ROTOR_SIZE]) -> Self {
        Self { thrust, torque, speed_constant, resistance }
    }

    fn to_array(self) -> [T; ROTOR_SIZE] {
        [self.thrust, self.torque, self.speed_constant, self.resistance]
    }
}

/// The wind and the density.
const AIR_SIZE: usize = 4;
const ROTOR_SIZE: usize = 4;
const BATTERY_SIZE: usize = 3;

impl<T: Real> Variation<T> {
    /// That of a copy that is exactly the model.
    #[must_use]
    pub fn new(model: &Model<T>) -> Self {
        Self {
            wind: Vec3::ZERO,
            density: T::ONE,
            rotors: vec![RotorVariation::default(); model.rotors().len()],
            batteries: vec![BatteryVariation::default(); model.batteries().len()],
            drags: vec![T::ONE; model.drags().len()],
            sensor_delays: vec![T::ONE; model.sensors().len()],
        }
    }

    /// Where the factors of the first rotor, battery, drag area and sensor are among the
    /// numbers of [`Quantity::Variation`](crate::Quantity::Variation).
    #[must_use]
    pub fn places(model: &Model<T>) -> [usize; 4] {
        let batteries = AIR_SIZE + model.rotors().len() * ROTOR_SIZE;
        let drags = batteries + model.batteries().len() * BATTERY_SIZE;
        [AIR_SIZE, batteries, drags, drags + model.drags().len()]
    }

    /// How many numbers a model has of it.
    pub(crate) fn size_in(model: &Model<T>) -> usize {
        Self::places(model)[3] + model.sensors().len()
    }

    #[inline]
    pub(crate) fn size(&self) -> usize {
        AIR_SIZE
            + self.rotors.len() * ROTOR_SIZE
            + self.batteries.len() * BATTERY_SIZE
            + self.drags.len()
            + self.sensor_delays.len()
    }

    /// Whether every factor is above zero.
    pub(crate) fn is_possible(&self) -> bool {
        self.numbers().skip(3).all(|factor| factor > T::ZERO)
    }

    /// All numbers in the order in which they are stored, which is that of the fields.
    pub(crate) fn numbers(&self) -> impl Iterator<Item = T> {
        let Self { wind, density, rotors, batteries, drags, sensor_delays } = self;
        let air = [wind.x, wind.y, wind.z, *density];
        air.into_iter()
            .chain(rotors.iter().flat_map(|rotor| rotor.to_array()))
            .chain(batteries.iter().flat_map(|battery| battery.to_array()))
            .chain(drags.iter().copied())
            .chain(sensor_delays.iter().copied())
    }

    /// Reads all `count` numbers of a copy with so many rotors, batteries and sensors. What
    /// is left belongs to the drag areas. Allocates only if it was smaller.
    #[inline]
    pub(crate) fn read(
        &mut self,
        mut numbers: impl Iterator<Item = T>,
        count: usize,
        [rotors, batteries, sensors]: [usize; 3],
    ) {
        let others = AIR_SIZE + rotors * ROTOR_SIZE + batteries * BATTERY_SIZE + sensors;
        self.rotors.resize(rotors, RotorVariation::default());
        self.batteries.resize(batteries, BatteryVariation::default());
        self.drags.resize(count.saturating_sub(others), T::ONE);
        self.sensor_delays.resize(sensors, T::ONE);
        let mut next = || numbers.next().unwrap_or(T::ONE);
        self.wind = Vec3::new(next(), next(), next());
        self.density = next();
        for rotor in &mut self.rotors {
            *rotor = RotorVariation::from_array(std::array::from_fn(|_| next()));
        }
        for battery in &mut self.batteries {
            *battery = BatteryVariation::from_array(std::array::from_fn(|_| next()));
        }
        for factor in self.drags.iter_mut().chain(&mut self.sensor_delays) {
            *factor = next();
        }
    }
}
