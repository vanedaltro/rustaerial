//! Rotors, motors and batteries.

use rustaerial_math::Real;
use rustaerial_model::{RotorDrive, State};

use super::FACTOR;
use super::start::choose;
use crate::registry::{Entry, Randomise};
use crate::settings::Value;
use crate::{Distribution, Draw, EnvError, Settings, Setup};

pub(super) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    vec![
        Entry {
            name: "motor",
            summary: "Factors for each rotor alone: of its `thrust` and `torque` at the same \
                      speed, of the `speed_constant` and the `resistance` of its motor",
            make: |settings, _| {
                let mut read =
                    |name, default: Value| Distribution::read(settings, name, default, FACTOR);
                Ok(Box::new(Motor {
                    thrust: read("thrust", [0.9, 1.1].into())?,
                    torque: read("torque", [0.9, 1.1].into())?,
                    speed_constant: read("speed_constant", 1.0.into())?,
                    resistance: read("resistance", 1.0.into())?,
                }))
            },
        },
        Entry {
            name: "battery",
            summary: "How full each battery is, from 0 to 1, and factors of its `capacity`, \
                      `voltage` and `resistance`",
            make: |settings, setup| {
                if setup.model.batteries().is_empty() {
                    return Err(settings.error("the model has no battery"));
                }
                let charge = Distribution::read(settings, "charge", [0.5, 1.0], [0.0, 1.0])?;
                let mut read = |name| Distribution::read(settings, name, 1.0, FACTOR);
                let (capacity, voltage) = (read("capacity")?, read("voltage")?);
                Ok(Box::new(Battery { charge, capacity, voltage, resistance: read("resistance")? }))
            },
        },
        Entry {
            name: "rotor_failure",
            summary: "With the probability `chance`, one rotor of each vehicle keeps only `health` \
                      of its thrust, from 0 to 1, after `time` in s",
            make: |settings, setup| Ok(Box::new(RotorFailure::new(settings, setup)?)),
        },
    ]
}

struct Motor {
    thrust: Distribution,
    torque: Distribution,
    speed_constant: Distribution,
    resistance: Distribution,
}

impl<T: Real> Randomise<T> for Motor {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let mut draw = draw.for_vehicle(agent);
            for &rotor in &vehicle.rotors {
                let rotor = &mut state.variation.rotors[rotor];
                rotor.thrust *= self.thrust.draw(&mut draw);
                rotor.torque *= self.torque.draw(&mut draw);
                rotor.speed_constant *= self.speed_constant.draw(&mut draw);
                rotor.resistance *= self.resistance.draw(&mut draw);
            }
        }
    }
}

struct Battery {
    charge: Distribution,
    capacity: Distribution,
    voltage: Distribution,
    resistance: Distribution,
}

/// The vehicle whose rotors a battery feeds.
fn owner<T: Real>(setup: &Setup<T>, wanted: usize) -> Option<usize> {
    let is_fed = |&rotor: &usize| {
        let drive = &setup.model.rotors()[rotor].drive;
        matches!(drive, RotorDrive::Motor { battery, .. } if *battery == wanted)
    };
    setup.vehicles.iter().position(|vehicle| vehicle.rotors.iter().any(is_fed))
}

impl<T: Real> Randomise<T> for Battery {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for agent in 0..setup.vehicles.len() {
            let mut draw = draw.for_vehicle(agent);
            for (index, battery) in setup.model.batteries().iter().enumerate() {
                if owner(setup, index) != Some(agent) {
                    continue;
                }
                let left: T = self.charge.draw(&mut draw);
                let factors = &mut state.variation.batteries[index];
                factors.capacity *= self.capacity.draw(&mut draw);
                factors.voltage *= self.voltage.draw(&mut draw);
                factors.resistance *= self.resistance.draw(&mut draw);
                let battery = factors.of(battery);
                let own = &mut state.batteries[index];
                own.charge_used = battery.capacity * (T::ONE - left);
                own.voltage = battery.open_voltage(own);
            }
        }
    }
}

struct RotorFailure {
    chance: f64,
    time: Distribution,
    health: Distribution,
    /// Its place among the rotors of the vehicle. `None` is any.
    rotor: Option<usize>,
    action_time: f64,
}

impl RotorFailure {
    fn new<T: Real>(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let least = setup.vehicles.iter().map(|vehicle| vehicle.rotors.len()).min().unwrap_or(0);
        if least == 0 {
            return Err(settings.error("a vehicle has no rotor"));
        }
        let chance = settings.within("chance", 1.0, [0.0, 1.0])?;
        let time = Distribution::read(settings, "time", [0.5, 2.0], [0.0, f64::INFINITY])?;
        let health = Distribution::read(settings, "health", 0.0, [0.0, 1.0])?;
        let any = settings.value("rotor", Some("any".into()))?;
        let rotor = match any {
            Value::Text(text) if text == "any" => None,
            #[allow(clippy::cast_precision_loss, reason = "there are few")]
            Value::Number(number) => {
                let found = (0..least).find(|&rotor| rotor as f64 == number);
                Some(found.ok_or_else(|| {
                    settings.error(format!("'rotor' must be from 0 to {}, or 'any'", least - 1))
                })?)
            }
            other => {
                let wanted = "the number of a rotor, or 'any'";
                return Err(settings.wrong("rotor", wanted, &other, Some("any".into())));
            }
        };
        Ok(Self { chance, time, health, rotor, action_time: setup.action_time })
    }
}

impl<T: Real> Randomise<T> for RotorFailure {
    fn start(&self, _: &Setup<T>, _: &Draw, _: &mut State<T>) {}

    fn acts_in_flight(&self) -> bool {
        true
    }

    fn in_flight(&self, setup: &Setup<T>, draw: &Draw, actions_made: u32, state: &mut State<T>) {
        let time = f64::from(actions_made) * self.action_time;
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            // The same numbers every time, so nothing has to be remembered.
            let mut draw = draw.for_vehicle(agent);
            let fails = draw.uniform([0.0, 1.0]) < self.chance;
            if !fails || time < self.time.draw(&mut draw) {
                continue;
            }
            let any = choose(&mut draw, vehicle.rotors.len());
            let rotor = vehicle.rotors[self.rotor.unwrap_or(any)];
            state.rotors[rotor].effectiveness = self.health.draw(&mut draw);
        }
    }
}
