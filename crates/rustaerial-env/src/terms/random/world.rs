//! The air, sensors, and how long actions take.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Sensor, SensorFault, State};

use super::{FACTOR, draw_vector};
use crate::registry::{Entry, Randomise};
use crate::{Distribution, Draw, Setup};

pub(super) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    vec![
        Entry {
            name: "air",
            summary: "Factors of the `density` of the air, and of the `drag` of each part that \
                      has some",
            make: |settings, _| {
                let density = Distribution::read(settings, "density", [0.9, 1.05], FACTOR)?;
                let drag = Distribution::read(settings, "drag", [0.8, 1.2], FACTOR)?;
                Ok(Box::new(Air { density, drag }))
            },
        },
        Entry {
            name: "wind",
            summary: "A wind with this `speed` in m/s from any side, and `climb` upwards. It stays \
                      the same during the episode",
            make: |settings, _| {
                let speed = Distribution::read(settings, "speed", [0.0, 2.0], [0.0, 1e3])?;
                let climb = Distribution::read(settings, "climb", 0.0, [-1e3, 1e3])?;
                Ok(Box::new(Wind { speed, climb }))
            },
        },
        Entry {
            name: "sensor_bias",
            summary: "Adds `bias` to each axis of the sensor with the name `sensor`, in its unit",
            make: |settings, setup| {
                let sensors = setup.sensors(settings, "sensor")?;
                let any = [f64::NEG_INFINITY, f64::INFINITY];
                let bias = Distribution::read(settings, "bias", [-0.05, 0.05], any)?;
                Ok(Box::new(SensorBias { sensors, bias }))
            },
        },
        Entry {
            name: "sensor_delay",
            summary: "The part of the delay in the model that each sensor has, above 0 and up to \
                      1",
            make: |settings, setup| {
                let is_late = |sensor: &Sensor<T>| sensor.chain.slots > 0;
                if !setup.model.sensors().iter().any(is_late) {
                    return Err(settings.error("no sensor of the model has a delay"));
                }
                let factor = Distribution::read(settings, "factor", [0.5, 1.0], [1e-3, 1.0])?;
                Ok(Box::new(SensorDelay(factor)))
            },
        },
        Entry {
            name: "action_delay",
            summary: "The time in s that every action takes to reach the vehicle, rounded to \
                      whole engine steps",
            make: |settings, _| {
                let delay = Distribution::read(settings, "delay", [0.0, 0.02], [0.0, LONGEST])?;
                Ok(Box::new(ActionDelay(delay)))
            },
        },
    ]
}

/// Every action until then needs a place.
const LONGEST: f64 = 1.0;

struct Air {
    density: Distribution,
    drag: Distribution,
}

impl<T: Real> Randomise<T> for Air {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        let mut draw = draw.clone();
        state.variation.density *= self.density.draw(&mut draw);
        for drag in &mut state.variation.drags {
            *drag *= self.drag.draw(&mut draw);
        }
    }
}

struct Wind {
    speed: Distribution,
    climb: Distribution,
}

impl<T: Real> Randomise<T> for Wind {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        let mut draw = draw.clone();
        let speed: T = self.speed.draw(&mut draw);
        let climb = self.climb.draw(&mut draw);
        let (y, x) = draw.uniform([-T::PI, T::PI]).sin_cos();
        state.variation.wind += Vec3::new(x * speed, y * speed, climb);
    }
}

struct SensorBias {
    /// That of each vehicle.
    sensors: Vec<usize>,
    bias: Distribution,
}

impl<T: Real> Randomise<T> for SensorBias {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, &sensor) in self.sensors.iter().enumerate() {
            let bias = draw_vector(&self.bias, &mut draw.for_vehicle(agent));
            state.sensor_faults[sensor] = SensorFault::Biased(bias);
        }
    }
}

struct SensorDelay(Distribution);

impl<T: Real> Randomise<T> for SensorDelay {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        let mut draw = draw.clone();
        for delay in &mut state.variation.sensor_delays {
            *delay *= self.0.draw(&mut draw);
        }
    }
}

struct ActionDelay(Distribution);

impl<T: Real> Randomise<T> for ActionDelay {
    fn start(&self, _: &Setup<T>, _: &Draw, _: &mut State<T>) {}

    fn most_action_delay(&self) -> f64 {
        self.0.limits()[1]
    }

    fn action_delay(&self, draw: &Draw) -> f64 {
        self.0.draw(&mut draw.clone())
    }
}
