//! Reads `propeller.toml`, a propeller on a test stand, and `rotors.toml`, the
//! rotors and batteries of an engine case. The reference scripts read them too.

use rustaerial_dynamics::{Workspace, settle_rotors};
use rustaerial_flight::{Propulsion, propeller_load};
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{
    ActuatorSpec, BatterySpec, BodyHandle, CoefficientSpec, Model, ModelBuilder, Motor, MountSpec,
    RotorCommand, RotorDrive, RotorSpec, Spin, StageKind, Stages, State,
};
use serde::Deserialize;

/// The content of `propeller.toml`.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stand {
    /// In metres.
    diameter: f64,
    /// Advance ratio, thrust coefficient and power coefficient.
    coefficients: Vec<[f64; 3]>,
    /// Turns per minute, advance ratio and density of the air.
    conditions: Vec<[f64; 3]>,
}

/// What a propeller case can compare.
#[derive(Clone, Copy, Debug)]
pub enum LoadReading {
    Thrust,
    Power,
    /// The power that moves the vehicle, as a share of what the propeller takes.
    Efficiency,
}

impl LoadReading {
    pub fn parse(signal: &str) -> Result<Self, String> {
        match signal {
            "thrust" => Ok(Self::Thrust),
            "power" => Ok(Self::Power),
            "efficiency" => Ok(Self::Efficiency),
            _ => Err(format!("signal `{signal}`: a propeller has no such reading")),
        }
    }
}

impl Stand {
    /// The values of `reading` at the conditions with these numbers, from 1.
    pub fn read(&self, reading: LoadReading, numbers: &[f64]) -> Result<Vec<f64>, String> {
        let count = u32::try_from(self.conditions.len()).map_err(|e| e.to_string())?;
        // Also refuses a reference that leaves out some conditions.
        if !numbers.iter().copied().eq((1..=count).map(f64::from)) {
            return Err(format!("the first column must count the conditions from 1 to {count}"));
        }
        self.conditions.iter().map(|condition| self.load(reading, *condition)).collect()
    }

    fn load(&self, reading: LoadReading, condition: [f64; 3]) -> Result<f64, String> {
        let [turns_per_minute, ratio, density] = condition;
        let model = self.model(density)?;
        let turns = turns_per_minute / 60.0;
        let airspeed = ratio * turns * self.diameter;
        let speed = turns * std::f64::consts::TAU;
        let load = propeller_load(&model, &model.rotors()[0], speed, airspeed);
        Ok(match reading {
            LoadReading::Thrust => load.thrust,
            LoadReading::Power => load.power,
            LoadReading::Efficiency => load.thrust * airspeed / load.power,
        })
    }

    fn model(&self, density: f64) -> Result<Model<f64>, String> {
        let table = |column: usize| {
            let points = self.coefficients.iter().map(|row| [row[0], row[column]]);
            CoefficientSpec::Table(points.collect())
        };
        let mut builder = ModelBuilder::new();
        builder.options.air_density = density;
        let actuator = builder.add_actuator(ActuatorSpec::default());
        let place =
            MountSpec { body: BodyHandle::WORLD, position: Vec3::ZERO, attitude: Quat::IDENTITY };
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: Some(place),
            spin: Spin::default(),
            command: RotorCommand::Speed,
            diameter: self.diameter,
            inertia: 0.0,
            thrust: table(1),
            power: table(2),
            drive: RotorDrive::Lag(0.0),
        });
        builder.build().map_err(|error| error.to_string())
    }
}

/// The content of `rotors.toml`.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotorsFile {
    air_density: f64,
    #[serde(rename = "battery")]
    batteries: Vec<BatteryEntry>,
    #[serde(rename = "rotor")]
    rotors: Vec<RotorEntry>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct BatteryEntry {
    name: String,
    full_voltage: f64,
    empty_voltage: f64,
    capacity: f64,
    resistance: f64,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RotorEntry {
    name: String,
    actuator: String,
    spin: SpinName,
    command: CommandName,
    diameter: f64,
    inertia: f64,
    thrust_coefficient: f64,
    power_coefficient: f64,
    speed_constant: f64,
    resistance: f64,
    no_load_current: f64,
    battery: String,
    /// The rotor turns steadily with this before the start.
    control_before: f64,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
enum SpinName {
    Clockwise,
    Counterclockwise,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
enum CommandName {
    Thrust,
    Speed,
    Throttle,
}

impl RotorsFile {
    /// Adds everything to a model whose actuators have these names, in order.
    pub fn add(&self, builder: &mut ModelBuilder, actuators: &[String]) -> Result<(), String> {
        builder.options.air_density = self.air_density;
        for entry in &self.batteries {
            builder.add_battery(BatterySpec {
                name: entry.name.clone(),
                full_voltage: entry.full_voltage,
                empty_voltage: entry.empty_voltage,
                capacity: entry.capacity,
                resistance: entry.resistance,
            });
        }
        for entry in &self.rotors {
            let missing = |what: &str, name: &str| {
                format!("rotor `{}`: the model has no {what} `{name}`", entry.name)
            };
            let actuator = actuators.iter().position(|name| *name == entry.actuator);
            let actuator = actuator.ok_or_else(|| missing("actuator", &entry.actuator))?;
            let battery = self.batteries.iter().position(|other| other.name == entry.battery);
            let battery = battery.ok_or_else(|| missing("battery", &entry.battery))?;
            let motor = Motor {
                speed_constant: entry.speed_constant,
                resistance: entry.resistance,
                no_load_current: entry.no_load_current,
                current_limit: None,
            };
            builder.add_rotor(RotorSpec {
                name: entry.name.clone(),
                actuator,
                place: None,
                spin: match entry.spin {
                    SpinName::Clockwise => Spin::Clockwise,
                    SpinName::Counterclockwise => Spin::Counterclockwise,
                },
                command: match entry.command {
                    CommandName::Thrust => RotorCommand::Thrust,
                    CommandName::Speed => RotorCommand::Speed,
                    CommandName::Throttle => RotorCommand::Throttle,
                },
                diameter: entry.diameter,
                inertia: entry.inertia,
                thrust: CoefficientSpec::Constant(entry.thrust_coefficient),
                power: CoefficientSpec::Constant(entry.power_coefficient),
                drive: RotorDrive::Motor { motor, battery },
            });
        }
        Ok(())
    }

    /// Gives the rotors the speeds that their controls from before the start hold.
    pub fn settle(&self, model: &Model<f64>, start: &mut State<f64>) -> Result<(), String> {
        let mut stages = Stages::new();
        if let Some(propulsion) = Propulsion::new(model) {
            stages.add(StageKind::Propulsion, propulsion);
        }
        let controls = start.controls.clone();
        for (entry, rotor) in self.rotors.iter().zip(model.rotors()) {
            start.controls[model.actuators()[rotor.actuator].controls.start] = entry.control_before;
        }
        let settled = settle_rotors(model, &stages, start, &mut Workspace::new(model));
        start.controls = controls;
        settled.map_err(|error| error.to_string())
    }
}
