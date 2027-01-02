//! Electric motors with propellers, as `docs/notes/jsbsim-electric.md` describes them.
//!
//! A control system sets their throttles. The rotors of our own format, which actuators command,
//! are in [`Rotor`](crate::Rotor).

use std::f64::consts::PI;

use rustaerial_math::{Real, Vec3};

use super::names::{DEG, FPS, INCH, LBF, LBF_FT, ONE, Unit};
use super::property::Listed;
use super::view::{Source, View};
use super::{AircraftSpec, Properties};

/// The speed of one revolution per minute.
const RPM: Unit = Unit("rpm", PI / 30.0);
/// 550 foot-pounds in a second.
const HORSEPOWER: Unit = Unit("hp", 550.0 * LBF_FT.1);
const FOOT_POUNDS: Unit = Unit("ft*lbf/s", LBF_FT.1);
const AMPERE: Unit = Unit("A", 1.0);

/// A value that the calculation gives for each engine, in SI units.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EngineValue {
    /// Force along the shaft.
    Thrust,
    /// Torque of the motor on the aircraft, about the shaft.
    Torque,
    /// Mechanical power of the motor.
    Power,
    /// What flows through the motor.
    Current,
    /// How far the propeller moves with each revolution, in diameters.
    AdvanceRatio,
    /// Thrust without the density, the speed and the size.
    ThrustCoefficient,
    /// The power that the air takes.
    AirPower,
    /// Speed of the tips of the blades as a share of that of sound.
    TipMach,
    /// How much faster the air goes through the propeller than towards it.
    InducedVelocity,
}

/// The description of a motor that turns a propeller.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineSpec {
    /// Its number in the names of its values. Engines that are not simulated have one too.
    pub number: usize,
    /// Where the propeller is, in the axes of the drawing.
    pub place: Vec3<f64>,
    /// Where the thrust points to, in the axes of the body, with length one.
    pub shaft: Vec3<f64>,
    /// The voltage at full throttle.
    pub voltage: f64,
    /// How fast the motor turns for each volt, in rad/s.
    pub speed_constant: f64,
    /// The resistance of its coils in ohm.
    pub resistance: f64,
    /// The current in A that its friction takes.
    pub no_load_current: f64,
    /// How many times faster than the propeller it turns.
    pub gear: f64,
    /// The diameter of the propeller.
    pub diameter: f64,
    /// The moment of inertia of what turns.
    pub inertia: f64,
    /// Whether it turns clockwise, as seen from behind.
    pub is_clockwise: bool,
    /// Whether its gyroscopic torque has the other sign than in nature, as older files expect.
    pub is_gyro_reversed: bool,
    /// The tables of the thrust and power coefficients for an advance ratio.
    pub tables: [u32; 2],
    /// What these coefficients are multiplied with.
    pub factors: [f64; 2],
}

/// Where the numbers of an engine are among the stored ones.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Kept {
    throttle: usize,
    speed: usize,
}

/// The description of all engines.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EnginesSpec {
    /// Added with [`AircraftSpec::add_engine`].
    engines: Vec<(EngineSpec, Kept)>,
}

/// A compiled engine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Engine<T> {
    /// As in [`EngineSpec`].
    pub place: Vec3<T>,
    /// As in [`EngineSpec`].
    pub shaft: Vec3<T>,
    /// As in [`EngineSpec`].
    pub voltage: T,
    /// As in [`EngineSpec`].
    pub speed_constant: T,
    /// As in [`EngineSpec`].
    pub resistance: T,
    /// As in [`EngineSpec`].
    pub no_load_current: T,
    /// As in [`EngineSpec`].
    pub diameter: T,
    /// As in [`EngineSpec`].
    pub inertia: T,
    /// 1 if it turns clockwise as seen from behind, and otherwise -1.
    pub sense: T,
    /// What the angular momentum about the shaft is multiplied with for the gyroscopic torque.
    pub gyro: T,
    /// As in [`EngineSpec`].
    pub tables: [u32; 2],
    /// As in [`EngineSpec`].
    pub factors: [T; 2],
    /// Where its throttle position is among the stored numbers.
    pub throttle: usize,
    /// Where its speed in rad/s is among them.
    pub speed: usize,
}

/// What the calculation gives for an engine, in SI units.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EngineResult<T> {
    /// See [`EngineValue::Thrust`].
    pub thrust: T,
    /// See [`EngineValue::Torque`].
    pub torque: T,
    /// See [`EngineValue::Power`].
    pub power: T,
    /// See [`EngineValue::Current`].
    pub current: T,
    /// See [`EngineValue::AdvanceRatio`].
    pub advance_ratio: T,
    /// See [`EngineValue::ThrustCoefficient`].
    pub thrust_coefficient: T,
    /// See [`EngineValue::AirPower`].
    pub air_power: T,
    /// See [`EngineValue::TipMach`].
    pub tip_mach: T,
    /// See [`EngineValue::InducedVelocity`].
    pub induced_velocity: T,
    /// How fast its speed changes.
    pub acceleration: T,
}

impl<T: Real> EngineResult<T> {
    /// One of the values.
    #[must_use]
    pub fn get(&self, value: EngineValue) -> T {
        match value {
            EngineValue::Thrust => self.thrust,
            EngineValue::Torque => self.torque,
            EngineValue::Power => self.power,
            EngineValue::Current => self.current,
            EngineValue::AdvanceRatio => self.advance_ratio,
            EngineValue::ThrustCoefficient => self.thrust_coefficient,
            EngineValue::AirPower => self.air_power,
            EngineValue::TipMach => self.tip_mach,
            EngineValue::InducedVelocity => self.induced_velocity,
        }
    }
}

impl EnginesSpec {
    /// How many there are.
    #[must_use]
    pub fn len(&self) -> usize {
        self.engines.len()
    }

    /// Whether there is none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.engines.is_empty()
    }

    /// The engines.
    pub fn iter(&self) -> impl Iterator<Item = &EngineSpec> {
        self.engines.iter().map(|(engine, _)| engine)
    }

    /// The first thing that is wrong. `tables` and `stored` are how many of these there are.
    pub(super) fn check<T: Real>(&self, tables: usize, stored: usize) -> Result<(), String> {
        for (engine, kept) in &self.engines {
            let about = |problem| format!("engine {} {problem}", engine.number);
            let is_finite = |value: f64| T::from_f64(value).is_finite();
            let above_zero = [
                engine.speed_constant,
                engine.resistance,
                engine.gear,
                engine.diameter,
                engine.inertia,
            ];
            if !above_zero.into_iter().all(|n| is_finite(n) && T::from_f64(n) > T::ZERO) {
                return Err(about(
                    "needs a speed constant, resistance, gear, diameter and inertia above 0",
                ));
            }
            let [x, y, z] = engine.place.to_array();
            let [a, b, c] = engine.shaft.to_array();
            let [thrust, power] = engine.factors;
            let others = [x, y, z, a, b, c, thrust, power, engine.voltage, engine.no_load_current];
            if !others.into_iter().all(is_finite) {
                return Err(about("has a number that is not finite"));
            }
            if engine.no_load_current < 0.0 {
                return Err(about("needs a no-load current that is not negative"));
            }
            if (engine.shaft.norm() - 1.0).abs() > 1e-9 {
                return Err(about("needs a shaft with length one"));
            }
            if engine.tables.iter().any(|table| *table as usize >= tables)
                || kept.throttle.max(kept.speed) >= stored
            {
                return Err(about("uses a table or a number that does not exist"));
            }
        }
        Ok(())
    }

    pub(super) fn compile<T: Real>(&self) -> Vec<Engine<T>> {
        let n = T::from_f64;
        let engines = self.engines.iter().map(|(engine, kept)| {
            let sense = if engine.is_clockwise { 1.0 } else { -1.0 };
            let gyro = if engine.is_gyro_reversed { -sense } else { sense };
            Engine {
                place: engine.place.cast(),
                shaft: engine.shaft.cast(),
                voltage: n(engine.voltage),
                speed_constant: n(engine.speed_constant),
                resistance: n(engine.resistance),
                no_load_current: n(engine.no_load_current),
                diameter: n(engine.diameter),
                inertia: n(engine.inertia),
                sense: n(sense),
                gyro: n(gyro),
                tables: engine.tables,
                factors: engine.factors.map(n),
                throttle: kept.throttle,
                speed: kept.speed,
            }
        });
        engines.collect()
    }
}

/// The names of the results: in JSBSim and its unit, in SI units and that unit.
#[rustfmt::skip]
const RESULTS: [(EngineValue, &str, Unit, &str, &str, &str); 9] = [
    (EngineValue::Thrust, "thrust-lbs", LBF, "thrust", "N", "Force of the propeller along its shaft"),
    (EngineValue::Torque, "propeller-torque-ftlb", LBF_FT, "torque", "N*m",
        "Torque of the motor on the aircraft about the shaft"),
    (EngineValue::Power, "power-hp", HORSEPOWER, "power", "W", "Mechanical power of the motor"),
    (EngineValue::Current, "current-amperes", AMPERE, "current", "A",
        "Current through the motor, below zero while it brakes"),
    (EngineValue::AdvanceRatio, "advance-ratio", ONE, "advance_ratio", "1",
        "How far the propeller moves with each revolution, in diameters"),
    (EngineValue::ThrustCoefficient, "thrust-coefficient", ONE, "thrust_coefficient", "1",
        "Thrust divided by density, squared revolutions per second and diameter to the fourth"),
    (EngineValue::AirPower, "propeller-power-ftlbps", FOOT_POUNDS, "air_power", "W",
        "Power that the air takes from the propeller"),
    (EngineValue::TipMach, "helical-tip-Mach", ONE, "tip_mach", "1",
        "Speed of the tips of the blades as a share of the speed of sound"),
    (EngineValue::InducedVelocity, "prop-induced-velocity_fps", FPS, "induced_velocity", "m/s",
        "How much faster the air is in the propeller than before it"),
];

/// The folder with the values of an engine, and the end of other names with a number.
fn paths(number: usize) -> (String, String) {
    // JSBSim leaves the number of the first out.
    let index = if number == 0 { String::new() } else { format!("[{number}]") };
    (format!("propulsion/engine{index}"), index)
}

impl Properties {
    /// Gives names to the values of an engine, which is the one with the place `slot` among those
    /// that are simulated.
    fn keep_engine(&mut self, engine: &EngineSpec, slot: usize) -> Kept {
        let (path, index) = paths(engine.number);
        let command = self.keep(&format!("{path}/throttle_command"), "1", 0.0);
        let throttle = self.keep(&format!("{path}/throttle"), "1", 0.0);
        let speed = self.keep(&format!("{path}/speed"), "rad/s", 0.0);
        let mut add = |name: String, Unit(unit, size), source, description| {
            self.add_name(Listed {
                name: name.into(),
                unit,
                description,
                view: View { factor: 1.0 / size, ..View::plain(source) },
                is_writable: matches!(source, Source::Stored(_)),
                is_si: false,
            });
        };
        let text = "A number that stays until it is changed";
        let (wanted, reached) = ("fcs/throttle-cmd-norm", "fcs/throttle-pos-norm");
        add(format!("{wanted}{index}"), ONE, Source::Stored(command), text);
        add(format!("{reached}{index}"), ONE, Source::Stored(throttle), text);
        let mut add = |name: &str, unit, source, text| {
            add(format!("{path}/{name}"), unit, source, text);
        };
        add("propeller-rpm", RPM, Source::Stored(speed), "Speed of the propeller");
        let geared = Unit(RPM.0, RPM.1 / engine.gear);
        add("engine-rpm", geared, Source::Stored(speed), "Speed of the motor");
        for (value, name, unit, _, _, text) in RESULTS {
            add(name, unit, Source::Engine(slot, value), text);
        }
        let Vec3 { x, y, z } = engine.place;
        let sense = if engine.is_clockwise { 1.0 } else { -1.0 };
        let text = "A number that never changes";
        for (name, unit, value) in [
            ("x-position", INCH, x),
            ("y-position", INCH, y),
            ("z-position", INCH, z),
            ("x-reference-position", INCH, x),
            ("y-reference-position", INCH, y),
            ("z-reference-position", INCH, z),
            ("propeller-sense", ONE, sense),
            // The blades do not turn in the hub.
            ("blade-angle", DEG, 0.0),
            ("constant-speed-mode", ONE, 0.0),
        ] {
            add(name, unit, Source::Constant(value), text);
        }
        for (value, _, _, name, unit, description) in RESULTS {
            self.add_name(Listed {
                name: format!("{path}/{name}").into(),
                unit,
                description,
                view: View::plain(Source::Engine(slot, value)),
                is_writable: false,
                is_si: true,
            });
        }
        Kept { throttle, speed }
    }
}

impl AircraftSpec {
    /// Adds an engine, and gives its values names such as `propulsion/engine[1]/thrust-lbs`. Each
    /// copy keeps its throttle and its speed.
    ///
    /// The control system has to set the throttle position, as the command alone moves nothing.
    pub fn add_engine(&mut self, engine: EngineSpec) {
        let kept = self.properties.keep_engine(&engine, self.engines.len());
        self.engines.engines.push((engine, kept));
    }
}
