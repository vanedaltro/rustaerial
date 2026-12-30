//! Reads what a block says about sensors: those that MuJoCo does not have, and the errors
//! of all.

use std::f64::consts::{FRAC_PI_2, TAU};

use rustaerial_math::Vec3;
use rustaerial_model::{
    JointKind, MAGNETIC_YEARS, ModelBuilder, Place, Range, SensorErrors, SensorForm, SensorKind,
    SensorSpec, SensorTargetSpec, SensorTiming, TargetSpec,
};

use super::check;
use super::parts;
use super::read::{Item, Reader};
use super::table::{NOISE, NOISE_DENSITY, PART, SITE};
use super::units::{Problem, Quantity};
use crate::compile::{Context, Scope};
use crate::document::Element;
use crate::names::Kind;
use crate::report::{Message, Report};

/// The most that the engine takes for a setting, and the longest time in steps.
const LARGEST: f64 = 1e12;
const LONGEST: f64 = 2_097_152.0;

/// The elements that are sensors.
const KINDS: [(&str, SensorKind); 9] = [
    ("barometer", SensorKind::Barometer),
    ("airspeed", SensorKind::Airspeed),
    ("gps_position", SensorKind::GpsPosition),
    ("gps_velocity", SensorKind::GpsVelocity),
    ("optical_flow", SensorKind::OpticalFlow),
    ("rotor_speed", SensorKind::RotorSpeed),
    ("battery_voltage", SensorKind::BatteryVoltage),
    ("battery_current", SensorKind::BatteryCurrent),
    ("battery_charge", SensorKind::BatteryCharge),
];

pub(super) fn is_sensor(element: Element<'_>) -> bool {
    KINDS.iter().any(|(name, _)| *name == element.name())
}

/// How a sensor errs, and when.
struct Settings {
    errors: SensorErrors,
    timing: SensorTiming,
}

impl<'a> Reader<'_, 'a, '_> {
    /// Where on Earth the model is. Only the main file can say it.
    pub(super) fn place(&mut self, element: Element<'a>) {
        if self.source != 0 {
            let text = "the main file says where the model is, so this has no effect";
            self.context.report.warn(element, text);
            return;
        }
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let number = |name| item.number(name).unwrap_or_default();
        let mut place = Place {
            latitude: number("latitude"),
            longitude: number("longitude"),
            altitude: number("altitude"),
            year: item.number("year"),
            ..Place::default()
        };
        place.heading = item.number("heading").unwrap_or(place.heading);
        // The engine checks these too, but does not know where they were written.
        let [first, last] = MAGNETIC_YEARS;
        for (name, value, [least, most], range) in [
            ("latitude", place.latitude, [-FRAC_PI_2, FRAC_PI_2], "from -90 to 90 deg"),
            ("longitude", place.longitude, [-TAU, TAU], "from -360 to 360 deg"),
            ("heading", place.heading, [-TAU, TAU], "from -360 to 360 deg"),
            ("altitude", place.altitude, [-1e4, 1e6], "from -10,000 to 1,000,000 m"),
            ("year", place.year.unwrap_or(first), [first, last], "from 2025 to 2030"),
        ] {
            if !(least..=most).contains(&value) {
                let text = format!("'{name}' must be {range}");
                self.context.report.error_at(element, name, text);
            }
        }
        if self.context.report.errors() == errors && !item.is_broken.get() {
            self.context.builder.options.place = Some(place);
        }
    }

    /// All sensors of the block, in the order of the file.
    pub(super) fn sensors(&mut self, block: Element<'a>) {
        for element in block.children() {
            let kind = KINDS.iter().find(|(name, _)| *name == element.name());
            if let Some((_, kind)) = kind {
                self.sensor(element, *kind);
            }
        }
    }

    fn sensor(&mut self, element: Element<'a>, kind: SensorKind) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let mut targets = Vec::new();
        if element.attribute("rotor").is_some() {
            for (affixes, rotor) in self.rotor_copies(element) {
                targets.push((SensorTargetSpec::Rotor(rotor), affixes));
            }
        } else if element.attribute("battery").is_some() {
            for (affixes, battery) in self.battery_copies(element) {
                targets.push((SensorTargetSpec::Battery(battery), affixes));
            }
        } else {
            for (site, affixes) in self.targets(element, &item, SITE) {
                let Some(site) = self.context.mount(site, self.handles) else { continue };
                targets.push((SensorTargetSpec::Site { site, reference: None }, affixes));
            }
        }
        if !self.context.has_sensors {
            return;
        }
        for (target, affixes) in targets {
            if !self.context.count(element) {
                return;
            }
            let scope = Scope { affixes, ..Scope::new(self.source) };
            let origin = self.origin(element, errors, &item);
            let Context { names, report, builder, origins, .. } = &mut *self.context;
            let number = builder.sensors().len();
            let name = names.add(Kind::Sensor, element, &scope, number, report);
            origins.sensors.push(origin);
            builder.add_sensor(SensorSpec {
                name,
                kind,
                target,
                errors: SensorErrors::default(),
                timing: SensorTiming::default(),
            });
        }
    }

    /// `sensor_errors`: the errors of a sensor and of all its copies.
    pub(super) fn sensor_errors(&mut self, element: Element<'a>) {
        let Some(item) = self.item(element) else { return };
        for (number, _) in self.targets(element, &item, "sensor") {
            let report = &mut *self.context.report;
            if let Some(first) = self.with_errors.insert(number, element.place().clone()) {
                let text = format!("the sensor has its errors already from the element at {first}");
                report.error_at(element, "sensor", text);
                continue;
            }
            let builder = &mut self.context.builder;
            let timestep = builder.options.timestep;
            let Some(sensor) = builder.sensors().get(number) else { continue };
            let mut reader = SettingsReader {
                item: &item,
                quantity: quantity(builder, sensor),
                kind: sensor.kind,
                timestep,
                report,
            };
            let settings = Settings { errors: sensor.errors, timing: sensor.timing };
            let Settings { errors, timing } = reader.read(settings);
            if let Some(sensor) = builder.sensors_mut().get_mut(number) {
                (sensor.errors, sensor.timing) = (errors, timing);
            }
        }
    }
}

/// Reads the errors of one sensor.
struct SettingsReader<'x, 'a> {
    item: &'x Item<'a>,
    /// What it measures. `None` for a field in the unit of the MuJoCo file.
    quantity: Option<Quantity>,
    kind: SensorKind,
    timestep: f64,
    report: &'x mut Report,
}

impl<'a> SettingsReader<'_, 'a> {
    /// Changes settings to what the element and its defaults say, the weakest first.
    fn read(&mut self, mut settings: Settings) -> Settings {
        let item = self.item;
        for layer in &item.layers {
            self.read_layer(*layer, &mut settings);
        }
        settings
    }

    fn read_layer(&mut self, layer: Element<'a>, settings: &mut Settings) {
        let Settings { errors, timing } = settings;
        if let Some(part) = layer.value(PART)
            // A wrong name is reported already.
            && parts::NAMES.contains(&part)
        {
            if let Some(of_part) = parts::errors(part, self.kind) {
                *errors = of_part;
            } else {
                let text = "only an accelerometer or a gyroscope can be such a 'part'";
                self.report.error_at(layer, PART, text);
            }
        }
        if layer.attribute(NOISE).is_some() && layer.attribute(NOISE_DENSITY).is_some() {
            let text = "a sensor has either 'noise' or 'noise_density'";
            self.report.error_at(layer, NOISE_DENSITY, text);
        }
        for (name, place) in [
            ("scale", &mut errors.scale),
            ("misalignment", &mut errors.misalignment),
            ("bias", &mut errors.bias),
            ("bias_deviation", &mut errors.bias_deviation),
            ("instability", &mut errors.instability),
            ("drift", &mut errors.drift),
        ] {
            *place = self.vector(layer, name).unwrap_or(*place);
        }
        // One of them replaces the other of a weaker default.
        if let Some(noise) = self.vector(layer, NOISE) {
            (errors.noise, errors.noise_density) = (noise, Vec3::ZERO);
        }
        if let Some(density) = self.vector(layer, NOISE_DENSITY) {
            (errors.noise, errors.noise_density) = (Vec3::ZERO, density);
        }
        if let Some([lower, upper]) = self.numbers(layer, "range").as_deref() {
            if lower < upper {
                errors.range = Some(Range { lower: *lower, upper: *upper });
            } else {
                let text = "'range' needs two numbers, the smaller one first";
                self.report.error_at(layer, "range", text);
            }
        }
        if let Some([resolution]) = self.numbers(layer, "resolution").as_deref() {
            errors.resolution = *resolution;
        }
        if let Some([rate]) = self.numbers(layer, "rate").as_deref()
            && let Some(period) = self.time(layer, "rate", 1.0 / rate)
        {
            // As far as rounding can tell.
            if period < self.timestep * (1.0 - 1e-9) {
                let most = (1e6 / self.timestep).round() / 1e6;
                let text =
                    format!("a sensor measures at most once in each step, which is {most} Hz here");
                self.report.warn_at(layer, "rate", text);
            }
            *timing = SensorTiming { period, phase: 0.0, history: None, ..*timing };
        }
        if let Some([delay]) = self.numbers(layer, "delay").as_deref()
            && let Some(delay) = self.time(layer, "delay", *delay)
        {
            *timing = SensorTiming { delay, history: None, ..*timing };
        }
    }

    /// Why a sensor of this kind cannot have an attribute.
    fn refusal(&self, name: &str) -> Option<&'static str> {
        let form = self.kind.info().form;
        let turns = matches!(form, SensorForm::Direction | SensorForm::Attitude);
        match name {
            "scale" if turns => Some("a direction or attitude has no scale"),
            "range" if turns => Some("a direction or attitude has no range"),
            "misalignment" if !turns && form != SensorForm::Vectors => {
                Some("this sensor has no axes that could be misaligned")
            }
            _ => None,
        }
    }

    /// A time, if the engine can count it in steps.
    fn time(&mut self, layer: Element<'a>, name: &str, time: f64) -> Option<f64> {
        // A wrong timestep is reported elsewhere.
        if time / self.timestep > LONGEST {
            let text = format!("'{name}' asks for more than 2,097,152 steps");
            self.report.error_at(layer, name, text);
            return None;
        }
        Some(time)
    }

    /// Numbers for x, y and z. One counts for all.
    fn vector(&mut self, layer: Element<'a>, name: &str) -> Option<Vec3<f64>> {
        let numbers = self.numbers(layer, name)?;
        match numbers[..] {
            [all] => Some(Vec3::splat(all)),
            [x, y, z] => {
                let form = self.kind.info().form;
                if matches!(form, SensorForm::Numbers | SensorForm::Distances) {
                    let text = format!("this sensor has no axes, so '{name}' needs one number");
                    self.report.error_at(layer, name, text);
                    return None;
                }
                Some(Vec3::new(x, y, z))
            }
            _ => None,
        }
    }

    /// The numbers of an attribute in SI units. What is wrong for every sensor is reported
    /// already.
    fn numbers(&mut self, layer: Element<'a>, name: &str) -> Option<Vec<f64>> {
        let field = self.item.entry.field(name, false)?;
        let attribute = layer.attribute(name)?;
        if let Some(text) = self.refusal(name) {
            self.report.error_at(layer, name, text);
            return None;
        }
        let quantity = self.quantity.unwrap_or(Quantity::Ratio);
        let found = check::measured(field, &attribute.value, quantity).and_then(|numbers| {
            let is_small = numbers.iter().all(|number| number.abs() <= LARGEST);
            if is_small { Ok(numbers) } else { Err(Problem::new("must be at most 1e12")) }
        });
        let problem = match found {
            Ok(numbers) => return Some(numbers),
            Err(_) if check::check_value(field, attribute).is_err() => return None,
            Err(problem) => problem,
        };
        let is_plain_field = self.quantity.is_none() && problem.word.is_some();
        let text = if is_plain_field {
            format!(
                "attribute '{name}' must have no unit: without a <place> that has a 'year', a \
                 magnetometer shows 'magnetic' of the MuJoCo option in the unit of that"
            )
        } else {
            format!("attribute '{name}' {}", problem.text)
        };
        let suggestion = problem.word.and_then(|(word, words)| self.report.suggest(&word, words));
        let message = Message::error(attribute.place.clone(), text).about(layer.name());
        self.report.add(message.suggesting(suggestion));
        None
    }
}

/// What the numbers of a sensor measure. `None` for a magnetic field in an unknown unit.
fn quantity(builder: &ModelBuilder, sensor: &SensorSpec) -> Option<Quantity> {
    let info = sensor.kind.info();
    if matches!(info.form, SensorForm::Direction | SensorForm::Attitude) {
        return Some(Quantity::Angle);
    }
    let slides = || {
        let is_slide = |body: rustaerial_model::BodyHandle, joint: usize| {
            let mut bodies = builder.bodies();
            let body = bodies.find(|(handle, _)| *handle == body).map(|(_, body)| body);
            let joint = body.and_then(|body| body.joints.get(joint));
            joint.is_some_and(|joint| joint.kind == JointKind::Slide)
        };
        match sensor.target {
            SensorTargetSpec::Joint { body, joint } => is_slide(body, joint),
            SensorTargetSpec::Actuator(actuator) => {
                match builder.actuators().get(actuator).map(|actuator| &actuator.target) {
                    Some(TargetSpec::Joint { body, joint, .. }) => is_slide(*body, *joint),
                    _ => true,
                }
            }
            _ => false,
        }
    };
    Some(match info.unit {
        "m/s^2" => Quantity::Acceleration,
        "rad/s" => Quantity::Rate,
        "rad/s^2" => Quantity::AngularAcceleration,
        "m/s" => Quantity::Velocity,
        "T" if builder.options.place.is_none_or(|place| place.year.is_none()) => return None,
        "T" => Quantity::MagneticField,
        "m" => Quantity::Length,
        "Pa" => Quantity::Pressure,
        "N" => Quantity::Force,
        "N*m" => Quantity::Torque,
        "rad or m" => {
            if slides() {
                Quantity::Length
            } else {
                Quantity::Angle
            }
        }
        "rad/s or m/s" => {
            if slides() {
                Quantity::Velocity
            } else {
                Quantity::Rate
            }
        }
        "N*m or N" => {
            if slides() {
                Quantity::Force
            } else {
                Quantity::Torque
            }
        }
        "kg*m^2/s" => Quantity::AngularMomentum,
        "V" => Quantity::Voltage,
        "A" => Quantity::Current,
        "C" => Quantity::Charge,
        "s" => Quantity::Time,
        "J" => Quantity::Energy,
        // Several numbers with different units, or none.
        _ => Quantity::Ratio,
    })
}
