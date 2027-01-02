//! Controllers for vehicles that rotors carry, as parts of a model.

use std::ops::Range;

use rustaerial_math::{Real, Vec3};

use crate::{BodyHandle, BodySpec, JointKind, Model};

/// What a [`ControllerSpec`] is told. Each level uses all those before it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum ControlLevel {
    /// The thrust and the torque, which the rotors share. Nothing is measured.
    Mixer,
    /// The thrust, and how fast the vehicle turns about its own axes.
    Rates,
    /// The thrust, roll and pitch, and how fast the heading changes.
    Attitude,
    /// The velocity in world axes, and how fast the heading changes.
    Velocity,
    /// A place in the world, and the heading.
    #[default]
    Position,
}

impl ControlLevel {
    /// All levels, each with its name.
    pub const ALL: [(Self, &'static str); 5] = [
        (Self::Mixer, "mixer"),
        (Self::Rates, "rates"),
        (Self::Attitude, "attitude"),
        (Self::Velocity, "velocity"),
        (Self::Position, "position"),
    ];

    /// The four commands: the name of each, its unit and what it means.
    #[must_use]
    pub fn commands(self) -> [(&'static str, &'static str, &'static str); 4] {
        const THRUST: (&str, &str, &str) = ("thrust", "1", "Thrust in weights: 1 carries it");
        const TURN: (&str, &str, &str) =
            ("heading_rate", "rad/s", "How fast its heading changes, to the left above zero");
        match self {
            Self::Mixer => [
                ("thrust", "N", "Thrust along its z axis"),
                ("torque_x", "N*m", "Torque about its x axis"),
                ("torque_y", "N*m", "Torque about its y axis"),
                ("torque_z", "N*m", "Torque about its z axis"),
            ],
            Self::Rates => [
                THRUST,
                ("roll_rate", "rad/s", "How fast it turns about its x axis"),
                ("pitch_rate", "rad/s", "How fast it turns about its y axis"),
                ("yaw_rate", "rad/s", "How fast it turns about its z axis"),
            ],
            Self::Attitude => [
                THRUST,
                ("roll", "rad", "Roll, to the right above zero"),
                ("pitch", "rad", "Pitch, nose down above zero"),
                TURN,
            ],
            Self::Velocity => [
                ("velocity_x", "m/s", "Velocity along the x axis of the world"),
                ("velocity_y", "m/s", "Velocity along the y axis of the world"),
                ("velocity_z", "m/s", "Velocity up"),
                TURN,
            ],
            Self::Position => [
                ("x", "m", "Where it goes, along the x axis of the world"),
                ("y", "m", "Where it goes, along the y axis of the world"),
                ("z", "m", "Where it goes, up"),
                ("heading", "rad", "Where its x axis points to, from the x axis of the world"),
            ],
        }
    }
}

/// A controller for a vehicle that rotors carry. It gives the control values of the rotors, and
/// takes what it has to know about them from the model.
///
/// It is an extension of ours: neither MuJoCo nor JSBSim has one. `None` for a gain means the
/// one that fits the mass, the inertia and the rotors. At the start, [`Position`] is told the place
/// and the heading of the body, [`Rates`] and [`Attitude`] a thrust of one weight, and the others
/// zero.
///
/// [`Position`]: ControlLevel::Position
/// [`Rates`]: ControlLevel::Rates
/// [`Attitude`]: ControlLevel::Attitude
#[derive(Clone, Debug, PartialEq)]
pub struct ControllerSpec {
    /// Empty, or a name that no other controller has.
    pub name: String,
    /// The body with the free joint. All rotors on it and on what hangs on it belong to it.
    pub body: BodyHandle,
    /// What it is told.
    pub level: ControlLevel,
    /// The settings.
    pub settings: ControllerSettings,
}

/// The settings of a controller, which hold for the levels that use them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControllerSettings {
    /// How often it works, in Hz. At most once in a step.
    pub rate: f64,
    /// How much of an error of the turn rates about x and y is gone per second, in 1/s.
    pub rate_gain: Option<f64>,
    /// The same about z.
    pub yaw_gain: Option<f64>,
    /// The same for the attitude.
    pub attitude_gain: Option<f64>,
    /// The same for the velocity.
    pub velocity_gain: Option<f64>,
    /// The same for the position.
    pub position_gain: Option<f64>,
    /// The fastest turn about each axis that the outer loops ask for, in rad/s.
    pub most_rate: Vec3<f64>,
    /// The largest tilt that the velocity loop asks for, in rad.
    pub most_tilt: f64,
    /// The highest speed along each axis that the position loop asks for, in m/s.
    pub most_speed: Vec3<f64>,
}

impl Default for ControllerSettings {
    fn default() -> Self {
        Self {
            rate: 500.0,
            rate_gain: None,
            yaw_gain: None,
            attitude_gain: None,
            velocity_gain: None,
            position_gain: None,
            most_rate: Vec3::new(5.0, 5.0, 2.0),
            most_tilt: 0.6,
            most_speed: Vec3::new(3.0, 3.0, 2.0),
        }
    }
}

impl ControllerSpec {
    /// The first thing that is wrong. Whether the rotors can carry the vehicle shows only
    /// when a simulation is made.
    pub(crate) fn check(&self, body: Option<&BodySpec>) -> Result<(), String> {
        let Some(body) = body else { return Err("there is no such body".into()) };
        if !body.joints.first().is_some_and(|joint| joint.kind == JointKind::Free) {
            return Err("only a body with a free joint can fly".into());
        }
        let own = &self.settings;
        let gains =
            [own.rate_gain, own.yaw_gain, own.attitude_gain, own.velocity_gain, own.position_gain];
        let is_positive = |value: &f64| *value > 0.0 && value.is_finite();
        if !is_positive(&own.rate) || !gains.iter().flatten().all(is_positive) {
            return Err("its rate and its gains must be finite and above zero".into());
        }
        let limits = [own.most_rate.to_array(), own.most_speed.to_array()];
        if !limits.iter().flatten().all(|most| *most >= 0.0 && most.is_finite()) {
            return Err("its limits must be finite and not negative".into());
        }
        // At a right angle no thrust is enough.
        if !(0.01..=1.4).contains(&own.most_tilt) {
            return Err("its largest tilt must be from 0.01 to 1.4 rad".into());
        }
        Ok(())
    }
}

/// A compiled controller.
#[derive(Clone, Debug, PartialEq)]
pub struct Controller {
    /// The body.
    pub body: usize,
    /// What it is told.
    pub level: ControlLevel,
    /// The settings.
    pub settings: ControllerSettings,
    /// Its part of [`State::properties`](crate::State::properties): whether it works, which is
    /// so if the number is not zero, then the four commands, and then what it remembers.
    pub numbers: Range<usize>,
}

impl Controller {
    /// How many numbers it remembers from one step to the next. They are zero at the start.
    pub const MEMORY: usize = 17;

    /// Where its commands are in the state.
    #[must_use]
    pub fn commands(&self) -> Range<usize> {
        self.numbers.start + 1..self.numbers.start + 5
    }

    /// Where its memory is in the state.
    #[must_use]
    pub fn memory(&self) -> Range<usize> {
        self.numbers.start + 5..self.numbers.end
    }
}

/// Adds a compiled controller to the model. The description was checked.
pub(crate) fn add_controller<T: Real>(model: &mut Model<T>, spec: &ControllerSpec) {
    let body = model.numbers[spec.body.0];
    let start = model.property_start.len();
    let commands = match spec.level {
        ControlLevel::Mixer | ControlLevel::Velocity => [T::ZERO; 4],
        ControlLevel::Rates | ControlLevel::Attitude => [T::ONE, T::ZERO, T::ZERO, T::ZERO],
        ControlLevel::Position => {
            let pose = &model.reference_positions[model.bodies[body].positions.clone()];
            let [w, x, y, z] = [pose[3], pose[4], pose[5], pose[6]];
            let heading = (T::TWO * (x * y + w * z)).atan2(w * w + x * x - y * y - z * z);
            [pose[0], pose[1], pose[2], heading]
        }
    };
    model.property_start.push(T::ONE);
    model.property_start.extend(commands);
    model.property_start.resize(start + 5 + Controller::MEMORY, T::ZERO);
    model.controller_names.push(spec.name.clone());
    model.controllers.push(Controller {
        body,
        level: spec.level,
        settings: spec.settings,
        numbers: start..model.property_start.len(),
    });
}
