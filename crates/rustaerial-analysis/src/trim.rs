//! The description of a trim.

use rustaerial_model::Model;

use crate::names::name_of_joint;
use crate::solve::Search;
use crate::{Control, Flight, Found, Measure, Number};

/// Which accelerations of the vehicle have to vanish. They are about its centre of mass and in the
/// axes of its body, where a steady turn has none.
#[expect(clippy::struct_excessive_bools, reason = "each axis is a question of its own")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Axes {
    /// Along x, forward.
    pub forward: bool,
    /// Along y, to the left.
    pub left: bool,
    /// Along z, up.
    pub up: bool,
    /// About x.
    pub roll: bool,
    /// About y.
    pub pitch: bool,
    /// About z.
    pub yaw: bool,
}

impl Axes {
    /// All six.
    pub const ALL: Self =
        Self { forward: true, left: true, up: true, roll: true, pitch: true, yaw: true };
    /// Those in the plane of symmetry: forward, up and pitch.
    pub const LONGITUDINAL: Self = Self { left: false, roll: false, yaw: false, ..Self::ALL };
    /// Those that the ground holds without friction: up, roll and pitch.
    pub const GROUND: Self = Self { forward: false, left: false, yaw: false, ..Self::ALL };

    /// None of them.
    pub const NONE: Self =
        Self { forward: false, left: false, up: false, roll: false, pitch: false, yaw: false };

    pub(crate) const NAMES: [&str; 6] = [
        "forward acceleration",
        "left acceleration",
        "upward acceleration",
        "roll acceleration",
        "pitch acceleration",
        "yaw acceleration",
    ];

    pub(crate) fn list(self) -> [bool; 6] {
        [self.forward, self.left, self.up, self.roll, self.pitch, self.yaw]
    }
}

/// What a joint does in a steady state. It never moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointRule {
    /// Springs, servos and weight hold it, at a place to be found. This is what joints do without
    /// another rule.
    Rests,
    /// Something holds it at this place, which can also be free, such as a tilt whose drive is not
    /// in the model. The state has the force for that in
    /// [`joint_forces`](rustaerial_model::State::joint_forces).
    Held(Number),
}

/// A further equation: something that follows from the state has this value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condition {
    /// What.
    pub measure: Measure,
    /// Its value.
    pub value: f64,
    /// What counts as a large difference. Above zero. With 1 it may be wrong by
    /// [`Search::tolerance`].
    pub scale: f64,
}

/// What is better if more numbers are free than there are equations.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Preference {
    /// What is nearest to the starts of the flight and the controls, each counted in its
    /// [scale](crate::solve::Unknown::scale). So starts are what one would like.
    #[default]
    Nearest,
    /// The least of this, such as [`Measure::Power`].
    Least(Measure),
}

/// The description of a steady state to be found.
///
/// The fields can be changed freely. [`modes`](crate::modes) has settings for usual cases.
#[derive(Clone, Debug, PartialEq)]
pub struct Trim {
    /// The body that flies, with everything that hangs on it. It has a free joint.
    pub body: usize,
    /// How it moves.
    pub flight: Flight,
    /// What can be changed, and what else has to be written before.
    pub controls: Vec<Control>,
    /// What joints of the vehicle do, by their number. Others [rest](JointRule::Rests).
    pub joints: Vec<(usize, JointRule)>,
    /// Which accelerations vanish. Those of joints always do.
    pub axes: Axes,
    /// Further equations.
    pub conditions: Vec<Condition>,
    /// What is better among many solutions.
    pub preference: Preference,
    /// Whether the vehicle may touch something.
    pub may_touch: bool,
    /// How long the search goes on.
    pub search: Search,
}

impl Trim {
    /// This flight with all actuators of the model as free controls. Commands of aircraft have to
    /// be [added](Control::property).
    #[must_use]
    pub fn new(model: &Model<f64>, body: usize, flight: Flight) -> Self {
        Self {
            body,
            flight,
            controls: Control::actuators(model),
            joints: Vec::new(),
            axes: Axes::ALL,
            conditions: Vec::new(),
            preference: Preference::Nearest,
            may_touch: false,
            search: Search::default(),
        }
    }

    /// At rest on the ground, with its centre of mass at about this height, and with the given
    /// controls. It only looks for a height, a pitch and a bank at which the ground carries the
    /// vehicle.
    #[must_use]
    pub fn on_ground(body: usize, height: f64, controls: Vec<Control>) -> Self {
        Self {
            body,
            flight: Flight::on_ground(height),
            controls,
            joints: Vec::new(),
            axes: Axes::GROUND,
            conditions: Vec::new(),
            preference: Preference::Nearest,
            may_touch: true,
            search: Search::default(),
        }
    }

    /// Lets the search begin at what was found for something similar, as along a sweep. Joints that
    /// rest begin where the state has them, so [`find`](crate::Trimmer::find) has to get the found
    /// state for these.
    pub fn begin_at(&mut self, found: &Found) {
        let value = |name: &str| found.value(name);
        for (number, name) in self.flight.numbers_mut().into_iter().zip(Flight::NAMES) {
            if let Some(value) = value(name) {
                number.begin_at(value);
            }
        }
        for control in &mut self.controls {
            if let Some(value) = value(&control.name) {
                control.value.begin_at(value);
            }
        }
        for (joint, rule) in &mut self.joints {
            if let (JointRule::Held(place), true) = (rule, *joint < found.model.joints().len())
                && let Some(value) = value(&name_of_joint(&found.model, *joint))
            {
                place.begin_at(value);
            }
        }
    }
}
