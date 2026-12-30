/// What the aerial block of a model says. It is not simulated yet.
#[derive(Clone, Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct Aerial {
    /// Propellers with what turns them.
    pub rotors: Vec<Rotor>,
    /// What feeds the motors of rotors.
    pub batteries: Vec<Battery>,
    /// Drag of bodies without an aerodynamic model.
    pub drags: Vec<Drag>,
}

/// A propeller, and its motor if that is known.
#[derive(Clone, Debug, PartialEq)]
pub struct Rotor {
    /// Its name, or an empty text.
    pub name: String,
    /// Where it is, and what its control value belongs to.
    pub mount: RotorMount,
    /// Which way it turns.
    pub spin: Spin,
    /// What its control value means.
    pub command: RotorCommand,
    /// In metres.
    pub diameter: f64,
    /// The moment of inertia of all that turns, about its axis, in kg m².
    pub inertia: Option<f64>,
    /// Thrust / (density * turns per second² * diameter⁴).
    pub thrust: Coefficient,
    /// Power / (density * turns per second³ * diameter⁵).
    pub power: Coefficient,
    /// The position of its battery in [`Aerial::batteries`].
    pub battery: Option<usize>,
    /// Its electric motor.
    pub motor: Option<Motor>,
}

/// Where a [`Rotor`] is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotorMount {
    /// It replaces the actuator of the model with this number.
    Actuator(usize),
    /// It is at the site with this position in [`Scene::sites`](super::Scene::sites),
    /// and its thrust is along the z axis there.
    Site(usize),
}

/// Which way a [`Rotor`] turns, seen from where its thrust points to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spin {
    /// As the hands of a clock.
    Clockwise,
    /// Against the hands of a clock.
    Counterclockwise,
}

/// What the control value of a [`Rotor`] means.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RotorCommand {
    /// The thrust in still air, in newtons.
    #[default]
    Thrust,
    /// The speed.
    Speed,
    /// The share of the full voltage.
    Throttle,
}

/// A coefficient of a propeller.
#[derive(Clone, Debug, PartialEq)]
pub enum Coefficient {
    /// The same at every advance ratio.
    Constant(f64),
    /// In a file with this path, which is not read yet.
    Table(String),
}

/// An electric motor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motor {
    /// Its speed for each volt without load, in rad/s.
    pub speed_constant: f64,
    /// The resistance of its windings, in ohm.
    pub resistance: f64,
    /// The current that it needs to turn without load, in ampere.
    pub no_load_current: f64,
}

/// A battery.
#[derive(Clone, Debug, PartialEq)]
pub struct Battery {
    /// Its name, or an empty text.
    pub name: String,
    /// The body that carries it.
    pub body: Option<usize>,
    /// How many cells are in series.
    pub cells: u32,
    /// How much charge it holds, in coulomb.
    pub capacity: f64,
    /// The internal resistance of the whole battery, in ohm.
    pub resistance: f64,
}

/// Drag of a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Drag {
    /// Its name, or an empty text.
    pub name: String,
    /// The body.
    pub body: usize,
    /// The area that the air meets along each axis of the body, in m².
    pub area: [f64; 3],
    /// The drag coefficient.
    pub coefficient: f64,
}
