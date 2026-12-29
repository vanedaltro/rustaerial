/// A state that a model can start from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Keyframe {
    /// Empty, or a name that no other keyframe has.
    pub name: String,
    /// The time in seconds.
    pub time: f64,
    /// The positions of all joints.
    pub positions: Vec<f64>,
    /// The velocities of all joints.
    pub velocities: Vec<f64>,
    /// The control value of each actuator.
    pub controls: Vec<f64>,
    /// The internal states of all actuators.
    pub activations: Vec<f64>,
}
