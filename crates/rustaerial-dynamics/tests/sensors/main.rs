//! Tests of sensors: true values and timing against MuJoCo, errors against their
//! definitions. `tests/data/sensors.py` makes what comes from MuJoCo.

mod closed;
mod errors;
mod places;
mod statistics;
mod timing;
mod truth;

use rustaerial_dynamics::{Workspace, step};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, JointKind, JointSpec, MassProperties, Model, ModelBuilder, MountSpec,
    SensorErrors, SensorKind, SensorSpec, SensorTargetSpec, SensorTiming, Stages, State,
};
use serde_json::Value;

fn stored() -> Value {
    serde_json::from_str(include_str!("../data/sensors.json")).unwrap()
}

fn numbers(value: &Value) -> Vec<f64> {
    value.as_array().unwrap().iter().map(|number| number.as_f64().unwrap()).collect()
}

fn sensor(kind: SensorKind, site: MountSpec) -> SensorSpec {
    SensorSpec {
        name: String::new(),
        kind,
        target: SensorTargetSpec::Site { site, reference: None },
        errors: SensorErrors::default(),
        timing: SensorTiming::default(),
    }
}

/// A place at the origin of a body.
fn origin(body: BodyHandle) -> MountSpec {
    MountSpec { body, position: Vec3::ZERO, attitude: rustaerial_math::Quat::IDENTITY }
}

/// A wheel that turns about z on a spring, as in `sensors.py`. Without a spring it turns
/// evenly.
fn wheel(stiffness: f64, timestep: f64) -> (ModelBuilder, BodyHandle) {
    let mut builder = ModelBuilder::new();
    builder.options.timestep = timestep;
    builder.options.gravity = Vec3::ZERO;
    let hinge = JointSpec {
        kind: JointKind::Hinge,
        axis: Vec3::new(0.0, 0.0, 1.0),
        stiffness,
        ..JointSpec::default()
    };
    let mass = MassProperties { mass: 1.0, principal: Vec3::splat(0.01), ..Default::default() };
    let body = BodySpec { mass, joints: vec![hinge], ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, body);
    (builder, body)
}

/// A copy that can be stepped.
struct Copy<T: Real> {
    model: Model<T>,
    state: State<T>,
    workspace: Workspace<T>,
}

impl<T: Real> Copy<T> {
    fn new(builder: &ModelBuilder) -> Self {
        let model = builder.build().unwrap_or_else(|error| panic!("{error}"));
        Self { state: State::new(&model), workspace: Workspace::new(&model), model }
    }

    /// What all sensors show after one more step.
    fn step(&mut self) -> &[T] {
        step(&self.model, &Stages::new(), &mut self.state, &mut self.workspace).unwrap();
        &self.state.sensor_values
    }

    /// How many readings of this sensor have arrived.
    fn samples(&self, sensor: usize) -> u32 {
        self.state.sensor_status(&self.model.sensors()[sensor]).samples
    }

    fn age(&self, sensor: usize) -> Option<u32> {
        self.state.sensor_status(&self.model.sensors()[sensor]).age
    }
}
