//! Reads `model.json`, the model that `generate.py` exports from MuJoCo.

use rustaerial_math::{Quat, SpatialForce, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, EllipsoidSpec, FluidCoefficients, Integrator, JointKind, JointSpec,
    MassProperties, Model, ModelBuilder, Options, State,
};
use serde::Deserialize;
use serde::de::IgnoredAny;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ModelFile {
    /// Where the file comes from. `generate.py --check` looks at that.
    #[serde(rename = "source")]
    _source: IgnoredAny,
    options: OptionsEntry,
    bodies: Vec<BodyEntry>,
    start: StartEntry,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct OptionsEntry {
    timestep: f64,
    gravity: [f64; 3],
    integrator: IntegratorName,
    wind: [f64; 3],
    density: f64,
    viscosity: f64,
}

/// `MuJoCo`'s names.
#[derive(Deserialize)]
enum IntegratorName {
    Euler,
    #[serde(rename = "RK4")]
    RungeKutta4,
    #[serde(rename = "implicitfast")]
    ImplicitFast,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyEntry {
    name: String,
    /// 0 is the world, 1 the first body in the list.
    parent: usize,
    position: [f64; 3],
    attitude: [f64; 4],
    mass: f64,
    center: [f64; 3],
    principal_moments: [f64; 3],
    principal_attitude: [f64; 4],
    joints: Vec<JointEntry>,
    ellipsoids: Vec<EllipsoidEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct JointEntry {
    name: String,
    kind: JointName,
    axis: [f64; 3],
    anchor: [f64; 3],
    damping: f64,
    stiffness: f64,
    spring_reference: f64,
    reference: f64,
    armature: f64,
}

#[derive(Deserialize)]
#[serde(rename_all = "lowercase")]
enum JointName {
    Free,
    Ball,
    Hinge,
    Slide,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EllipsoidEntry {
    position: [f64; 3],
    attitude: [f64; 4],
    semi_axes: [f64; 3],
    /// Blunt drag, slender drag, angular drag, Kutta lift, Magnus lift.
    coefficients: [f64; 5],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StartEntry {
    positions: Vec<f64>,
    velocities: Vec<f64>,
    joint_forces: Vec<f64>,
    body_forces: Vec<BodyForceEntry>,
}

/// A constant load at the centre of mass, in world axes.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyForceEntry {
    body: usize,
    force: [f64; 3],
    torque: [f64; 3],
}

/// Builds the model and its state at the start.
pub fn parse(text: &str) -> Result<(Model<f64>, State<f64>), String> {
    let file: ModelFile = serde_json::from_str(text).map_err(|error| error.to_string())?;
    let mut builder = ModelBuilder::new();
    builder.options = options(&file.options);
    let mut handles = vec![BodyHandle::WORLD];
    for body in file.bodies {
        let parent = *handles.get(body.parent).ok_or_else(|| {
            format!("body `{}`: parent {} is not listed before it", body.name, body.parent)
        })?;
        handles.push(builder.add_body(parent, body_spec(body)));
    }
    let model = builder.build::<f64>().map_err(|error| error.to_string())?;
    // Positions and forces are listed by MuJoCo's numbers.
    if handles.iter().enumerate().any(|(number, body)| model.body_number(*body) != Some(number)) {
        return Err("the bodies are not in the order of the compiled model".to_owned());
    }

    let mut state = State::new(&model);
    let StartEntry { positions, velocities, joint_forces, body_forces } = file.start;
    for (what, target, values) in [
        ("positions", &mut state.positions, positions),
        ("velocities", &mut state.velocities, velocities),
        ("joint_forces", &mut state.joint_forces, joint_forces),
    ] {
        if values.len() != target.len() {
            let (found, expected) = (values.len(), target.len());
            return Err(format!("start: {found} {what}, but the model has {expected}"));
        }
        *target = values;
    }
    for load in body_forces {
        let target = state
            .body_forces
            .get_mut(load.body)
            .ok_or_else(|| format!("start: there is no body {}", load.body))?;
        *target = SpatialForce::new(Vec3::from_array(load.torque), Vec3::from_array(load.force));
    }
    Ok((model, state))
}

fn options(entry: &OptionsEntry) -> Options<f64> {
    Options {
        timestep: entry.timestep,
        gravity: Vec3::from_array(entry.gravity),
        integrator: match entry.integrator {
            IntegratorName::Euler => Integrator::Euler,
            IntegratorName::RungeKutta4 => Integrator::RungeKutta4,
            IntegratorName::ImplicitFast => Integrator::ImplicitFast,
        },
        wind: Vec3::from_array(entry.wind),
        density: entry.density,
        viscosity: entry.viscosity,
    }
}

fn body_spec(entry: BodyEntry) -> BodySpec {
    BodySpec {
        name: entry.name,
        position: Vec3::from_array(entry.position),
        attitude: Quat::from_array(entry.attitude),
        mass: MassProperties {
            mass: entry.mass,
            center: Vec3::from_array(entry.center),
            principal: Vec3::from_array(entry.principal_moments),
            attitude: Quat::from_array(entry.principal_attitude),
        },
        joints: entry.joints.into_iter().map(joint_spec).collect(),
        ellipsoids: entry.ellipsoids.iter().map(ellipsoid_spec).collect(),
    }
}

fn joint_spec(entry: JointEntry) -> JointSpec {
    JointSpec {
        name: entry.name,
        kind: match entry.kind {
            JointName::Free => JointKind::Free,
            JointName::Ball => JointKind::Ball,
            JointName::Hinge => JointKind::Hinge,
            JointName::Slide => JointKind::Slide,
        },
        axis: Vec3::from_array(entry.axis),
        anchor: Vec3::from_array(entry.anchor),
        damping: entry.damping,
        stiffness: entry.stiffness,
        spring_reference: entry.spring_reference,
        reference: entry.reference,
        armature: entry.armature,
    }
}

fn ellipsoid_spec(entry: &EllipsoidEntry) -> EllipsoidSpec {
    let [blunt_drag, slender_drag, angular_drag, kutta_lift, magnus_lift] = entry.coefficients;
    EllipsoidSpec {
        position: Vec3::from_array(entry.position),
        attitude: Quat::from_array(entry.attitude),
        semi_axes: Vec3::from_array(entry.semi_axes),
        coefficients: FluidCoefficients {
            blunt_drag,
            slender_drag,
            angular_drag,
            kutta_lift,
            magnus_lift,
        },
    }
}
