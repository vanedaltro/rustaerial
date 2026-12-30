//! Reads `model.json`, the model that `generate.py` exports from MuJoCo.

use rustaerial_math::{Quat, SpatialForce, Vec3};
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, Dynamics, EllipsoidSpec, FluidCoefficients, Integrator,
    JointKind, JointSpec, MassProperties, Model, ModelBuilder, MountSpec, Options, Range, State,
    TargetSpec,
};
use serde::Deserialize;
use serde::de::IgnoredAny;

use crate::propulsion::RotorsFile;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ModelFile {
    /// Where the file comes from. `generate.py --check` looks at that.
    #[serde(rename = "source")]
    _source: IgnoredAny,
    options: OptionsEntry,
    bodies: Vec<BodyEntry>,
    /// Left out if there are none, as in all files from before there were
    /// actuators.
    #[serde(default)]
    actuators: Vec<ActuatorEntry>,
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
    /// The exporter writes it only if it is off.
    #[serde(default = "yes")]
    implicit_damping: bool,
}

fn yes() -> bool {
    true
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
    #[serde(default)]
    actuator_force_range: Option<[f64; 2]>,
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
struct ActuatorEntry {
    name: String,
    target: TargetEntry,
    gear: [f64; 6],
    dynamics: DynamicsName,
    time_constant: f64,
    gain: [f64; 3],
    bias: [f64; 3],
    control_range: Option<[f64; 2]>,
    force_range: Option<[f64; 2]>,
    activation_range: Option<[f64; 2]>,
    acts_early: bool,
    damping: f64,
    armature: f64,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum TargetEntry {
    /// By the number of the joint in the model.
    Joint(usize),
    JointInParent(usize),
    Site {
        site: MountEntry,
        reference: Option<MountEntry>,
    },
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MountEntry {
    body: usize,
    position: [f64; 3],
    attitude: [f64; 4],
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum DynamicsName {
    None,
    Integrator,
    Filter,
    ExactFilter,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StartEntry {
    positions: Vec<f64>,
    velocities: Vec<f64>,
    joint_forces: Vec<f64>,
    body_forces: Vec<BodyForceEntry>,
    #[serde(default)]
    controls: Vec<f64>,
    #[serde(default)]
    activations: Vec<f64>,
}

/// A constant load at the centre of mass, in world axes.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyForceEntry {
    body: usize,
    force: [f64; 3],
    torque: [f64; 3],
}

/// Builds the model, with these rotors if there are any, and its state at the start.
pub fn parse(text: &str, rotors: Option<&RotorsFile>) -> Result<(Model<f64>, State<f64>), String> {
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
    let joints: Vec<_> = builder
        .bodies()
        .flat_map(|(body, spec)| (0..spec.joints.len()).map(move |joint| (body, joint)))
        .collect();
    let mut actuators = Vec::new();
    for entry in file.actuators {
        let name = entry.name.clone();
        let actuator = actuator_spec(entry, &handles, &joints);
        builder.add_actuator(
            actuator.ok_or_else(|| format!("actuator `{name}`: there is no such joint or body"))?,
        );
        actuators.push(name);
    }
    if let Some(rotors) = rotors {
        rotors.add(&mut builder, &actuators)?;
    }
    let model = builder.build::<f64>().map_err(|error| error.to_string())?;
    // Positions and forces are listed by MuJoCo's numbers.
    if handles.iter().enumerate().any(|(number, body)| model.body_number(*body) != Some(number)) {
        return Err("the bodies are not in the order of the compiled model".to_owned());
    }

    let mut state = State::new(&model);
    let StartEntry { positions, velocities, joint_forces, body_forces, controls, activations } =
        file.start;
    for (what, target, values) in [
        ("positions", &mut state.positions, positions),
        ("velocities", &mut state.velocities, velocities),
        ("joint_forces", &mut state.joint_forces, joint_forces),
        ("controls", &mut state.controls, controls),
        ("activations", &mut state.activations, activations),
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
    if let Some(rotors) = rotors {
        rotors.settle(&model, &mut state)?;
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
        implicit_damping: entry.implicit_damping,
        ..Options::default()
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
        actuator_force_range: entry.actuator_force_range.map(range),
        ..JointSpec::default()
    }
}

fn range([lower, upper]: [f64; 2]) -> Range<f64> {
    Range { lower, upper }
}

/// `None` if a number of a joint or body is too large.
fn actuator_spec(
    entry: ActuatorEntry,
    bodies: &[BodyHandle],
    joints: &[(BodyHandle, usize)],
) -> Option<ActuatorSpec> {
    let mount = |entry: &MountEntry| {
        Some(MountSpec {
            body: *bodies.get(entry.body)?,
            position: Vec3::from_array(entry.position),
            attitude: Quat::from_array(entry.attitude),
        })
    };
    let target = match &entry.target {
        TargetEntry::Joint(number) | TargetEntry::JointInParent(number) => {
            let &(body, joint) = joints.get(*number)?;
            let in_parent = matches!(entry.target, TargetEntry::JointInParent(_));
            TargetSpec::Joint { body, joint, in_parent }
        }
        TargetEntry::Site { site, reference } => TargetSpec::Site {
            site: mount(site)?,
            reference: match reference {
                Some(reference) => Some(mount(reference)?),
                None => None,
            },
        },
    };
    Some(ActuatorSpec {
        name: entry.name,
        target,
        gear: entry.gear,
        dynamics: match entry.dynamics {
            DynamicsName::None => Dynamics::None,
            DynamicsName::Integrator => Dynamics::Integrator,
            DynamicsName::Filter => Dynamics::Filter(entry.time_constant),
            DynamicsName::ExactFilter => Dynamics::ExactFilter(entry.time_constant),
        },
        gain: entry.gain,
        bias: entry.bias,
        control_range: entry.control_range.map(range),
        force_range: entry.force_range.map(range),
        activation_range: entry.activation_range.map(range),
        acts_early: entry.acts_early,
        damping: entry.damping,
        armature: entry.armature,
        ..ActuatorSpec::default()
    })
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
