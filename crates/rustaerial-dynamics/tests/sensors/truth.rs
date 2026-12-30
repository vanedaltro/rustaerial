//! What all sensors that MuJoCo also has show, for whole scenes. `tests/data/truth.py` made
//! the scenes and the readings.

use rustaerial_dynamics::{measure, step};
use rustaerial_math::{Quat, Random, Real, SpatialForce, Vec3};
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, Cone, ContactFields, ContactReading, ContactReduction,
    ConvexMesh, Dimensions, HeightFieldSpec, Integrator, Interpolation, JointKind, JointSpec,
    Limit, MassProperties, ModelBuilder, MountSpec, Range, RayFields, SensorErrors, SensorForm,
    SensorKind, SensorObjectSpec, SensorSpec, SensorTargetSpec, SensorTiming, ShapeSpec, Solid,
    Stages, State, TargetSpec, Visibility, ZoneSpec,
};
use serde_json::Value;

use crate::{Copy, numbers};

fn stored() -> Value {
    serde_json::from_str(include_str!("../data/truth.json")).unwrap()
}

fn list(value: &Value) -> &[Value] {
    value.as_array().unwrap()
}

fn index(value: &Value) -> usize {
    usize::try_from(value.as_u64().unwrap()).unwrap()
}

fn array<const N: usize>(value: &Value) -> [f64; N] {
    numbers(value).try_into().unwrap()
}

fn vector(value: &Value) -> Vec3<f64> {
    Vec3::from_array(array(value))
}

fn number(value: &Value) -> f64 {
    value.as_f64().unwrap_or(0.0)
}

fn range(value: &Value) -> Option<Range<f64>> {
    value.is_array().then(|| array(value)).map(|[lower, upper]| Range { lower, upper })
}

fn place(value: &Value) -> (Vec3<f64>, Quat<f64>) {
    let [x, y, z, a, b, c, d] = array(value);
    (Vec3::new(x, y, z), Quat::new(a, b, c, d))
}

fn solid(shape: &Value) -> Solid {
    let [x, y, z] = array(&shape["size"]);
    match shape["form"].as_str().unwrap() {
        "plane" => Solid::Plane,
        "hfield" => Solid::HeightField(0),
        "sphere" => Solid::Sphere { radius: x },
        "capsule" => Solid::Capsule { radius: x, half_length: y },
        "ellipsoid" => Solid::Ellipsoid { semi_axes: Vec3::new(x, y, z) },
        "cylinder" => Solid::Cylinder { radius: x, half_length: y },
        "box" => Solid::Box { half_lengths: Vec3::new(x, y, z) },
        _ => Solid::Mesh(0),
    }
}

fn joint(joint: &Value) -> JointSpec {
    let kind = match joint["type"].as_str().unwrap() {
        "free" => JointKind::Free,
        "ball" => JointKind::Ball,
        "hinge" => JointKind::Hinge,
        _ => JointKind::Slide,
    };
    let limit = range(&joint["range"])
        .map(|range| Limit { margin: number(&joint["margin"]), ..Limit::new(range) });
    JointSpec {
        kind,
        axis: vector(&joint["axis"]),
        anchor: vector(&joint["pos"]),
        damping: number(&joint["damping"]),
        stiffness: number(&joint["stiffness"]),
        spring_reference: number(&joint["springref"]),
        reference: number(&joint["ref"]),
        armature: number(&joint["armature"]),
        limit,
        ..JointSpec::default()
    }
}

fn body(body: &Value) -> BodySpec {
    let (position, attitude) = place(&body["place"]);
    let [mass, x, y, z, a, b, c, q, r, s, t] = array(&body["mass"]);
    BodySpec {
        position,
        attitude,
        mass: MassProperties {
            mass,
            center: Vec3::new(x, y, z),
            principal: Vec3::new(a, b, c),
            attitude: Quat::new(q, r, s, t),
        },
        joints: list(&body["joints"]).iter().map(joint).collect(),
        ..BodySpec::default()
    }
}

/// A scene while its model is being built.
struct Scene<'a> {
    scene: &'a Value,
    /// The world comes first.
    bodies: Vec<BodyHandle>,
}

impl Scene<'_> {
    fn mount(&self, one: &Value) -> MountSpec {
        let (position, attitude) = place(&one["place"]);
        MountSpec { body: self.bodies[index(&one["body"])], position, attitude }
    }

    fn site(&self, number: &Value) -> MountSpec {
        self.mount(&self.scene["sites"][index(number)])
    }

    fn zone(&self, number: &Value) -> ZoneSpec {
        let zone = &self.scene["zones"][index(number)];
        ZoneSpec { place: self.mount(zone), solid: solid(zone) }
    }

    fn joint(&self, joint: &Value) -> (BodyHandle, usize) {
        (self.bodies[index(&joint[0])], index(&joint[1]))
    }

    fn object(&self, object: &Value) -> SensorObjectSpec {
        let body = || self.bodies[index(&object[1])];
        match object[0].as_str() {
            None => SensorObjectSpec::Anything,
            Some("geom") => SensorObjectSpec::Shape(index(&object[1])),
            Some("body") => SensorObjectSpec::Body(body()),
            Some("subtree") => SensorObjectSpec::Subtree(body()),
            Some(_) => SensorObjectSpec::Zone(self.zone(&object[1])),
        }
    }

    fn shape(&self, shape: &Value) -> ShapeSpec {
        let MountSpec { body, position, attitude } = self.mount(shape);
        let solid = solid(shape);
        let [x, y, _] = array(&shape["size"]);
        let visibility = if shape["hidden"] == true {
            Visibility::Hidden
        } else if solid == Solid::Plane && x > 0.0 {
            Visibility::Within([x, y])
        } else {
            Visibility::Full
        };
        let dimensions = match shape["condim"].as_u64() {
            Some(1) => Dimensions::Frictionless,
            Some(4) => Dimensions::Spinning,
            Some(6) => Dimensions::Rolling,
            _ => Dimensions::Sliding,
        };
        ShapeSpec { body, position, attitude, solid, visibility, dimensions, ..Default::default() }
    }

    fn actuator(&self, actuator: &Value) -> ActuatorSpec {
        let target = if actuator["site"].is_u64() {
            TargetSpec::Site { site: self.site(&actuator["site"]), reference: None }
        } else {
            let (body, joint) = self.joint(&actuator["joint"]);
            TargetSpec::Joint { body, joint, in_parent: false }
        };
        ActuatorSpec {
            target,
            gear: array(&actuator["gear"]),
            gain: array(&actuator["gain"]),
            bias: array(&actuator["bias"]),
            force_range: range(&actuator["range"]),
            ..ActuatorSpec::default()
        }
    }

    fn target(&self, sensor: &Value) -> SensorTargetSpec {
        let has = |name: &str| !sensor[name].is_null();
        if has("between") {
            let [first, second] = [0, 1].map(|side| self.object(&sensor["between"][side]));
            return match sensor["reach"].as_f64() {
                Some(reach) => SensorTargetSpec::Between { first, second, reach },
                None => SensorTargetSpec::Contact { first, second },
            };
        }
        if has("site") {
            let site = self.site(&sensor["site"]);
            if has("zone") {
                return SensorTargetSpec::SiteInZone { site, zone: self.zone(&sensor["zone"]) };
            }
            let reference = has("reference").then(|| self.site(&sensor["reference"]));
            return SensorTargetSpec::Site { site, reference };
        }
        if has("zone") {
            SensorTargetSpec::Zone(self.zone(&sensor["zone"]))
        } else if has("joint") {
            let (body, joint) = self.joint(&sensor["joint"]);
            SensorTargetSpec::Joint { body, joint }
        } else if has("actuator") {
            SensorTargetSpec::Actuator(index(&sensor["actuator"]))
        } else if has("body") {
            SensorTargetSpec::Body(self.bodies[index(&sensor["body"])])
        } else {
            SensorTargetSpec::Model
        }
    }
}

fn kind(sensor: &Value) -> SensorKind {
    match sensor["type"].as_str().unwrap() {
        "accelerometer" => SensorKind::Accelerometer,
        "gyro" => SensorKind::Gyroscope,
        "velocimeter" => SensorKind::Velocimeter,
        "magnetometer" => SensorKind::Magnetometer,
        "rangefinder" => SensorKind::RangeFinderData(RayFields {
            distance: true,
            direction: true,
            origin: true,
            point: true,
            normal: true,
            depth: true,
        }),
        "force" => SensorKind::Force,
        "torque" => SensorKind::Torque,
        "framepos" => SensorKind::FramePosition,
        "framequat" => SensorKind::FrameAttitude,
        "framexaxis" => SensorKind::FrameXAxis,
        "frameyaxis" => SensorKind::FrameYAxis,
        "framezaxis" => SensorKind::FrameZAxis,
        "framelinvel" => SensorKind::FrameVelocity,
        "frameangvel" => SensorKind::FrameAngularVelocity,
        "framelinacc" => SensorKind::FrameAcceleration,
        "frameangacc" => SensorKind::FrameAngularAcceleration,
        "subtreecom" => SensorKind::SubtreeCenter,
        "subtreelinvel" => SensorKind::SubtreeVelocity,
        "subtreeangmom" => SensorKind::SubtreeAngularMomentum,
        "jointpos" => SensorKind::JointPosition,
        "jointvel" => SensorKind::JointVelocity,
        "jointactuatorfrc" => SensorKind::JointActuatorForce,
        "ballquat" => SensorKind::BallAttitude,
        "ballangvel" => SensorKind::BallAngularVelocity,
        "jointlimitpos" => SensorKind::JointLimitPosition,
        "jointlimitvel" => SensorKind::JointLimitVelocity,
        "jointlimitfrc" => SensorKind::JointLimitForce,
        "actuatorpos" => SensorKind::ActuatorLength,
        "actuatorvel" => SensorKind::ActuatorVelocity,
        "actuatorfrc" => SensorKind::ActuatorForce,
        "touch" => SensorKind::Touch,
        "insidesite" => SensorKind::InsideZone,
        "distance" => SensorKind::Distance,
        "normal" => SensorKind::DistanceDirection,
        "fromto" => SensorKind::DistancePoints,
        "clock" => SensorKind::Clock,
        "e_potential" => SensorKind::PotentialEnergy,
        "e_kinetic" => SensorKind::KineticEnergy,
        "contact" => SensorKind::Contact(ContactReading {
            fields: ContactFields {
                found: true,
                force: true,
                torque: true,
                distance: true,
                position: true,
                normal: true,
                tangent: true,
                ..ContactFields::default()
            },
            count: u16::try_from(index(&sensor["num"])).unwrap(),
            reduction: match sensor["reduce"].as_str().unwrap() {
                "none" => ContactReduction::First,
                "mindist" => ContactReduction::Nearest,
                "maxforce" => ContactReduction::Strongest,
                _ => ContactReduction::Total,
            },
        }),
        other => panic!("{other}"),
    }
}

fn builder(stored: &Value, scene: &Value, integrator: &str) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = match integrator {
        "Euler" => Integrator::Euler,
        "RK4" => Integrator::RungeKutta4,
        _ => Integrator::ImplicitFast,
    };
    builder.options.magnetic_field = vector(&scene["magnetic"]);
    let constraints = &mut builder.options.constraints;
    constraints.cone = if scene["cone"] == "elliptic" { Cone::Elliptic } else { Cone::Pyramidal };
    constraints.iterations = 200;
    constraints.tolerance = 1e-14;
    constraints.line_iterations = 100;
    constraints.line_tolerance = 1e-6;
    constraints.convex_iterations = 200;
    constraints.convex_tolerance = 1e-12;
    let vertices: Vec<_> = list(&scene["mesh"]).iter().map(|v| vector(v).cast()).collect();
    builder.add_convex_mesh(ConvexMesh::new(&vertices).unwrap());
    builder.add_height_field(HeightFieldSpec {
        rows: 5,
        columns: 6,
        half_lengths: [0.6, 0.5],
        heights: list(&stored["field"]).iter().flat_map(numbers).map(|z| 0.3 * z).collect(),
        depth: 0.1,
    });
    let mut parts = Scene { scene, bodies: vec![BodyHandle::WORLD] };
    for one in list(&scene["bodies"]) {
        let parent = parts.bodies[index(&one["parent"])];
        parts.bodies.push(builder.add_body(parent, body(one)));
    }
    for shape in list(&scene["shapes"]) {
        builder.add_shape(parts.shape(shape));
    }
    for actuator in list(&scene["actuators"]) {
        builder.add_actuator(parts.actuator(actuator));
    }
    for sensor in list(&scene["sensors"]) {
        builder.add_sensor(SensorSpec {
            name: String::new(),
            kind: kind(sensor),
            target: parts.target(sensor),
            errors: SensorErrors::default(),
            timing: SensorTiming {
                delay: number(&sensor["delay"]),
                interpolation: match sensor["interp"].as_str() {
                    Some("linear") => Interpolation::Linear,
                    Some("cubic") => Interpolation::Cubic,
                    _ => Interpolation::Hold,
                },
                history: sensor["delay"].is_number().then_some(8),
                ..SensorTiming::default()
            },
        });
    }
    builder
}

fn copy<T: Real>(builder: &ModelBuilder, start: &Value) -> Copy<T> {
    let mut copy = Copy::<T>::new(builder);
    if start.is_null() {
        return copy;
    }
    let state = &mut copy.state;
    let all = |name: &str| numbers(&start[name]).into_iter().map(T::from_f64).collect::<Vec<_>>();
    state.positions = all("positions");
    state.velocities = all("velocities");
    state.joint_forces = all("joint_forces");
    state.controls = all("controls");
    for (own, stored) in state.body_forces[1..].iter_mut().zip(list(&start["body_forces"])) {
        let [x, y, z, a, b, c] = array(stored).map(T::from_f64);
        *own = SpatialForce::new(Vec3::new(a, b, c), Vec3::new(x, y, z));
    }
    copy
}

/// Compares all sensors of all scenes, for so many steps, and gives those that differ by more
/// than a limit, relative to numbers above one.
fn differences<T: Real>(steps: usize, limit: f64) -> Vec<String> {
    let stored = stored();
    let mut found = Vec::new();
    for scene in list(&stored["scenes"]) {
        for (integrator, rows) in scene["rows"].as_object().unwrap() {
            let mut copy = copy::<T>(&builder(&stored, scene, integrator), &scene["state"]);
            for (at, row) in list(rows).iter().take(steps).enumerate() {
                step(&copy.model, &Stages::new(), &mut copy.state, &mut copy.workspace).unwrap();
                let expected = numbers(row);
                assert_eq!(expected.len(), copy.state.sensor_values.len());
                let sensors = copy.model.sensors().iter().zip(list(&scene["sensors"]));
                for (sensor, description) in sensors {
                    let ours: Vec<f64> = copy.state.sensor_values[sensor.values.clone()]
                        .iter()
                        .map(|value| value.to_f64())
                        .collect();
                    let expected = &expected[sensor.values.clone()];
                    let is_attitude = sensor.kind.info().form == SensorForm::Attitude;
                    assert!(!is_attitude || expected.len() == 4);
                    let errors = ours.iter().zip(expected);
                    let errors = errors.map(|(a, b)| (a - b).abs() / b.abs().max(1.0));
                    // The distance itself is exact to 1e-12, but on round shapes a point can
                    // then be off by about the root of that.
                    let limit = if scene["name"] == "distances" { limit * 10.0 } else { limit };
                    // NaN does not pass.
                    if !errors.clone().all(|error| error <= limit) {
                        let error = errors.fold(0.0, f64::max);
                        let name = &scene["name"];
                        found.push(format!(
                            "{name} {integrator} step {at} {description}: {error:e}\n  \
                             ours {ours:?}\n  MuJoCo {expected:?}"
                        ));
                    }
                }
            }
        }
    }
    found
}

/// States that nobody would choose, in which much coincides or overlaps.
fn odd_states_give_numbers<T: Real>() {
    let stored = stored();
    let scene = &stored["scenes"][0];
    let builder = builder(&stored, scene, "implicitfast");
    let mut copy = copy::<T>(&builder, &scene["state"]);
    let mut random = Random::new(5, 0, 0, 0);
    for round in 0..2000 {
        let mut state = State::new(&copy.model);
        let sizes = [0.0, 1e-20, 1e-3, 1.0, 3.0];
        let size = sizes[round % 5];
        let mut next = || T::from_f64((random.uniform::<f64>() - 0.5) * size);
        // Coordinates that are zero or multiples of a tenth meet more often.
        for (at, value) in state.positions.iter_mut().enumerate() {
            let is_attitude = matches!(at, 3..7 | 9..13 | 18..22);
            let some = next();
            let tenths = (some * T::from_f64(10.0)).floor() / T::from_f64(10.0);
            *value += if is_attitude || round % 2 == 0 { some } else { tenths };
        }
        for value in &mut state.velocities {
            *value = next();
        }
        copy.state = state;
        copy.step();
        assert!(copy.state.sensor_values.iter().all(|value| value.is_finite()), "round {round}");
        let truth = measure(&copy.model, &Stages::new(), &copy.state, &mut copy.workspace);
        assert!(truth.unwrap().iter().all(|value| value.is_finite()), "round {round}");
    }
}

#[test]
fn no_sensor_shows_anything_but_a_number() {
    odd_states_give_numbers::<f64>();
    odd_states_give_numbers::<f32>();
}

#[test]
fn all_sensors_show_what_mujoco_shows() {
    let found = differences::<f64>(usize::MAX, 1e-7);
    assert!(found.is_empty(), "{} differ:\n{}", found.len(), found.join("\n"));
    // In 32 bit the start is enough: afterwards the motion itself differs.
    let found = differences::<f32>(1, 1e-3);
    assert!(found.is_empty(), "{} differ:\n{}", found.len(), found.join("\n"));
}
