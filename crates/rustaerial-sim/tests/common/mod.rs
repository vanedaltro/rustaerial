//! A model that uses everything the engine has.

// Each test program uses only some of it.
#![allow(dead_code)]

use std::sync::Arc;

use rustaerial_math::{Mat3, Quat, Random, Real, SpatialForce, Vec3};
use rustaerial_model::aircraft::{
    AeroAxis, AeroTerm, Age, AircraftSpec, ContactKind, ContactSpec, Damping, EngineSpec,
    ExternalForceSpec, ExternalFrame, Geometry, Layer, Logic, Operation, Signal, Source, Timed,
    View,
};
use rustaerial_model::{
    ActuatorSpec, BatchState, BatterySpec, BodyHandle, BodySpec, CoefficientSpec, ContactFields,
    ContactMode, ContactReading, ContactReduction, ConvexMesh, DragSpec, Dynamics, EllipsoidSpec,
    EqualityKindSpec, EqualitySpec, ForceStage, Forces, HeightFieldSpec, Integrator, Interpolation,
    JointKind, JointSpec, Limit, MassProperties, Model, ModelBuilder, Motor, MountSpec, Place,
    Range, RayFields, RotorCommand, RotorDrive, RotorSpec, SensorErrors, SensorFault, SensorKind,
    SensorObjectSpec, SensorSpec, SensorTargetSpec, SensorTiming, ShapeSpec, Softness, Solid, Spin,
    StageInput, StageKind, Stages, State, TargetSpec, ZoneSpec,
};

pub const INTEGRATORS: [Integrator; 3] =
    [Integrator::Euler, Integrator::ImplicitFast, Integrator::RungeKutta4];

/// A winged drone with an arm of a ball, a hinge and a slide, in wind, with
/// actuators.
pub fn drone<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    Arc::new(drone_builder(integrator).build().unwrap())
}

/// An aircraft whose forces follow from its motion, from a number that each copy has, from
/// how fast its angle of attack changes, and from a force that is only known later in the
/// step.
pub fn aircraft<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    aircraft_with(integrator, |_| {})
}

/// The same aircraft after a change.
pub fn aircraft_with<T: Real>(
    integrator: Integrator,
    change: impl FnOnce(&mut AircraftSpec),
) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    let mass = MassProperties {
        mass: 40.0,
        principal: Vec3::new(5.0, 9.0, 13.0),
        ..MassProperties::default()
    };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let position = Vec3::new(0.0, 0.0, 500.0);
    let body = BodySpec { name: "body".into(), mass, joints, position, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, body);
    let geometry = Geometry {
        wing_area: 2.0,
        span: 4.0,
        chord: 0.5,
        reference_point: Vec3::new(0.02, 0.0, 0.0),
        ..Geometry::default()
    };
    let mut aircraft = AircraftSpec::new("glider", body, geometry);
    aircraft.properties.define("share", 0.05);
    let share = aircraft.properties.find("share", &[]).unwrap();
    let registers = &mut aircraft.registers;
    let share = registers.view(share);
    // Against the turn, as a tail works. The other sign would make it spin ever faster.
    let slows = View { factor: -1.0, ..View::plain(Source::Signal(Signal::AlphaRate)) };
    let slows = registers.view(slows);
    let mut signal = |signal| registers.view(View::plain(Source::Signal(signal)));
    let pressure = signal(Signal::DynamicForce);
    let terms = [
        (AeroAxis::Drag, pressure, share),
        (AeroAxis::Lift, pressure, signal(Signal::Alpha)),
        (AeroAxis::Side, pressure, signal(Signal::Beta)),
        // One of the step before.
        (AeroAxis::Pitch, signal(Signal::AeroForceZ), slows),
        (AeroAxis::Roll, signal(Signal::TotalForceY), share),
    ];
    for (axis, one, other) in terms {
        let value = registers.result();
        let inputs = [one, other, other];
        aircraft.aerodynamics.program.push(Operation::Multiply, inputs, value);
        aircraft.aerodynamics.terms.push(AeroTerm { axis, value, is_at_center: false });
    }
    slow_force(&mut aircraft);
    change(&mut aircraft);
    builder.add_aircraft(aircraft);
    Arc::new(builder.build().unwrap())
}

/// A force that follows the sideslip slowly, needs a function of the ground that needs it too, and
/// passes through tables: a part of each kind that functions can have.
fn slow_force(aircraft: &mut AircraftSpec) {
    let AircraftSpec { registers, tables, aerodynamics, ground, .. } = aircraft;
    let program = &mut aerodynamics.program;
    let beta = registers.view(View::plain(Source::Signal(Signal::Beta)));
    let alpha = registers.view(View::plain(Source::Signal(Signal::Alpha)));
    let (most, half) = (registers.constant(1.0), registers.constant(0.9));
    // Most of what it was in the step before.
    let before = registers.promise();
    let rest = program.compute(registers, Operation::Multiply, &[before, half]);
    let gust = program.compute(registers, Operation::Add, &[rest, beta]);
    registers.settle(before, gust);
    // The functions of the ground come after this one, so it has what they gave before.
    let before = registers.promise();
    let gust = program.compute(registers, Operation::Subtract, &[gust, before]);
    let late = ground.program.compute(registers, Operation::Multiply, &[gust, half]);
    registers.settle(before, late);
    let layer = |place: f64, size: f64| Layer {
        place,
        rows: vec![-0.1, 0.1],
        columns: vec![-2.0, 2.0],
        values: [1.0, 2.0, 3.0, 5.0].map(|value| size * value).to_vec(),
    };
    let table = tables.add(vec![layer(-1.0, 1.0), layer(1.0, 2.0)]);
    let found = program.compute(registers, Operation::Table(table), &[alpha, gust, beta]);
    let row = registers.row(program, &[most, found, gust, beta]);
    let chosen = program.compute(registers, Operation::Pick(3), &[most, row]);
    // Not to the side: this aircraft has no fin, so that would let it tumble ever faster.
    let axis = AeroAxis::Lift;
    aerodynamics.terms.push(AeroTerm { axis, value: chosen, is_at_center: true });
}

/// The engine with this number: a motor of 11 V at the nose with a propeller of 0.28 m, which pulls with `thrust` and takes
/// `power` as coefficients at any speed. Those with even numbers turn clockwise.
pub fn add_engine(aircraft: &mut AircraftSpec, number: usize, thrust: f64, power: f64) {
    let tables = [thrust, power].map(|value| {
        let values = vec![value; 2];
        let layer = Layer { place: 0.0, rows: vec![0.0, 1.0], columns: Vec::new(), values };
        aircraft.tables.add(vec![layer])
    });
    aircraft.add_engine(EngineSpec {
        number,
        place: Vec3::new(-0.5, 0.0, 0.0),
        shaft: Vec3::new(1.0, 0.0, 0.0),
        voltage: 11.0,
        speed_constant: 90.0,
        resistance: 0.05,
        no_load_current: 1.2,
        gear: 1.0,
        diameter: 0.28,
        inertia: 6e-5,
        is_clockwise: number % 2 == 0,
        is_gyro_reversed: false,
        tables,
        factors: [1.0, 1.0],
    });
}

/// The same aircraft with two engines and a control system, which has every kind of memory. One channel moves the
/// share of the drag and the throttle in each step. The other one runs in every third step while the number
/// `switch` is not zero, and gives it the late and delayed motion to follow.
pub fn controlled<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    aircraft_with(integrator, |aircraft| {
        for (name, start) in [("switch", 1.0), ("order", 0.05), ("runs", 0.0), ("slow-runs", 0.0)] {
            aircraft.properties.define(name, start);
        }
        // Two against each other, because this aircraft rolls ever faster when something turns it.
        add_engine(aircraft, 0, 0.1, 0.04);
        add_engine(aircraft, 1, 0.1, 0.04);
        let AircraftSpec { control, registers, properties, .. } = aircraft;
        let mut view = |name| properties.find(name, &[]).unwrap();
        let [share, switch, order, runs, slow_runs] =
            ["share", "switch", "order", "runs", "slow-runs"].map(&mut view);
        let signal = |signal| View::plain(Source::Signal(signal));
        let (one, tenth) = (registers.constant(1.0), registers.constant(0.1));
        let on = registers.constant(0.0);

        control.open(registers, 1, None);
        let wanted = control.read(registers, order, Age::Now);
        let old = control.read(registers, share, Age::Now);
        let gap = control.compute(registers, Operation::Subtract, &[wanted, old]);
        let part = control.compute(registers, Operation::Multiply, &[gap, tenth]);
        let new = control.compute(registers, Operation::Add, &[old, part]);
        assert!(control.write(registers, share, new));
        let full = control.compute(registers, Operation::Divide, &[new, tenth]);
        for throttle in ["fcs/throttle-pos-norm", "fcs/throttle-pos-norm[1]"] {
            let throttle = properties.find(throttle, &[]).unwrap();
            assert!(control.write(registers, throttle, full));
        }
        let count = control.read(registers, runs, Age::Now);
        let count = control.compute(registers, Operation::Add, &[count, one]);
        assert!(control.write(registers, runs, count));
        control.close();

        let switch = control.read(registers, switch, Age::Now);
        control.open(registers, 3, Some(switch));
        let alpha = control.read(registers, signal(Signal::Alpha), Age::Before);
        let side = control.read(registers, signal(Signal::Beta), Age::Earlier);
        let row = control.remember_row(registers, &[0.0; 5]).unwrap();
        let delay = Operation::Timed(Timed::Delay(4));
        let alpha = control.compute(registers, delay, &[alpha, row, on]);
        let sum = control.compute(registers, Operation::Add, &[alpha, side]);
        let sum = control.compute(registers, Operation::Absolute, &[sum]);
        let (low, high) = (registers.constant(0.02), registers.constant(0.08));
        let sum = control.compute(registers, Operation::Logic(Logic::Limit), &[sum, low, high]);
        assert!(control.write(registers, order, sum));
        let count = control.read(registers, slow_runs, Age::Now);
        let count = control.compute(registers, Operation::Add, &[count, one]);
        assert!(control.write(registers, slow_runs, count));
        control.close();
        control.finish(registers);
    })
}

/// An aircraft of 300 kg with a wheel at the nose that turns by itself, two main wheels of
/// which one brakes, a tail without a wheel, and a parachute that pulls with `pull` in N. It
/// begins just above the ground.
pub fn tricycle<T: Real>(integrator: Integrator, pull: f64) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.timestep = 1.0 / 240.0;
    let mass = MassProperties {
        mass: 300.0,
        principal: Vec3::new(200.0, 300.0, 400.0),
        ..MassProperties::default()
    };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let position = Vec3::new(0.0, 0.0, 1.0);
    let body = BodySpec { name: "body".into(), mass, joints, position, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, body);
    let mut aircraft = AircraftSpec::new("tricycle", body, Geometry::default());
    let brake = aircraft.registers.constant(0.3);
    let damping = Damping { coefficient: 2500.0, is_square: false };
    let point = ContactSpec {
        strut_axes: Mat3::IDENTITY,
        stiffness: 30_000.0,
        damping,
        rebound: damping,
        static_friction: 0.8,
        dynamic_friction: 0.5,
        rolling_friction: 0.02,
        ..ContactSpec::default()
    };
    // In the drawing, x points back, y to the right and z up.
    for (name, place, is_castered, brake) in [
        ("nose", Vec3::new(-1.5, 0.0, -1.0), true, None),
        ("left", Vec3::new(0.5, -1.0, -1.0), false, Some(brake)),
        ("right", Vec3::new(0.5, 1.0, -1.0), false, None),
    ] {
        let name = name.into();
        aircraft.add_contact(ContactSpec { name, place, is_castered, brake, ..point.clone() });
    }
    let place = Vec3::new(3.0, 0.0, -0.4);
    let kind = ContactKind::Point;
    aircraft.add_contact(ContactSpec { name: "tail".into(), kind, place, ..point });
    let size = Some(aircraft.registers.constant(pull));
    aircraft.add_external(&ExternalForceSpec {
        name: "parachute".into(),
        frame: ExternalFrame::Wind,
        direction: Vec3::new(-1.0, 0.0, 0.0),
        place: Some(Vec3::ZERO),
        size,
    });
    builder.add_aircraft(aircraft);
    Arc::new(builder.build().unwrap())
}

/// The same drone with sensors whose errors are not random. The random ones differ between
/// copies by intention.
pub fn drone_without_noise<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    let mut builder = drone_builder(integrator);
    for sensor in builder.sensors_mut() {
        let SensorErrors { scale, misalignment, bias, range, resolution, .. } = sensor.errors;
        sensor.errors = SensorErrors {
            scale,
            misalignment,
            bias,
            range,
            resolution,
            ..SensorErrors::default()
        };
    }
    Arc::new(builder.build().unwrap())
}

/// The same drone in a room that is so narrow that it hits the walls and itself. Its arm
/// has limits and friction loss.
pub fn drone_in_room<T: Real>(integrator: Integrator, contact: ContactMode) -> Arc<Model<T>> {
    let mut builder = drone_builder(integrator);
    builder.options.constraints.contact = contact;
    // Less than all balls and walls need, so that some contacts are left out.
    builder.options.constraints.contact_capacity = Some(3);
    let bodies: Vec<_> = builder.bodies().map(|(handle, _)| handle).collect();
    for (place, turn) in [(-0.25, 0.0), (0.25, std::f64::consts::PI)] {
        builder.add_shape(ShapeSpec {
            name: format!("wall at {place}"),
            position: Vec3::new(0.0, 0.0, place),
            attitude: Quat::from_rotation_vector(Vec3::new(turn, 0.0, 0.0)),
            ..ShapeSpec::default()
        });
    }
    for &body in &bodies {
        let solid = Solid::Sphere { radius: 0.1 };
        builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
    }
    for &body in &bodies[1..] {
        let joint = &mut builder.body_mut(body).unwrap().joints[0];
        let lower = if joint.kind == JointKind::Ball { 0.0 } else { -0.2 };
        joint.limit = Some(Limit::new(Range { lower, upper: 0.3 }));
        joint.friction_loss.force = 0.01;
    }
    let all: Vec<_> = [BodyHandle::WORLD].into_iter().chain(bodies.iter().copied()).collect();
    add_sensors_of_shapes(&mut builder, &all);
    Arc::new(builder.build().unwrap())
}

/// Two free bodies of each form in the middle of some terrain, so that all pairs of forms
/// touch.
pub fn pile<T: Real>(contact: ContactMode) -> Model<T> {
    let mut builder = ModelBuilder::new();
    builder.options.constraints.contact = contact;
    let corner = |i: u8| Vec3::new(f32::from(i % 2), f32::from(i / 2 % 2), f32::from(i / 4));
    let corners: Vec<_> = (0..8).map(|i| (corner(i) - Vec3::splat(0.5)) * 0.4).collect();
    builder.add_convex_mesh(ConvexMesh::new(&corners).unwrap());
    builder.add_height_field(HeightFieldSpec {
        rows: 30,
        columns: 30,
        half_lengths: [1.0; 2],
        depth: 0.5,
        heights: (0..900_u16).map(|i| f64::from(i * 7 % 5) * 0.01).collect(),
    });
    let half = Vec3::new(0.2, 0.25, 0.1);
    for solid in [
        Solid::Plane,
        Solid::HeightField(0),
        Solid::Sphere { radius: 0.2 },
        Solid::Capsule { radius: 0.1, half_length: 0.2 },
        Solid::Ellipsoid { semi_axes: half },
        Solid::Cylinder { radius: 0.2, half_length: 0.1 },
        Solid::Box { half_lengths: half },
        Solid::Mesh(0),
    ] {
        let is_ground = matches!(solid, Solid::Plane | Solid::HeightField(_));
        for _ in 0..if is_ground { 1 } else { 2 } {
            let mut body = BodyHandle::WORLD;
            if !is_ground {
                let principal = Vec3::splat(0.01);
                let mass = MassProperties { mass: 1.0, principal, ..MassProperties::default() };
                let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
                body = builder.add_body(body, BodySpec { mass, joints, ..BodySpec::default() });
            }
            builder.add_shape(ShapeSpec { solid, body, ..ShapeSpec::default() });
        }
    }
    builder.build().unwrap()
}

/// Lays the bodies of a [`pile`] on each other in turn, turned about the vertical axis, so
/// that flat faces touch.
pub fn stack<T: Real>(model: &Model<T>, states: &mut BatchState<T>) {
    for copy in 0..states.copies() {
        let mut random = Random::new(3, u32::try_from(copy).unwrap(), 0, 0);
        let mut next = |size: f64| T::from_f64((random.uniform::<f64>() - 0.5) * size);
        let mut state = State::new(model);
        let places = state.positions.as_chunks_mut::<7>().0;
        let count = places.len();
        for (number, place) in places.iter_mut().enumerate() {
            // Another order in each copy. These have no common divisor with the 12 bodies.
            let stride = [1, 5, 7, 11][copy / 12 % 4];
            let level = u32::try_from((stride * number + copy) % count).unwrap();
            // Two on each level, side by side but not apart.
            let side = if level % 2 == 0 { 0.12 } else { -0.12 };
            let height = 0.1 + 0.2 * f64::from(level / 2);
            place[0] = T::from_f64(side) + next(0.1);
            place[1] = next(0.1);
            place[2] = T::from_f64(height) + next(0.02);
            let turn = Vec3::new(next(0.02), next(0.02), next(6.0));
            place[3..].copy_from_slice(&Quat::from_rotation_vector(turn).to_array());
        }
        states.store(copy, &state).unwrap();
    }
}

fn drone_builder(integrator: Integrator) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.density = 1.2;
    builder.options.viscosity = 1.8e-5;
    builder.options.wind = Vec3::new(2.0, -1.0, 0.3);
    let mut bodies = vec![BodyHandle::WORLD];
    let kinds = [JointKind::Free, JointKind::Ball, JointKind::Hinge, JointKind::Slide];
    for (kind, mass) in kinds.into_iter().zip([1.5, 0.4, 0.3, 0.2]) {
        let is_free = kind == JointKind::Free;
        let joint = JointSpec {
            kind,
            axis: Vec3::new(0.2, 1.0, 0.1),
            stiffness: if is_free { 0.0 } else { 0.5 },
            damping: if is_free { 0.0 } else { 0.02 },
            armature: if is_free { 0.0 } else { 0.001 },
            ..JointSpec::default()
        };
        let wing =
            EllipsoidSpec { semi_axes: Vec3::new(0.1, 0.5, 0.01), ..EllipsoidSpec::default() };
        let body = BodySpec {
            position: Vec3::new(0.05, 0.0, -0.2),
            mass: MassProperties {
                mass,
                center: Vec3::new(0.02, 0.01, -0.1),
                principal: Vec3::new(0.004, 0.005, 0.003) * mass,
                ..MassProperties::default()
            },
            joints: vec![joint],
            // The other bodies use the box model.
            ellipsoids: if is_free { vec![wing] } else { Vec::new() },
            ..BodySpec::default()
        };
        bodies.push(builder.add_body(bodies[bodies.len() - 1], body));
    }
    add_actuators(&mut builder, &bodies);
    add_rotors(&mut builder, &bodies);
    add_sensors(&mut builder, &bodies);
    add_true_sensors(&mut builder, &bodies);
    builder
}

/// One for each way in which the damping of an actuator is implicit, with every
/// kind of dynamics.
fn add_actuators(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    let joint = |body: usize| TargetSpec::Joint { body: bodies[body], joint: 0, in_parent: false };
    let mount = |body: usize| MountSpec {
        body: bodies[body],
        position: Vec3::new(0.1, 0.02, 0.0),
        attitude: Quat::IDENTITY,
    };
    let site = |body, reference: Option<usize>| TargetSpec::Site {
        site: mount(body),
        reference: reference.map(mount),
    };
    let range = Some(Range { lower: -0.5, upper: 0.5 });
    for (target, dynamics, gain, bias) in [
        (site(1, None), Dynamics::ExactFilter(0.05), [20.0, 0.0, 0.0], [10.0, 0.0, -0.1]),
        (joint(2), Dynamics::None, [0.3, 0.0, 0.0], [0.0, -0.3, -0.01]),
        (joint(3), Dynamics::Integrator, [0.5, 0.0, 0.0], [0.0, -0.5, -0.02]),
        (joint(4), Dynamics::Filter(0.1), [2.0, 0.1, -0.1], [0.0, 0.0, -0.2]),
        (site(4, Some(1)), Dynamics::None, [1.0, 0.0, 0.0], [0.0, -1.0, -0.1]),
    ] {
        builder.add_actuator(ActuatorSpec {
            target,
            gear: [0.3, 0.1, 1.0, 0.02, 0.0, 0.01],
            dynamics,
            gain,
            bias,
            control_range: range,
            activation_range: range.filter(|_| dynamics.has_activation()),
            ..ActuatorSpec::default()
        });
    }
}

/// A rotor with a motor in the place of an actuator, one that shares its battery and
/// has a place of its own, one without a motor, and drag.
fn add_rotors(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    let battery = builder.add_battery(BatterySpec {
        name: "pack".into(),
        full_voltage: 12.6,
        empty_voltage: 9.6,
        capacity: 3000.0,
        resistance: 0.03,
    });
    let motor = Motor {
        speed_constant: 120.0,
        resistance: 0.1,
        no_load_current: 0.5,
        current_limit: Some(20.0),
    };
    let electric = RotorDrive::Motor { motor, battery };
    let mount = |body: usize, y: f64| MountSpec {
        body: bodies[body],
        position: Vec3::new(0.1, y, 0.05),
        attitude: Quat::new(0.9, 0.1, -0.2, 0.1),
    };
    for (body, is_replacement, command, drive) in [
        (1, true, RotorCommand::Thrust, electric),
        (4, false, RotorCommand::Throttle, electric),
        (1, false, RotorCommand::Thrust, RotorDrive::Lag(0.02)),
    ] {
        let place = mount(body, if is_replacement { 0.2 } else { -0.2 });
        let actuator = builder.add_actuator(ActuatorSpec {
            target: if is_replacement {
                TargetSpec::Site { site: place, reference: None }
            } else {
                TargetSpec::Nothing
            },
            gear: [0.0, 0.0, 2.0, 0.0, 0.0, 0.03],
            dynamics: if body == 4 { Dynamics::None } else { Dynamics::Filter(0.05) },
            ..ActuatorSpec::default()
        });
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: (!is_replacement).then_some(place),
            spin: Spin::Clockwise,
            command,
            diameter: 0.15,
            inertia: 1e-5,
            thrust: CoefficientSpec::Table(vec![[0.0, 0.12], [0.5, 0.06], [0.9, 0.0]]),
            power: CoefficientSpec::Table(vec![[0.0, 0.05], [0.9, 0.02]]),
            drive,
        });
    }
    let area = Vec3::new(0.01, 0.02, 0.03);
    builder.add_drag(DragSpec { body: bodies[3], area, coefficient: 1.1 });
}

/// One sensor of every kind that needs no shapes and limits, without errors.
fn add_true_sensors(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    builder.options.place = Some(Place {
        latitude: 0.8,
        longitude: 0.2,
        altitude: 400.0,
        year: Some(2027.0),
        ..Place::default()
    });
    let mount = |body: usize| MountSpec {
        body: bodies[body],
        position: Vec3::new(0.02, 0.03, -0.01),
        attitude: Quat::new(0.9, 0.1, -0.2, 0.1),
    };
    let joint = |body: usize| SensorTargetSpec::Joint { body: bodies[body], joint: 0 };
    let site = SensorTargetSpec::Site { site: mount(4), reference: None };
    let frame = SensorTargetSpec::Site { site: mount(4), reference: Some(mount(2)) };
    for (target, kinds) in [
        (
            site,
            &[
                SensorKind::Velocimeter,
                SensorKind::Magnetometer,
                SensorKind::Barometer,
                SensorKind::Airspeed,
                SensorKind::GpsPosition,
                SensorKind::GpsVelocity,
                SensorKind::RangeFinder,
                SensorKind::OpticalFlow,
                SensorKind::FrameAcceleration,
                SensorKind::FrameAngularAcceleration,
                SensorKind::Force,
                SensorKind::Torque,
            ][..],
        ),
        (
            frame,
            &[
                SensorKind::FramePosition,
                SensorKind::FrameAttitude,
                SensorKind::FrameZAxis,
                SensorKind::FrameVelocity,
                SensorKind::FrameAngularVelocity,
            ],
        ),
        (
            SensorTargetSpec::Body(bodies[2]),
            &[
                SensorKind::SubtreeCenter,
                SensorKind::SubtreeVelocity,
                SensorKind::SubtreeAngularMomentum,
            ],
        ),
        (
            joint(3),
            &[SensorKind::JointPosition, SensorKind::JointVelocity, SensorKind::JointActuatorForce],
        ),
        (joint(2), &[SensorKind::BallAttitude, SensorKind::BallAngularVelocity]),
        (
            SensorTargetSpec::Actuator(1),
            &[SensorKind::ActuatorLength, SensorKind::ActuatorVelocity, SensorKind::ActuatorForce],
        ),
        (SensorTargetSpec::Rotor(1), &[SensorKind::RotorSpeed]),
        (
            SensorTargetSpec::Battery(0),
            &[SensorKind::BatteryVoltage, SensorKind::BatteryCurrent, SensorKind::BatteryCharge],
        ),
        (
            SensorTargetSpec::Model,
            &[SensorKind::Clock, SensorKind::PotentialEnergy, SensorKind::KineticEnergy],
        ),
    ] {
        for &kind in kinds {
            add_true_sensor(builder, kind, target);
        }
    }
}

/// One of every kind that needs shapes and limits.
fn add_sensors_of_shapes(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    let place = MountSpec { body: bodies[4], position: Vec3::ZERO, attitude: Quat::IDENTITY };
    let zone = ZoneSpec { place, solid: Solid::Sphere { radius: 0.2 } };
    let limited = SensorTargetSpec::Joint { body: bodies[3], joint: 0 };
    let first = SensorObjectSpec::Subtree(bodies[2]);
    let between = SensorTargetSpec::Between {
        first,
        second: SensorObjectSpec::Body(BodyHandle::WORLD),
        reach: 1.0,
    };
    let fields =
        ContactFields { found: true, force: true, velocity: true, ..ContactFields::default() };
    let reading = |reduction| ContactReading { fields, count: 2, reduction };
    let touching = SensorTargetSpec::Contact { first, second: SensorObjectSpec::Anything };
    let wall = MountSpec { body: bodies[1], ..place };
    let rays = RayFields { distance: true, normal: true, ..RayFields::default() };
    for (kind, target) in [
        (SensorKind::JointLimitPosition, limited),
        (SensorKind::JointLimitVelocity, limited),
        (SensorKind::JointLimitForce, limited),
        (SensorKind::Touch, SensorTargetSpec::Zone(zone)),
        (SensorKind::InsideZone, SensorTargetSpec::SiteInZone { site: wall, zone }),
        (SensorKind::Contact(reading(ContactReduction::Strongest)), touching),
        (SensorKind::Contact(reading(ContactReduction::First)), touching),
        (SensorKind::Distance, between),
        (SensorKind::DistanceDirection, between),
        (SensorKind::DistancePoints, between),
        (SensorKind::RangeFinderData(rays), SensorTargetSpec::Site { site: wall, reference: None }),
    ] {
        add_true_sensor(builder, kind, target);
    }
}

fn add_true_sensor(builder: &mut ModelBuilder, kind: SensorKind, target: SensorTargetSpec) {
    builder.add_sensor(SensorSpec {
        name: String::new(),
        kind,
        target,
        errors: SensorErrors::default(),
        timing: SensorTiming::default(),
    });
}

/// Accelerometers and gyroscopes with every kind of error, rates and delays.
fn add_sensors(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    let errors = SensorErrors {
        scale: Vec3::new(1.01, 0.99, 1.02),
        misalignment: Vec3::new(0.01, -0.02, 0.03),
        bias: Vec3::new(0.1, 0.2, -0.1),
        bias_deviation: Vec3::splat(0.05),
        noise: Vec3::splat(0.001),
        noise_density: Vec3::splat(0.002),
        instability: Vec3::splat(0.01),
        drift: Vec3::splat(0.001),
        range: Some(Range { lower: -30.0, upper: 30.0 }),
        resolution: 0.001,
    };
    let slow = SensorTiming {
        period: 0.0125,
        phase: -0.003,
        delay: 0.03,
        interpolation: Interpolation::Cubic,
        history: None,
    };
    for (body, errors, timing) in [
        (1, errors, SensorTiming::default()),
        (4, errors, slow),
        (3, SensorErrors::default(), SensorTiming { delay: 0.006, ..SensorTiming::default() }),
    ] {
        for kind in [SensorKind::Accelerometer, SensorKind::Gyroscope] {
            let site = MountSpec {
                body: bodies[body],
                position: Vec3::new(0.02, 0.03, -0.01),
                attitude: Quat::new(0.9, 0.1, -0.2, 0.1),
            };
            builder.add_sensor(SensorSpec {
                name: String::new(),
                kind,
                target: SensorTargetSpec::Site { site, reference: None },
                errors,
                timing,
            });
        }
    }
}

/// Gives every copy its own start, applied forces and masses.
pub fn scatter<T: Real>(model: &Model<T>, states: &mut BatchState<T>) {
    for copy in 0..states.copies() {
        states.store(copy, &start(model, copy)).unwrap();
    }
}

/// The start of one copy.
pub fn start<T: Real>(model: &Model<T>, copy: usize) -> State<T> {
    let mut random = Random::new(1, u32::try_from(copy).unwrap(), 0, 0);
    let mut next = |size: f64| T::from_f64((random.uniform::<f64>() - 0.5) * size);
    let mut state = State::new(model);
    let turn = Vec3::new(next(4.0), next(4.0), next(4.0));
    state.positions[3..7].copy_from_slice(&Quat::from_rotation_vector(turn).to_array());
    for value in &mut state.velocities {
        *value = next(4.0);
    }
    for value in &mut state.joint_forces[6..] {
        *value = next(0.1);
    }
    for value in state.controls.iter_mut().chain(&mut state.activations) {
        *value = next(1.5);
    }
    state.body_forces[1] =
        SpatialForce::new(Vec3::ZERO, Vec3::new(next(5.0), next(5.0), next(30.0)));
    state.masses[4].mass += next(0.2);
    for rotor in &mut state.rotors {
        rotor.speed = T::from_f64(300.0) + next(400.0);
        rotor.effectiveness = T::ONE - next(1.0).abs();
    }
    let faults = [
        SensorFault::None,
        SensorFault::Frozen,
        SensorFault::Dropped,
        SensorFault::Biased(Vec3::splat(T::ONE)),
    ];
    for (sensor, fault) in state.sensor_faults.iter_mut().enumerate() {
        *fault = faults[(copy + sensor) % 7 % 4];
    }
    state.batteries[0].charge_used = T::from_f64(1500.0) + next(2900.0);
    state
}

/// Random gusts, different for each copy and step.
pub struct Gusts;

impl<T: Real> ForceStage<T> for Gusts {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let mut random = input.state.random(0);
        let mut next = || random.uniform::<T>() - T::HALF;
        let force = Vec3::new(next(), next(), next());
        forces.bodies_mut()[1].add_force(force, Vec3::ZERO);
    }
}

pub fn gusts<T: Real>() -> Stages<T> {
    let mut stages = Stages::new();
    stages.add(StageKind::Aerodynamics, Gusts);
    stages
}

/// A carrier of 1 kg and a load of 0.3 kg half a metre below it, which a weld can hold.
pub fn carrier<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    Arc::new(carrier_builder(integrator).build().unwrap())
}

/// The same, to change it.
pub fn carrier_builder(integrator: Integrator) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.gravity = Vec3::ZERO;
    let mut body = |mass, height| {
        let mass = MassProperties {
            mass,
            principal: Vec3::new(0.01, 0.02, 0.015) * mass,
            ..MassProperties::default()
        };
        let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
        let position = Vec3::new(0.0, 0.0, height);
        builder
            .add_body(BodyHandle::WORLD, BodySpec { mass, joints, position, ..BodySpec::default() })
    };
    let (carrier, load) = (body(1.0, 0.5), body(0.3, 0.0));
    let place =
        |body, z| MountSpec { body, position: Vec3::new(0.0, 0.0, z), attitude: Quat::IDENTITY };
    builder.add_equality(EqualitySpec {
        name: "hook".into(),
        kind: EqualityKindSpec::Weld {
            places: [place(carrier, -0.5), place(load, 0.0)],
            torque_scale: 1.0,
        },
        softness: Softness::default(),
        is_active: false,
    });
    builder
}
