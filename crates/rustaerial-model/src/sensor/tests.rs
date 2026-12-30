use rustaerial_math::{Quat, Vec3};

use crate::*;

fn spec(kind: SensorKind, target: SensorTargetSpec) -> SensorSpec {
    SensorSpec {
        name: String::new(),
        kind,
        target,
        errors: SensorErrors::default(),
        timing: SensorTiming::default(),
    }
}

fn site(body: BodyHandle) -> SensorTargetSpec {
    let site = MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY };
    SensorTargetSpec::Site { site, reference: None }
}

/// Two sensors with a memory.
pub(crate) fn add_sensors(builder: &mut ModelBuilder) {
    let body = builder.bodies().next().map_or(BodyHandle::WORLD, |(body, _)| body);
    let mut gyroscope = spec(SensorKind::Gyroscope, site(body));
    gyroscope.name = "gyro".into();
    gyroscope.timing.delay = 0.005;
    gyroscope.errors.bias = Vec3::new(1.0, 2.0, 3.0);
    let mut accelerometer = spec(SensorKind::Accelerometer, site(BodyHandle::WORLD));
    accelerometer.name = "accelerometer".into();
    accelerometer.errors.instability = Vec3::splat(1.0);
    accelerometer.timing = SensorTiming { period: 0.005, phase: -0.004, ..Default::default() };
    builder.add_sensor(gyroscope);
    builder.add_sensor(accelerometer);
}

#[test]
fn sensors_stand_in_the_order_in_which_they_were_added() {
    let mut builder = ModelBuilder::new();
    add_sensors(&mut builder);
    let model = builder.build::<f64>().unwrap();
    let [gyroscope, accelerometer] = model.sensors() else { panic!() };
    assert_eq!((model.sensor_named("accelerometer"), model.sensor_name(0)), (Some(1), "gyro"));
    assert_eq!((&gyroscope.values, &accelerometer.values), (&(0..3), &(3..6)));
    assert_eq!(model.sensor_value_count(), 6);
    // Its bias, and three slots for 2.5 steps: two on their way and the one that is shown.
    assert_eq!(gyroscope.chain.slots, 3);
    assert_eq!(gyroscope.memory, 0..7 + 3 + 3 * (1 + 3));
    assert_eq!(accelerometer.memory.len(), 7 + 3 + 3 * SLOW_PROCESSES);
    assert_eq!(model.sensor_memory()[gyroscope.bias()], [1.0, 2.0, 3.0]);
    // It is due after 1 ms. So the second step measures, one of two parts of a step late.
    let memory = |at| model.sensor_memory()[accelerometer.memory.start + at];
    assert_eq!([memory(SensorMemory::WAIT), memory(SensorMemory::EARLY)], [1.0, 1.0]);
    assert_eq!(accelerometer.chain.period, SensorPeriod { whole: 2.0, part: 1.0, parts: 2.0 });

    let state = State::new(&model);
    assert_eq!(state.sensor_memory, model.sensor_memory());
    assert_eq!(state.sensor_status(gyroscope), SensorStatus { samples: 0, age: None });
}

#[test]
fn a_ring_is_as_long_as_the_delay_needs() {
    let slots = |delay: f64, period: f64, interpolation, history| {
        let mut builder = ModelBuilder::new();
        let mut spec = spec(SensorKind::Gyroscope, site(BodyHandle::WORLD));
        let timestep = builder.options.timestep;
        let (delay, period) = (delay * timestep, period * timestep);
        spec.timing = SensorTiming { period, phase: 0.0, delay, interpolation, history };
        builder.add_sensor(spec);
        builder.build::<f32>().unwrap().sensors()[0].chain.slots
    };
    let hold = Interpolation::Hold;
    assert_eq!(slots(0.0, 0.0, hold, None), 0);
    // Without a delay, a history has nothing to do.
    assert_eq!(slots(0.0, 0.0, hold, Some(5)), 0);
    assert_eq!(slots(0.3, 0.0, hold, None), 1);
    assert_eq!(slots(1.0, 0.0, hold, None), 1);
    assert_eq!(slots(10.0, 0.0, hold, None), 10);
    assert_eq!(slots(10.0, 0.0, Interpolation::Cubic, None), 11);
    assert_eq!(slots(10.0, 5.0, hold, None), 3);
    assert_eq!(slots(10.0, 0.0, hold, Some(4)), 4);
    assert_eq!(slots(10.0, 0.0, hold, Some(usize::MAX)), 10);
}

#[test]
fn periods_are_the_fractions_that_were_meant() {
    let period = |period: f64, timestep: f64| {
        let mut builder = ModelBuilder::new();
        builder.options.timestep = timestep;
        let mut spec = spec(SensorKind::Gyroscope, site(BodyHandle::WORLD));
        spec.timing.period = period;
        builder.add_sensor(spec);
        let SensorPeriod { whole, part, parts } =
            builder.build::<f32>().unwrap().sensors()[0].chain.period;
        [whole, part, parts]
    };
    assert_eq!(period(0.0, 0.002), [1.0, 0.0, 1.0]);
    assert_eq!(period(0.0015, 0.002), [1.0, 0.0, 1.0]);
    assert_eq!(period(0.01, 0.002), [5.0, 0.0, 1.0]);
    assert_eq!(period(1.0 / 150.0, 0.005), [1.0, 1.0, 3.0]);
    assert_eq!(period(1.0 / 24.0, 0.002), [20.0, 5.0, 6.0]);
    assert_eq!(period(1.0 / 149.99, 0.005), [1.0, 5001.0, 14999.0]);
    assert_eq!(period(1.0 / 0.007, 0.001), [142_857.0, 1.0, 7.0]);
    // Even if nobody could have meant one.
    let steps = std::f64::consts::PI;
    let [whole, part, parts] = period(steps * 0.002, 0.002).map(f64::from);
    assert!((whole + part / parts - steps).abs() < 1e-13 && parts < 8_388_608.0);
}

#[test]
fn faults_survive_storage() {
    let bias = Vec3::new(1.0, 2.0, 3.0);
    for fault in
        [SensorFault::None, SensorFault::Frozen, SensorFault::Dropped, SensorFault::Biased(bias)]
    {
        assert_eq!(SensorFault::from_array(fault.to_array()), fault);
    }
    for strange in [f64::NAN, -1.0, 4.0, f64::INFINITY] {
        assert_eq!(SensorFault::from_array([strange, 0.0, 0.0, 0.0]), SensorFault::None);
    }
}

/// The first problem of a sensor, or nothing.
fn problem(change: impl FnOnce(&mut SensorSpec)) -> String {
    let mut builder = ModelBuilder::new();
    let mut spec = spec(SensorKind::Gyroscope, site(BodyHandle::WORLD));
    change(&mut spec);
    builder.add_sensor(spec);
    builder.build::<f32>().map_or_else(|error| error.to_string(), |_| String::new())
}

#[test]
#[allow(clippy::cognitive_complexity, reason = "it is a list")]
fn bad_sensors_are_named() {
    let has = |change: fn(&mut SensorSpec), text: &str| {
        let found = problem(change);
        assert!(found.starts_with("sensor 0 '") && found.contains(text), "{found:?}: {text}");
    };
    assert_eq!(problem(|_| {}), "");
    has(|s| s.target = SensorTargetSpec::Model, "belongs to a place in a body");
    has(|s| s.target = site(BodyHandle(1)), "no such body");
    has(
        |s| {
            let SensorTargetSpec::Site { site, reference } = &mut s.target else { return };
            *reference = Some(*site);
        },
        "no reference",
    );
    has(|s| s.errors.bias.x = f64::NAN, "bias must be");
    has(|s| s.errors.scale.y = 1e13, "bias must be");
    has(|s| s.errors.noise = Vec3::new(0.0, -1.0, 0.0), "noise");
    has(|s| s.errors.noise_density = Vec3::new(0.0, -1.0, 0.0), "noise");
    has(|s| s.errors.drift.z = f64::INFINITY, "noise");
    has(|s| s.errors.range = Some(Range { lower: 1.0, upper: 1.0 }), "range");
    has(|s| s.errors.range = Some(Range { lower: f64::NAN, upper: 1.0 }), "range");
    assert_eq!(
        problem(|s| s.errors.range = Some(Range { lower: f64::NEG_INFINITY, upper: 1.0 })),
        ""
    );
    has(|s| s.errors.resolution = -1.0, "resolution");
    has(|s| s.timing.period = f64::NAN, "period and delay");
    has(|s| s.timing.delay = -0.1, "period and delay");
    has(|s| s.timing.delay = 1e9, "period and delay");
    has(|s| s.timing.phase = 0.1, "phase");
    has(|s| s.timing.phase = -0.1, "phase");
    has(
        |s| s.timing = SensorTiming { delay: 0.1, history: Some(0), ..Default::default() },
        "at least one",
    );
    has(|s| s.kind = SensorKind::RangeFinderData(RayFields::default()), "at least one thing");
    let reading = |count| {
        let fields = ContactFields { force: true, ..ContactFields::default() };
        SensorKind::Contact(ContactReading { fields, count, reduction: ContactReduction::First })
    };
    let anything = SensorObjectSpec::Anything;
    let contact = |second| SensorTargetSpec::Contact { first: anything, second };
    let found = problem(|s| (s.kind, s.target) = (reading(0), contact(anything)));
    assert!(found.contains("at least one thing"), "{found:?}");
    let found = problem(|s| (s.kind, s.target) = (reading(1), contact(anything)));
    assert_eq!(found, "");
}

#[test]
fn every_kind_needs_a_target_of_its_own() {
    let mut builder = ModelBuilder::new();
    let ball = JointSpec { kind: JointKind::Ball, ..JointSpec::default() };
    let hinge = JointSpec::default();
    let mass = MassProperties { mass: 1.0, principal: Vec3::splat(1.0), ..Default::default() };
    let a = BodySpec { mass, joints: vec![ball], ..BodySpec::default() };
    let b = BodySpec { mass, joints: vec![hinge], ..BodySpec::default() };
    let (a, b) = (builder.add_body(BodyHandle::WORLD, a), builder.add_body(BodyHandle::WORLD, b));
    let joint = |body| SensorTargetSpec::Joint { body, joint: 0 };
    builder.add_height_field(HeightFieldSpec {
        rows: 2,
        columns: 2,
        half_lengths: [1.0; 2],
        depth: 1.0,
        heights: vec![0.0; 4],
    });
    let solid = Solid::Sphere { radius: 1.0 };
    let ball = SensorObjectSpec::Shape(builder.add_shape(ShapeSpec {
        body: a,
        solid,
        ..ShapeSpec::default()
    }));
    let field = ShapeSpec { solid: Solid::HeightField(0), ..ShapeSpec::default() };
    builder.add_shape(field);
    // The terrain is in the world, and so in all that hangs on it.
    let (terrain, other) =
        (SensorObjectSpec::Subtree(BodyHandle::WORLD), SensorObjectSpec::Body(b));
    let between = |first, second, reach| SensorTargetSpec::Between { first, second, reach };
    let place = MountSpec { body: a, position: Vec3::ZERO, attitude: Quat::IDENTITY };
    let zone = |solid| SensorTargetSpec::Zone(ZoneSpec { place, solid });
    let texts = [
        (SensorKind::BallAttitude, joint(b), "needs a ball joint"),
        (SensorKind::JointPosition, joint(a), "needs a hinge or slide joint"),
        (SensorKind::JointLimitForce, joint(a), "needs a joint with limits"),
        (SensorKind::JointLimitForce, joint(BodyHandle(7)), "no such joint"),
        (SensorKind::JointVelocity, joint(BodyHandle::WORLD), "no such joint"),
        (SensorKind::ActuatorForce, SensorTargetSpec::Actuator(0), "no such actuator"),
        (SensorKind::RotorSpeed, SensorTargetSpec::Rotor(0), "no such rotor"),
        (SensorKind::BatteryVoltage, SensorTargetSpec::Battery(0), "no such battery"),
        (SensorKind::SubtreeCenter, SensorTargetSpec::Body(BodyHandle(9)), "no such body"),
        (SensorKind::Clock, site(a), "belongs to the whole model"),
        (SensorKind::Touch, site(a), "belongs to a zone in a body"),
        (SensorKind::Touch, zone(Solid::HeightField(0)), "cannot be a height field"),
        (SensorKind::Touch, zone(Solid::Mesh(0)), "no such convex mesh"),
        (SensorKind::Touch, zone(Solid::Sphere { radius: 0.0 }), "sizes must be"),
        (SensorKind::Distance, between(ball, ball, 1.0), "no distance to itself"),
        (SensorKind::Distance, between(ball, SensorObjectSpec::Anything, 1.0), "just anything"),
        (SensorKind::Distance, between(ball, terrain, 1.0), "height field has no distance"),
        (SensorKind::Distance, between(terrain, ball, 1.0), "height field has no distance"),
        (SensorKind::DistancePoints, between(ball, other, f64::NAN), "reach must be"),
        (SensorKind::Distance, between(ball, SensorObjectSpec::Shape(9), 1.0), "no such shape"),
    ];
    for (kind, target, _) in texts {
        builder.add_sensor(spec(kind, target));
    }
    let problems = builder.problems::<f64>();
    assert_eq!(problems.len(), texts.len());
    for (number, (problem, (_, _, text))) in problems.iter().zip(texts).enumerate() {
        assert_eq!(problem.element(), Element::Sensor(number));
        assert!(problem.problem().contains(text), "{problem}: {text}");
    }
}

#[test]
fn names_and_the_size_of_all_sensors_are_checked() {
    let mut builder = ModelBuilder::new();
    for _ in 0..2 {
        let name = "same".into();
        let gyroscope = spec(SensorKind::Gyroscope, site(BodyHandle::WORLD));
        builder.add_sensor(SensorSpec { name, ..gyroscope });
    }
    let problems = builder.problems::<f64>();
    assert_eq!(problems.len(), 1);
    assert_eq!(problems[0].to_string(), "sensor 1 'same': another sensor has the same name");

    // Each has a ring of 8 million numbers.
    for sensor in builder.sensors_mut() {
        sensor.name.clear();
        sensor.timing.delay = 4000.0;
    }
    assert_eq!(builder.problems::<f64>(), []);
    builder.add_sensor(builder.sensors()[0].clone());
    let problems = builder.problems::<f64>();
    assert_eq!(problems.len(), 1);
    assert_eq!(problems[0].element(), Element::Sensor(2));
    // The timestep alone is to blame here.
    builder.options.timestep = 0.0;
    assert_eq!(builder.problems::<f64>()[0].element(), Element::Options);
}

#[test]
fn zones_and_things_are_compiled() {
    let mut builder = ModelBuilder::new();
    let mass = MassProperties { mass: 1.0, principal: Vec3::splat(1.0), ..Default::default() };
    let body = || BodySpec { mass, joints: vec![JointSpec::default()], ..BodySpec::default() };
    let a = builder.add_body(BodyHandle::WORLD, body());
    let b = builder.add_body(BodyHandle::WORLD, body());
    let c = builder.add_body(a, body());
    let place = MountSpec { body: b, position: Vec3::ZERO, attitude: Quat::IDENTITY };
    let zone = ZoneSpec { place, solid: Solid::Sphere { radius: 2.0 } };
    let first = SensorObjectSpec::Subtree(a);
    let target =
        SensorTargetSpec::Between { first, second: SensorObjectSpec::Zone(zone), reach: 1.0 };
    builder.add_sensor(spec(SensorKind::DistancePoints, target));
    let target = SensorTargetSpec::SiteInZone { site: MountSpec { body: c, ..place }, zone };
    builder.add_sensor(spec(SensorKind::InsideZone, target));
    let model = builder.build::<f32>().unwrap();
    // In depth-first order `c` comes before `b`.
    let SensorTarget::Between { objects, reach } = model.sensors()[0].target else { panic!() };
    assert_eq!((objects, reach), ([SensorObject::Bodies(1, 3), SensorObject::Zone(0)], 1.0));
    let SensorTarget::SiteInZone { site, zone } = model.sensors()[1].target else { panic!() };
    assert_eq!((site.body, zone), (2, 1));
    assert_eq!((model.zones()[1].body, model.zones()[1].size.x), (3, 2.0));
    assert_eq!(model.end_of_subtree(0), 4);
}

#[test]
fn places_are_checked() {
    let problem = |change: fn(&mut Options<f64>)| {
        let mut builder = ModelBuilder::new();
        change(&mut builder.options);
        builder.build::<f32>().map_or_else(|error| error.to_string(), |_| String::new())
    };
    assert_eq!(problem(|o| o.place = Some(Place::default())), "");
    let has = |change, text| {
        let found = problem(change);
        assert!(found.contains(text), "{found:?}: {text}");
    };
    has(|o| o.place = Some(Place { latitude: 1.6, ..Place::default() }), "latitude");
    has(|o| o.place = Some(Place { longitude: f64::NAN, ..Place::default() }), "longitude");
    has(|o| o.place = Some(Place { altitude: 1e7, ..Place::default() }), "altitude");
    has(|o| o.place = Some(Place { heading: 7.0, ..Place::default() }), "heading");
    has(|o| o.place = Some(Place { year: Some(2024.9), ..Place::default() }), "2025");
    has(|o| o.place = Some(Place { year: Some(f64::NAN), ..Place::default() }), "2025");
    has(|o| o.magnetic_field.x = f64::NAN, "magnetic");
}
