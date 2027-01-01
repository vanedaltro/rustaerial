use rustaerial_math::Vec3;

use super::*;
use crate::{BodyHandle, BodySpec, JointKind, JointSpec, MassProperties, ModelBuilder};

fn body(is_free: bool) -> BodySpec {
    let mass =
        MassProperties { mass: 1.0, principal: Vec3::splat(0.01), ..MassProperties::default() };
    let joint = JointSpec { kind: JointKind::Free, ..JointSpec::default() };
    let joints = if is_free { vec![joint] } else { Vec::new() };
    BodySpec { mass, joints, ..BodySpec::default() }
}

#[test]
fn profiles_follow_their_closed_forms() {
    let log = ProfileSpec::Logarithmic { height: 10.0, roughness: 0.03 };
    let power = ProfileSpec::Power { height: 10.0, exponent: 1.0 / 7.0 };
    let close = |found: f64, expected: f64| assert!((found - expected).abs() < 1e-14, "{found}");
    let factor = |spec: &ProfileSpec, height| {
        let mut builder = ModelBuilder::new();
        builder.air.profile = spec.clone();
        builder.build::<f64>().unwrap().air().share_of_wind(height)
    };
    for spec in [&log, &power] {
        close(factor(spec, 10.0), 1.0);
        // There is none in the ground, and none jumps from nothing to something above it.
        for height in [0.0, -1.0, -1e300] {
            assert_eq!(factor(spec, height).to_bits(), 0.0_f64.to_bits());
        }
        assert!(factor(spec, 1e300).is_finite());
    }
    close(factor(&log, 2.0), (2.0_f64 / 0.03).ln() / (10.0_f64 / 0.03).ln());
    assert_eq!(factor(&log, 0.03).to_bits(), 0.0_f64.to_bits());
    assert!(factor(&log, 0.030_001) < 1e-5);
    close(factor(&power, 2.0), 0.2_f64.powf(1.0 / 7.0));
    close(factor(&ProfileSpec::Uniform, -5.0), 1.0);
}

#[test]
fn impossible_profiles_are_refused() {
    let log = |height, roughness| ProfileSpec::Logarithmic { height, roughness };
    let power = |height, exponent| ProfileSpec::Power { height, exponent };
    let nan = f64::NAN;
    for profile in [
        log(10.0, 0.0),
        log(10.0, -1.0),
        log(0.03, 0.03),
        log(nan, 0.03),
        log(10.0, nan),
        log(f64::INFINITY, 0.03),
        power(0.0, 0.1),
        power(-1.0, 0.1),
        power(10.0, -0.1),
        power(10.0, 1.1),
        power(nan, 0.1),
        power(10.0, nan),
    ] {
        let mut builder = ModelBuilder::new();
        builder.air.profile = profile.clone();
        let problem = builder.build::<f64>().unwrap_err();
        assert_eq!(problem.element(), crate::Element::Air(AirPart::Wind), "{profile:?}");
        assert!(problem.to_string().starts_with("wind: "), "{problem}");
    }
    // What fits into 64 bits only.
    let mut builder = ModelBuilder::new();
    builder.air.profile = log(1.0, 1e-60);
    assert!(builder.build::<f64>().is_ok());
    assert!(builder.build::<f32>().is_err());
}

#[test]
fn impossible_turbulence_and_gusts_are_refused() {
    let refused = |change: &dyn Fn(&mut AirSpec), part, text: &str| {
        let mut builder = ModelBuilder::new();
        change(&mut builder.air);
        let problem = builder.build::<f64>().unwrap_err();
        assert_eq!(problem.element(), crate::Element::Air(part));
        assert!(problem.problem().contains(text), "{problem}");
    };
    let usual = TurbulenceSpec::default();
    for (spec, text) in [
        (TurbulenceSpec { wind_speed: -1.0, ..usual }, "speed of the wind"),
        (TurbulenceSpec { wind_speed: f64::NAN, ..usual }, "speed of the wind"),
        (TurbulenceSpec { severity: 7.1, ..usual }, "severity"),
        (TurbulenceSpec { severity: f64::NAN, ..usual }, "severity"),
        (TurbulenceSpec { span: Some(-1.0), ..usual }, "span"),
        (TurbulenceSpec { span: Some(f64::INFINITY), ..usual }, "span"),
        (TurbulenceSpec { gain: 1.5, ..usual }, "gain"),
        (TurbulenceSpec { rhythm: -0.5, ..usual }, "rhythm"),
        (TurbulenceSpec { rate: 31.0, ..usual }, "rate"),
    ] {
        refused(&|air| air.turbulence = Some(spec), AirPart::Turbulence, text);
    }
    let usual = GustSpec::default();
    let fast = Vec3::new(f64::MAX, 0.0, 0.0);
    for (spec, text) in [
        (GustSpec { velocity: fast, ..usual.clone() }, "velocity"),
        (GustSpec { start: Some(-1.0), ..usual.clone() }, "start"),
        (GustSpec { rise: -1.0, ..usual.clone() }, "times"),
        (GustSpec { hold: f64::NAN, ..usual.clone() }, "times"),
        (GustSpec { rise: f64::MAX, fall: f64::MAX, ..usual.clone() }, "times"),
    ] {
        refused(&|air| air.gusts = vec![usual.clone(), spec.clone()], AirPart::Gust(1), text);
    }
}

#[test]
fn a_table_gives_the_wind_between_its_heights() {
    let table = |heights: &[f64], shares: &[f64]| ProfileSpec::Table {
        heights: heights.to_vec(),
        shares: shares.to_vec(),
    };
    let build = |profile| {
        let mut builder = ModelBuilder::new();
        builder.air.profile = profile;
        builder
    };
    let model = build(table(&[0.0, 10.0, 50.0], &[0.0, 1.0, 1.5])).build::<f64>().unwrap();
    for (height, expected) in
        [(-5.0, 0.0), (0.0, 0.0), (2.5, 0.25), (10.0, 1.0), (30.0, 1.25), (50.0, 1.5), (1e9, 1.5)]
    {
        assert_eq!(model.air().share_of_wind(height), expected, "{height}");
    }
    assert!(!model.air().is_uniform());
    let single = build(table(&[3.0], &[0.5])).build::<f32>().unwrap();
    assert_eq!((single.air().share_of_wind(0.0), single.air().share_of_wind(9.0)), (0.5, 0.5));
    for wrong in [
        table(&[], &[]),
        table(&[1.0], &[1.0, 2.0]),
        table(&[1.0, 1.0], &[1.0, 2.0]),
        table(&[2.0, 1.0], &[1.0, 2.0]),
        table(&[1.0, f64::NAN], &[1.0, 2.0]),
        table(&[1.0, 2.0], &[1.0, f64::INFINITY]),
    ] {
        let problem = build(wrong).build::<f64>().unwrap_err();
        assert_eq!(problem.element(), crate::Element::Air(AirPart::Wind));
    }
    // These two heights are one in 32 bits.
    let close = build(table(&[1.0, 1.0 + 1e-12], &[1.0, 2.0]));
    assert!(close.build::<f64>().is_ok() && close.build::<f32>().is_err());
}

/// Every number that a copy has is one that users know, or memory, and a vehicle gets its width
/// from its rotors or its aircraft.
#[test]
fn turbulence_knows_how_wide_a_vehicle_is() {
    use crate::{CoefficientSpec, MountSpec, RotorCommand, RotorDrive, RotorSpec, Spin};
    use rustaerial_math::Quat;

    let mut builder = ModelBuilder::new();
    let hull = builder.add_body(BodyHandle::WORLD, body(true));
    builder.add_body(BodyHandle::WORLD, body(true));
    // An arm that points to the left and carries its rotor at its end.
    let quarter = Quat::new(1.0, 0.0, 0.0, 1.0).normalized();
    let arm = BodySpec { position: Vec3::new(0.0, 0.1, 0.0), attitude: quarter, ..body(false) };
    let arm = builder.add_body(hull, arm);
    for (body, position) in [(hull, Vec3::new(0.0, -0.3, 0.0)), (arm, Vec3::new(0.4, 0.0, 0.0))] {
        let actuator = builder.add_actuator(crate::ActuatorSpec::default());
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: Some(MountSpec { body, position, attitude: Quat::IDENTITY }),
            spin: Spin::Clockwise,
            command: RotorCommand::Thrust,
            diameter: 0.2,
            inertia: 0.0,
            thrust: CoefficientSpec::Constant(0.1),
            power: CoefficientSpec::Constant(0.05),
            drive: RotorDrive::Lag(0.0),
        });
    }
    builder.air.turbulence = Some(TurbulenceSpec::default());
    builder.air.gusts.push(GustSpec::default());
    let model = builder.build::<f64>().unwrap();
    let air = model.air();
    let turbulence = air.turbulence.as_ref().unwrap();
    let span = |vehicle| air.start[turbulence.vehicle(vehicle).start + TurbulenceMemory::SPAN];
    // From -0.4 m to 0.6 m.
    assert!((span(0) - 1.0).abs() < 1e-12, "{}", span(0));
    assert_eq!(span(1), 0.0);
    let memory = (0..air.start.len()).filter(|place| air.is_memory(*place)).count();
    assert_eq!(memory, 2 * (TurbulenceMemory::COUNT - TurbulenceMemory::KIND) + 1 + 2 * 3);
    assert_eq!(air.start.len(), 6 + 2 * TurbulenceMemory::COUNT + GustMemory::COUNT + 2 * 3);

    builder.air.turbulence = Some(TurbulenceSpec { span: Some(2.0), ..TurbulenceSpec::default() });
    let model = builder.build::<f64>().unwrap();
    let place = model.air().turbulence.as_ref().unwrap().vehicle(1).start;
    assert_eq!(model.air().start[place], 2.0);
}

#[test]
fn each_part_of_the_air_has_its_numbers() {
    let mut builder = ModelBuilder::new();
    builder.air.own = vec![1.0, 2.5];
    let model = builder.build::<f32>().unwrap();
    assert_eq!(model.air().start, [1.0, 2.5]);
    assert_eq!(model.air().own, 0..2);
    assert!(model.air().is_uniform());
    assert_eq!(crate::Quantity::Air.size(&model), 2);
    assert_eq!(crate::State::new(&model).air, [1.0, 2.5]);
    builder.air.own = vec![f64::INFINITY];
    assert!(builder.build::<f64>().is_err());

    let mut plan = Plan::<f64> {
        timestep: 0.01,
        vehicles: 1,
        spans: vec![0.0],
        start: vec![],
        numbers: vec![],
    };
    assert_eq!((plan.keep([1.0]), plan.keep([2.0, 3.0])), (0..1, 1..3));
    assert_eq!((plan.store([4.0; 3]), plan.store([5.0])), (0..3, 3..4));
}

#[test]
fn what_moves_together_is_one_vehicle() {
    let mut builder = ModelBuilder::new();
    let post = builder.add_body(BodyHandle::WORLD, body(false));
    builder.add_body(post, body(false));
    let drone = builder.add_body(BodyHandle::WORLD, body(true));
    builder.add_body(drone, body(false));
    // A hinge on something that stands still makes a vehicle too.
    let gate = builder.add_body(BodyHandle::WORLD, body(false));
    let hinge = JointSpec { kind: JointKind::Hinge, ..JointSpec::default() };
    builder.add_body(gate, BodySpec { joints: vec![hinge], ..body(false) });
    let model = builder.build::<f64>().unwrap();
    let air = model.air();
    assert_eq!(air.vehicles, [3, 5]);
    let vehicles: Vec<_> = (0..8).map(|body| air.vehicle(body)).collect();
    assert_eq!(vehicles, [None, None, None, Some(0), Some(0), Some(1), Some(1), None]);
}

#[test]
fn an_atmosphere_needs_a_density_to_compare_with() {
    let mut builder = ModelBuilder::new();
    builder.air.atmosphere = Some(AtmosphereSpec::default());
    assert!(builder.build::<f64>().unwrap().air().atmosphere.is_followed);
    builder.options.air_density = 0.0;
    let problem = builder.build::<f64>().unwrap_err();
    assert_eq!(problem.element(), crate::Element::Air(AirPart::Atmosphere));
}

#[test]
fn values_of_the_air_have_different_numbers_and_names() {
    let mut numbers: Vec<_> = names()
        .map(|name| match name.air_value() {
            Some(value) => value.number(),
            None => panic!("{} is no value of the air", name.name),
        })
        .collect();
    let count = numbers.len();
    numbers.sort_unstable();
    numbers.dedup();
    assert_eq!(numbers.len(), count);
}
