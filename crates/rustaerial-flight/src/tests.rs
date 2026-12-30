//! Fluid forces run in 64 and 32 bit against MuJoCo; `tests/data/fluid.py` made
//! the reference. The atmosphere is compared with the printed tables and with
//! JSBSim.

use rustaerial_math::{Frame, Mat3, Quat, Real, SpatialForce, SpatialMatrix, SpatialMotion, Vec3};
use rustaerial_model::{
    BodyHandle, BodyLoad, BodyMotion, BodySpec, EllipsoidSpec, FluidCoefficients, ForceStage,
    Forces, JointKind, JointSpec, MassProperties, Model, ModelBuilder, StageInput, State,
};

use crate::ellipsoid::{Shape, added_mass};
use crate::fluid::{Fluid, inertia_box};
use crate::{Air, SimpleFluid, standard_atmosphere};

/// The lines of a data file as numbers. An empty field becomes NaN.
fn rows(text: &str) -> impl Iterator<Item = Vec<f64>> + '_ {
    let number = |field: &str| if field.is_empty() { f64::NAN } else { field.parse().unwrap() };
    let lines = text.lines().filter(|line| !line.starts_with('#'));
    lines.map(move |line| line.split(',').map(number).collect())
}

fn largest(values: &[f64]) -> f64 {
    values.iter().fold(0.0, |largest, value| largest.max(value.abs()))
}

#[track_caller]
fn close(name: &str, ours: f64, expected: f64, limit: f64) {
    let error = (ours - expected).abs();
    assert!(error <= limit, "{name}: {ours} instead of {expected}, {error:e} > {limit:e}");
}

// ---- Atmosphere ----

/// Every value has to agree within the printed digits. That is far less than the 0.1
/// percent of the specification.
#[test]
fn atmosphere_matches_the_printed_tables() {
    let mut altitudes = Vec::new();
    for row in rows(include_str!("../tests/data/atmosphere-table.csv")) {
        let [altitude, temperature, mbar, density, sound, viscosity, weight] = row[..] else {
            panic!("a row has the wrong length");
        };
        let air = standard_atmosphere(altitude);
        let name = |quantity| format!("{quantity} at {altitude} m");
        // Half of the last printed digit, and 1 percent of that for our rounding.
        let half = 0.505;
        let top = altitude == 86_000.0;
        let last = if top { 1e-2 } else { 1e-3 };
        // Up to 85.5 km the reader has to apply the change of weight. The values
        // of table 8 have six decimals, which is 1e-4 K more.
        close(&name("temperature"), air.temperature, temperature * weight, half * last + 1e-4);
        // Four decimals after a first digit from 1 to 9; one less at the top.
        let digit =
            |value: f64, decimals: i32| 10_f64.powf(value.log10().floor()) * 10_f64.powi(-decimals);
        // The printed pressure was cut after its last digit, not rounded: at 10 km
        // the equations give 264.999 mbar and the table has 264.99.
        // The program of 1976 also drifted: from 84 km its density is up to
        // 1.6e-5 above its own equations, both in this column and in the one
        // with the ratio to sea level. JSBSim does not show that.
        let drift = 2e-5;
        let limit = digit(mbar, 4) + drift * mbar;
        close(&name("pressure"), air.pressure / 100.0, mbar, limit);
        let limit = half * digit(density, if top { 3 } else { 4 }) + drift * density;
        close(&name("density"), air.density, density, limit);
        if !top {
            close(&name("speed of sound"), air.speed_of_sound, sound, half * 1e-2);
            // The printed value belongs to the uncorrected temperature. At a
            // weight ratio of 0.9996 it changes by at most 0.04 percent.
            let correction = viscosity * (1.0 - weight);
            close(
                &name("viscosity"),
                air.viscosity,
                viscosity,
                half * digit(viscosity, 4) + correction,
            );
        }
        altitudes.push(altitude);
    }
    for step in 0..=17 {
        assert!(altitudes.contains(&(5000.0 * f64::from(step))));
    }
}

/// JSBSim has other digits in its constants: its speed of sound at sea level
/// gives a gas constant that is 3.5e-6 smaller, and its pressure there is 5.4e-6
/// larger. The logarithm of the pressure falls by 12.5 up to 86 km and
/// is inverse to the gas constant, so the pressure differs by at most
/// 12.5 * 3.5e-6 + 5.4e-6 = 5e-5.
#[test]
fn atmosphere_matches_jsbsim() {
    let limit = 5e-5;
    let mut count = 0;
    for row in rows(include_str!("../tests/data/atmosphere-jsbsim.csv")) {
        let [altitude, temperature, pressure, density, sound] = row[..] else {
            panic!("a row has the wrong length");
        };
        let air = standard_atmosphere(altitude);
        // JSBSim leaves out the change of the molecular weight, like the tables.
        if altitude <= 80_000.0 {
            close("temperature", air.temperature, temperature, 1e-6);
        }
        close("pressure", air.pressure / pressure, 1.0, limit);
        close("density", air.density / density, 1.0, limit);
        close("speed of sound", air.speed_of_sound / sound, 1.0, 2e-6);
        count += 1;
    }
    assert_eq!(count, 46);
}

/// The altitude of 86 km rounds by 4 mm in 32 bit, 6e-7 of the pressure, and the
/// exponent of up to 34 enlarges the rounding of the temperature ratio.
#[test]
fn atmosphere_in_32_bit() {
    for step in -50_i16..=860 {
        let altitude = f32::from(step) * 100.0;
        let single = standard_atmosphere(altitude);
        let double = standard_atmosphere(f64::from(altitude));
        let pairs = [
            (single.temperature, double.temperature),
            (single.pressure, double.pressure),
            (single.density, double.density),
            (single.speed_of_sound, double.speed_of_sound),
            (single.viscosity, double.viscosity),
        ];
        for (single, double) in pairs {
            let limit = 34.0 * f64::from(f32::EPSILON) + 6e-7;
            close(&format!("{altitude} m"), f64::from(single) / double, 1.0, limit);
        }
    }
}

#[test]
fn atmosphere_outside_its_range() {
    assert_eq!(standard_atmosphere(-9e9), standard_atmosphere(-5_000.0));
    assert_eq!(standard_atmosphere(f64::NEG_INFINITY), standard_atmosphere(-5_000.0));
    assert_eq!(standard_atmosphere(86_001.0), standard_atmosphere(86_000.0));
    assert_eq!(standard_atmosphere(f32::INFINITY), standard_atmosphere(86_000.0_f32));
    let Air { temperature, pressure, density, speed_of_sound, viscosity } =
        standard_atmosphere(f64::NAN);
    for value in [temperature, pressure, density, speed_of_sound, viscosity] {
        assert!(value.is_nan());
    }
}

// ---- Fluid forces against MuJoCo ----

/// A free body and a second one that is fixed to it.
struct Case {
    builder: ModelBuilder,
    attitude: Quat<f64>,
    /// In body axes.
    velocity: SpatialMotion<f64>,
    /// The second body in the first.
    place: (Quat<f64>, Vec3<f64>),
    /// Torque, then force.
    force: [f64; 6],
    /// The upper triangle by rows.
    damping: [f64; 21],
}

fn list<const N: usize>(numbers: &mut impl Iterator<Item = f64>) -> [f64; N] {
    std::array::from_fn(|_| numbers.next().unwrap())
}

fn read_case(row: &[f64]) -> Case {
    let numbers = &mut row.iter().copied();
    let attitude = Quat::from_array(list(numbers)).normalized();
    let angular = Vec3::from_array(list(numbers));
    let linear = attitude.inverse_rotate(Vec3::from_array(list(numbers)));
    let mut builder = ModelBuilder::new();
    builder.options.wind = Vec3::from_array(list(numbers));
    [builder.options.density, builder.options.viscosity] = list(numbers);

    let free = JointSpec { kind: JointKind::Free, ..Default::default() };
    let mut first = BodySpec { joints: vec![free], ..Default::default() };
    fill(&mut first, numbers);
    let mut second = BodySpec {
        position: Vec3::from_array(list(numbers)),
        attitude: Quat::from_array(list(numbers)).normalized(),
        ..Default::default()
    };
    fill(&mut second, numbers);
    let place = (second.attitude, second.position);
    let parent = builder.add_body(BodyHandle::WORLD, first);
    builder.add_body(parent, second);

    let case = Case {
        builder,
        attitude,
        velocity: SpatialMotion::new(angular, linear),
        place,
        force: list(numbers),
        damping: list(numbers),
    };
    assert_eq!(numbers.next(), None);
    case
}

/// Reads the mass and the ellipsoids of a body.
fn fill(body: &mut BodySpec, numbers: &mut impl Iterator<Item = f64>) {
    let [mass] = list(numbers);
    body.mass = MassProperties {
        mass,
        center: Vec3::from_array(list(numbers)),
        principal: Vec3::from_array(list(numbers)),
        attitude: Quat::from_array(list(numbers)),
    };
    let mut count = numbers.next().unwrap();
    while count > 0.0 {
        count -= 1.0;
        let position = Vec3::from_array(list(numbers));
        let attitude = Quat::from_array(list(numbers));
        let semi_axes = Vec3::from_array(list(numbers));
        let [blunt_drag, slender_drag, angular_drag, kutta_lift, magnus_lift] = list(numbers);
        let coefficients =
            FluidCoefficients { blunt_drag, slender_drag, angular_drag, kutta_lift, magnus_lift };
        body.ellipsoids.push(EllipsoidSpec { position, attitude, semi_axes, coefficients });
    }
}

fn cases() -> impl Iterator<Item = Case> {
    rows(include_str!("../tests/data/fluid.csv")).map(|row| read_case(&row))
}

/// The sum of the loads on both bodies, for the origin of the first.
fn fluid_load<T: Real>(model: &Model<T>, case: &Case) -> BodyLoad<T> {
    let pose = Frame::new(case.attitude.cast(), Vec3::ZERO);
    let place = Frame::new(case.place.0.cast(), case.place.1.cast());
    let velocity = SpatialMotion::new(case.velocity.angular.cast(), case.velocity.linear.cast());
    let bodies = [
        BodyMotion::default(),
        BodyMotion { pose, velocity },
        BodyMotion { pose: pose * place, velocity: place.motion_to_child(velocity) },
    ];
    let state = State::new(model);
    let input = StageInput { model, state: &state, bodies: &bodies, rotor_accelerations: &[] };
    let mut forces = Forces::new(model);
    forces.reset(true);
    let stage = SimpleFluid::new(model).unwrap();
    stage.apply(&input, &mut forces);

    let mut without_damping = Forces::new(model);
    stage.apply(&input, &mut without_damping);
    for (with, without) in forces.bodies().iter().zip(without_damping.bodies()) {
        assert_eq!(with.force, without.force);
        assert_eq!(without.damping, BodyLoad::default().damping);
    }

    let [world, mut sum, second] = *forces.bodies() else { panic!("not three bodies") };
    assert_eq!(world, BodyLoad::default());
    sum.add_from(&place, second.force, Some(&second.damping));
    sum
}

/// How much rounding of the moments of inertia grows in the sides of the box,
/// which come from differences such as `Iy + Iz - Ix`. Infinite for a flat plate.
fn box_condition(case: &Case, model: &Model<f64>) -> f64 {
    assert_eq!(case.builder.options, *model.options());
    let boxes = model.bodies().iter().filter(|b| b.mass.mass > 0.0 && b.ellipsoids.is_empty());
    boxes.fold(1.0, |worst: f64, body| {
        let Vec3 { x, y, z } = body.mass.principal;
        let least = (y + z - x).min(x + z - y).min(x + y - z).max(0.0);
        worst.max((x + y + z) / least)
    })
}

/// About 100 operations lead to a force, and each rounds by at most half an
/// epsilon.
const OPERATIONS: f64 = 50.0;

/// Both programs use the same formulas, so only rounding differs:
/// - `OPERATIONS` for the force itself;
/// - as much for the airspeed, which is a difference of velocities: `damping`
///   says what that does to the force. It matters for a body that drifts with
///   the wind;
/// - in 32 bit, what rounding of the moments does to the inertia box. Where that
///   is more than 1 percent, 32 bit cannot represent the plate, and the case is
///   left out. In 64 bit both programs round these differences in the same way.
///
/// MuJoCo's damping was written with 10 digits, which is 5e-10.
fn fluid_matches_mujoco<T: Real>() -> usize {
    let epsilon = T::EPSILON.to_f64();
    let mut compared = 0;
    for (index, case) in cases().enumerate() {
        let mut rounding = OPERATIONS * epsilon;
        if epsilon > 1e-10 {
            rounding *= box_condition(&case, &case.builder.build().unwrap()).max(1.0);
            if rounding > 0.01 {
                continue;
            }
        }
        let load = fluid_load::<T>(&case.builder.build().unwrap(), &case);
        let elements = |m: Mat3<T>| [m.x, m.y, m.z].map(|row| row.cast::<f64>().to_array());
        // The file has only the symmetric part.
        let damping = load.damping.symmetric_part();
        let angular = elements(damping.angular.to_mat3());
        let coupling = elements(damping.coupling);
        let linear = elements(damping.linear.to_mat3());
        let mut expected = case.damping.iter();
        let mut blocks = [(0.0, 0.0); 3];
        for row in 0..6 {
            for column in row..6 {
                let expected = *expected.next().unwrap();
                let (block, ours) = match (row, column) {
                    (_, 0..3) => (0, angular[row][column]),
                    (0..3, _) => (1, coupling[row][column - 3]),
                    _ => (2, linear[row - 3][column - 3]),
                };
                let (error, size): &mut (f64, f64) = &mut blocks[block];
                *error = error.max((ours - expected).abs());
                *size = size.max(expected.abs());
            }
        }
        let [(_, angular), (_, coupling), (_, linear)] = blocks;
        // Coupling can cancel, for example around the centre of a box.
        let sizes = [angular, coupling.max((angular * linear).sqrt()), linear];
        for ((error, _), size) in blocks.into_iter().zip(sizes) {
            close(&format!("damping of case {index}"), error, 0.0, (rounding + 5e-10) * size);
        }

        let options = &case.builder.options;
        let speed = case.velocity.linear.norm() + options.wind.norm();
        let ours = load.force.angular.cast::<f64>().to_array();
        let ours = ours.into_iter().chain(load.force.linear.cast::<f64>().to_array());
        for (element, ours) in ours.enumerate() {
            let (part, damping) = if element < 3 { (0..3, sizes[1]) } else { (3..6, sizes[2]) };
            let limit = rounding * (largest(&case.force[part]) + damping * speed);
            close(&format!("force of case {index}"), ours, case.force[element], limit);
        }
        compared += 1;
    }
    compared
}

#[test]
fn fluid_matches_mujoco_in_64_bit() {
    assert_eq!(fluid_matches_mujoco::<f64>(), 160);
}

#[test]
fn fluid_matches_mujoco_in_32_bit() {
    let compared = fluid_matches_mujoco::<f32>();
    assert!(compared >= 130, "only {compared}");
}

// ---- Derivatives ----

/// Compares with central differences, element by element: also the part that is
/// not symmetric, which the integrator uses for free bodies only.
fn check_derivative(
    name: &str,
    velocity: &SpatialMotion<f64>,
    force: impl Fn(&SpatialMotion<f64>) -> SpatialForce<f64>,
    derivative: &SpatialMatrix<f64>,
    kinks: bool,
) {
    let columns = |m: Mat3<f64>| {
        let m = m.transpose();
        [m.x, m.y, m.z].map(Vec3::to_array)
    };
    let analytic = [
        (columns(derivative.angular_to_torque), columns(derivative.angular_to_force)),
        (columns(derivative.linear_to_torque), columns(derivative.linear_to_force)),
    ];
    // Fourth-order differences with a step h in proportion to the speed s. The
    // lift of a thin sheet changes within angles down to its thickness, 1e-4 here,
    // which gives an error of about (h/s / 1e-4)^4 = 2e-7 if it flies just so,
    // and nothing for thicker shapes. Rounding adds epsilon * s/h = 1e-10.
    let speeds = [velocity.angular.norm(), velocity.linear.norm()];
    // Coupling between turning and moving can cancel, as in a sphere. Its natural
    // size follows from the other two blocks.
    let [turning, moving] = [analytic[0].0, analytic[1].1].map(|m| largest(m.as_flattened()));
    let coupling = (turning * moving).sqrt();
    for (input, (to_torque, to_force)) in analytic.into_iter().enumerate() {
        let step = 2e-6 * speeds[input];
        for axis in 0..3 {
            let mut direction = [0.0; 3];
            direction[axis] = step;
            // The drag of a box is |v| v along each axis. Its slope has a kink at
            // zero, where the difference depends on the step alone.
            let parts = if input == 0 { velocity.angular } else { velocity.linear };
            if kinks && parts.to_array()[axis].abs() < 2.0 * step {
                continue;
            }
            let mut change = SpatialMotion::ZERO;
            *(if input == 0 { &mut change.angular } else { &mut change.linear }) =
                Vec3::from_array(direction);
            let across = |steps: f64| {
                let change = change * steps;
                force(&(*velocity + change)) - force(&(*velocity - change))
            };
            let difference = (across(1.0) * 8.0 - across(2.0)) * (1.0 / (12.0 * step));
            let value = force(velocity);
            for (numeric, analytic, block, value) in [
                (difference.angular, to_torque, to_torque, value.angular),
                (difference.linear, to_force, to_force, value.linear),
            ] {
                let size = largest(block.as_flattened()) + value.norm() / speeds[input] + coupling;
                for (numeric, analytic) in numeric.to_array().into_iter().zip(analytic[axis]) {
                    close(name, analytic, numeric, 1e-7 * size);
                }
            }
        }
    }
}

#[test]
fn derivatives_match_finite_differences() {
    let (mut shapes, mut boxes) = (0, 0);
    for (index, case) in cases().enumerate() {
        let model: Model<f64> = case.builder.build().unwrap();
        let options = model.options();
        let fluid = Fluid { density: options.density, viscosity: options.viscosity };
        let mut velocity = case.velocity;
        // The step is in proportion to the speed, so there has to be one.
        for part in [&mut velocity.angular, &mut velocity.linear] {
            if *part == Vec3::ZERO {
                *part = Vec3::new(0.1, -0.2, 0.3);
            }
        }
        for ellipsoid in model.ellipsoids() {
            let shape = Shape::new(ellipsoid);
            let derivative = shape.derivative(&velocity, fluid);
            let force = |v: &SpatialMotion<f64>| shape.force(v, fluid);
            check_derivative(
                &format!("ellipsoid of case {index}"),
                &velocity,
                force,
                &derivative,
                false,
            );
            shapes += 1;
        }
        let mass = &model.bodies()[1].mass;
        let (_, damping) = inertia_box(mass, &velocity, fluid);
        let force = |v: &SpatialMotion<f64>| inertia_box(mass, v, fluid).0;
        check_derivative(&format!("box of case {index}"), &velocity, force, &-damping, true);
        boxes += 1;
    }
    assert!(shapes >= 100 && boxes >= 100, "{shapes} ellipsoids, {boxes} boxes");
}

// ---- Behaviour ----

fn free_body(ellipsoids: Vec<EllipsoidSpec>) -> BodySpec {
    BodySpec {
        mass: MassProperties {
            mass: 2.0,
            center: Vec3::new(0.1, -0.2, 0.3),
            principal: Vec3::new(0.02, 0.03, 0.04),
            attitude: Quat::new(0.5, 0.5, 0.5, 0.5),
        },
        joints: vec![JointSpec { kind: JointKind::Free, ..Default::default() }],
        ellipsoids,
        ..Default::default()
    }
}

fn ellipsoid(x: f64, y: f64, z: f64) -> EllipsoidSpec {
    EllipsoidSpec { semi_axes: Vec3::new(x, y, z), ..Default::default() }
}

fn in_air(bodies: impl IntoIterator<Item = BodySpec>) -> Model<f64> {
    let mut builder = ModelBuilder::new();
    builder.options.density = 1.2;
    builder.options.viscosity = 1.8e-5;
    builder.options.wind = Vec3::new(3.0, -4.0, 0.5);
    for body in bodies {
        builder.add_body(BodyHandle::WORLD, body);
    }
    builder.build().unwrap()
}

/// The loads of all bodies if each has this motion.
fn loads(
    stage: &SimpleFluid<f64>,
    model: &Model<f64>,
    state: &State<f64>,
    motion: BodyMotion<f64>,
) -> Vec<BodyLoad<f64>> {
    let bodies = vec![motion; model.bodies().len()];
    let mut forces = Forces::new(model);
    stage.apply(
        &StageInput { model, state, bodies: &bodies, rotor_accelerations: &[] },
        &mut forces,
    );
    forces.bodies().to_vec()
}

#[test]
fn drifting_with_the_wind() {
    let model = in_air([free_body(vec![]), free_body(vec![ellipsoid(0.1, 0.2, 0.3)])]);
    let stage = SimpleFluid::new(&model).unwrap();
    let wind = model.options().wind;
    let attitude = Quat::new(0.8, 0.1, -0.5, 0.3).normalized();
    let pose = Frame::new(attitude, Vec3::new(1.0, 2.0, 3.0));

    let still = SpatialMotion::new(Vec3::ZERO, pose.rotation.transpose_mul(wind));
    let drifting = BodyMotion { pose, velocity: still };
    let load = loads(&stage, &model, &State::new(&model), drifting);
    assert_eq!(load, vec![BodyLoad::default(); 3]);

    // One that turns still feels the air at every point but its origin.
    let spin = Vec3::new(0.0, 0.0, 2.0);
    let turning = BodyMotion { pose, velocity: SpatialMotion::new(spin, still.linear) };
    let air = turning.air_velocity(Vec3::new(0.5, 0.0, 7.0), wind);
    // Omega cross r is (0, 0, 2) x (0.5, 0, 7) = (0, 1, 0). The wind of 5 m/s is
    // added and taken away, which rounds by a few epsilon of it.
    let rounding = 5.0 * 4.0 * f64::EPSILON;
    for (ours, expected) in air.to_array().into_iter().zip([0.0, 1.0, 0.0]) {
        close("air velocity", ours, expected, rounding);
    }
    for body in &loads(&stage, &model, &State::new(&model), turning)[1..] {
        assert!(body.force.angular.dot(spin) < 0.0, "drag must slow it down");
    }
}

/// Closed forms for a sphere: drag of Stokes, and an added mass of half the
/// displaced fluid (Lamb, *Hydrodynamics*, section 92).
#[test]
fn sphere() {
    let radius = 0.2;
    let model = in_air([free_body(vec![ellipsoid(radius, radius, radius)])]);
    let shape = Shape::new(&model.ellipsoids()[0]);
    let pi = std::f64::consts::PI;
    let (v, w) = (Vec3::new(1.0, 2.0, -2.0), Vec3::new(0.0, 3.0, 4.0));

    let oil = Fluid { density: 0.0, viscosity: 0.7 };
    let force = shape.force(&SpatialMotion::new(w, v), oil);
    let expected =
        SpatialForce::new(w * (-8.0 * pi * 0.7 * radius.powi(3)), v * (-6.0 * pi * 0.7 * radius));
    let error = force - expected;
    assert!(error.angular.norm() + error.linear.norm() < 1e-13, "{error:?}");

    // Along w x v act the Magnus force of one displaced mass and, against it,
    // the added mass. For a sphere the quadrature of MuJoCo gives a kappa that
    // is 3.9e-7 too small (compared with a 300-point rule), which makes
    // kappa / (2 - kappa) too small by 2.9e-7.
    let water = Fluid { density: 1000.0, viscosity: 0.0 };
    let displaced = 1000.0 * 4.0 / 3.0 * pi * radius.powi(3);
    let side = w.cross(v);
    let force = shape.force(&SpatialMotion::new(w, v), water);
    let mass = force.linear.dot(side) / side.dot(side) / displaced;
    close("added mass", 1.0 - mass, 0.5, 3e-7);
    // Drag: the projected area is pi r^2 from every side, with coefficient 0.5.
    let along = -force.linear.dot(v) / (1000.0 * 27.0);
    close("drag", along, 0.5 * pi * radius * radius, 1e-13);
}

/// The closed form for a body that is round about its long axis: Lamb,
/// *Hydrodynamics*, 6th edition, sections 114 and 115.
#[test]
fn added_mass_of_spheroids() {
    for long in [1.5_f64, 2.0, 3.0, 5.0, 10.0] {
        let e2 = 1.0 - 1.0 / (long * long);
        let e = e2.sqrt();
        let logarithm = ((1.0 + e) / (1.0 - e)).ln();
        let along = 2.0 * (1.0 - e2) / (e * e2) * (logarithm / 2.0 - e);
        let across = 1.0 / e2 - (1.0 - e2) / (2.0 * e * e2) * logarithm;
        let difference = across - along;
        let turning = e2 * e2 * difference / ((2.0 - e2) * (2.0 * e2 - (2.0 - e2) * difference));

        let (mass, moment) = added_mass([1.0, 1.0, long]);
        // The quadrature is off by up to 3e-7 in kappa here. For motion across
        // the axis, mass has the slope 2 / (2 - kappa)^2 < 2.
        for (ours, kappa) in mass.into_iter().zip([across, across, along]) {
            close("added mass", ours, kappa / (2.0 - kappa), 6e-7);
        }
        // Lamb divides by the moment of the displaced fluid. The fraction has
        // a slope of up to 1.8 in the difference of two kappas.
        close("no added moment about the axis", moment[2], 0.0, 1e-15);
        let displaced = (long * long + 1.0) / 5.0;
        close("added moment", moment[0] / displaced, turning, 1.8 * 6e-7);
    }
}

#[test]
fn which_body_gets_which_model() {
    let sphere = ellipsoid(0.3, 0.3, 0.3);
    let model = in_air([free_body(vec![]), free_body(vec![sphere])]);
    let stage = SimpleFluid::new(&model).unwrap();
    let velocity = SpatialMotion::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0));
    let motion = BodyMotion { velocity, ..Default::default() };
    let mut state = State::new(&model);
    let before = loads(&stage, &model, &state, motion);
    assert_eq!(before[0], BodyLoad::default());

    // The box follows the mass: with the same moments, a quarter of the mass
    // makes the sides twice as long. An ellipsoid does not change.
    for mass in &mut state.masses {
        mass.mass /= 4.0;
    }
    let lighter = loads(&stage, &model, &state, motion);
    assert!(lighter[1].force.linear.norm() > 3.9 * before[1].force.linear.norm());
    assert_eq!(lighter[2], before[2]);

    // No mass, no force.
    for mass in &mut state.masses {
        mass.mass = 0.0;
    }
    assert_eq!(loads(&stage, &model, &state, motion), vec![BodyLoad::default(); 3]);

    // Nothing to do without a fluid.
    let mut builder = ModelBuilder::new();
    builder.add_body(BodyHandle::WORLD, free_body(vec![sphere]));
    assert_eq!(SimpleFluid::new(&builder.build::<f64>().unwrap()), None);

    // A stage of another model must not panic.
    let empty = SimpleFluid::new(&in_air([])).unwrap();
    let state = State::new(&model);
    assert_eq!(loads(&empty, &model, &state, motion)[2], BodyLoad::default());
}
