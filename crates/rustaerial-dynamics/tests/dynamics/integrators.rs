//! The order of accuracy of the integrators, against exact solutions, and what
//! a step does with values that are not finite.

use rustaerial_dynamics::{Workspace, step};
use rustaerial_math::{Mat3, Quat, Real, SpatialMatrix, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, ForceStage, Forces, Integrator, JointKind, JointSpec, MassProperties,
    Model, ModelBuilder, Quantity, StageInput, StageKind, Stages, State, StateError,
};

use crate::balance::{drone_with_arm, set_velocities};

const ALL: [(Integrator, i32); 3] =
    [(Integrator::Euler, 1), (Integrator::ImplicitFast, 1), (Integrator::RungeKutta4, 4)];

/// The state after 1 s in this many steps.
fn run(
    mut builder: ModelBuilder,
    integrator: Integrator,
    stages: &Stages<f64>,
    start: impl Fn(&mut State<f64>),
    steps: u32,
) -> State<f64> {
    builder.options.integrator = integrator;
    builder.options.timestep = 1.0 / f64::from(steps);
    let model = builder.build().unwrap();
    let mut state = State::new(&model);
    start(&mut state);
    let mut workspace = Workspace::new(&model);
    for _ in 0..steps {
        step(&model, stages, &mut state, &mut workspace).unwrap();
    }
    assert_eq!(state.steps, u64::from(steps));
    assert!((state.time - 1.0).abs() < 1e-15);
    state
}

/// Halving the step divides an error of order `n` by `2^n`. Terms of higher
/// order shift that a little, and less so for shorter steps.
#[track_caller]
fn assert_order(name: &str, order: i32, coarse: f64, fine: f64) {
    let found = (coarse / fine).log2();
    println!("{name}: {coarse:.2e} becomes {fine:.2e}, order {found:.2}");
    assert!((found - f64::from(order)).abs() < 0.15, "{name}: order {found}, not {order}");
}

/// A force that changes with time, and drag.
struct Push;

const DRAG: f64 = 0.8;

impl ForceStage<f64> for Push {
    fn apply(&self, input: &StageInput<'_, f64>, forces: &mut Forces<f64>) {
        let wants_damping = forces.wants_damping();
        let load = &mut forces.bodies_mut()[1];
        load.add_force(Vec3::new(3.0 * (5.0 * input.state.time).cos(), 0.0, 0.0), Vec3::ZERO);
        load.add_force(input.bodies[1].velocity.linear * -DRAG, Vec3::ZERO);
        if wants_damping {
            let drag = Mat3::diagonal(Vec3::splat(DRAG));
            load.damping += SpatialMatrix { linear_to_force: drag, ..SpatialMatrix::ZERO };
        }
    }
}

fn push() -> Stages<f64> {
    let mut stages = Stages::new();
    stages.add(StageKind::Air, Push);
    stages
}

/// `2 x'' + 2 x' + 20 x = 3 cos(5 t)` from rest at zero.
///
/// With `m = 2`, `c = 2`, `k = 20` the steady part is
/// `3 ((k - 25 m) cos(5 t) + 5 c sin(5 t)) / ((k - 25 m)^2 + (5 c)^2)`, and the
/// rest fades like `exp(-c t / 2 m)` at the rate `sqrt(k/m - (c / 2 m)^2) = sqrt(9.75)`.
#[test]
fn a_driven_oscillator_converges_to_its_exact_motion() {
    let (cosine, sine) = (3.0 * -30.0 / 1000.0, 3.0 * 10.0 / 1000.0);
    let rate = 9.75_f64.sqrt();
    // From x(0) = 0 and x'(0) = 0.
    let (a, b) = (-cosine, (-5.0 * sine - 0.5 * cosine) / rate);
    let fading = (-0.5_f64).exp() * (a * rate.cos() + b * rate.sin());
    let exact = cosine * 5.0_f64.cos() + sine * 5.0_f64.sin() + fading;

    for (integrator, order) in ALL {
        let error = |steps| {
            let mut builder = ModelBuilder::new();
            builder.options.gravity = Vec3::ZERO;
            let joint = JointSpec {
                kind: JointKind::Slide,
                axis: Vec3::new(1.0, 0.0, 0.0),
                // The drag of the stage does the rest.
                damping: 2.0 - DRAG,
                stiffness: 20.0,
                ..JointSpec::default()
            };
            let mass = MassProperties {
                mass: 2.0,
                // Does not turn, but every body needs one.
                principal: Vec3::splat(1.0),
                ..MassProperties::default()
            };
            builder.add_body(
                BodyHandle::WORLD,
                BodySpec { mass, joints: vec![joint], ..BodySpec::default() },
            );
            let state = run(builder, integrator, &push(), |_| {}, steps);
            (state.positions[0] - exact).abs()
        };
        // At 100 steps RK4 is at 1e-8, far above rounding.
        let steps = if order == 1 { 1000 } else { 100 };
        assert_order(&format!("oscillator, {integrator:?}"), order, error(steps), error(2 * steps));
    }
}

/// A free body with two equal moments of inertia `a` and a third `c`, that spins
/// with `n` about the third axis and with `s` about another.
///
/// Its angular velocity goes around the third axis at the rate `(c - a) n / a`,
/// while the body turns about its constant angular momentum `L` at the rate
/// `|L| / a` (L. D. Landau, E. M. Lifshitz, *Mechanics*, section 33).
#[test]
fn a_spinning_top_converges_to_its_exact_motion() {
    let (a, c) = (0.02_f64, 0.035);
    let (s, n) = (1.5, 4.0);
    let start = Quat::new(0.5, -0.1, 0.7, 0.3).normalized();
    let momentum = start.rotate(Vec3::new(a * s, 0.0, c * n));
    let around = Quat::from_rotation_vector(momentum * (1.0 / a));
    let precession = (c - a) * n / a;
    let back = Quat::from_rotation_vector(Vec3::new(0.0, 0.0, -precession));
    let exact = around * start * back;
    let exact_rate = Vec3::new(s * precession.cos(), s * precession.sin(), n);

    for (integrator, order) in ALL {
        let errors = |steps| {
            let mut builder = ModelBuilder::new();
            builder.options.gravity = Vec3::ZERO;
            let joint = JointSpec { kind: JointKind::Free, ..JointSpec::default() };
            let mass = MassProperties {
                mass: 1.0,
                principal: Vec3::new(a, a, c),
                ..MassProperties::default()
            };
            builder.add_body(
                BodyHandle::WORLD,
                BodySpec { mass, joints: vec![joint], ..BodySpec::default() },
            );
            let begin = |state: &mut State<f64>| {
                state.positions[3..].copy_from_slice(&start.to_array());
                state.velocities[3..].copy_from_slice(&[s, 0.0, n]);
            };
            let state = run(builder, integrator, &Stages::new(), begin, steps);
            let attitude = Quat::from_array(state.positions[3..].try_into().unwrap());
            let rate = Vec3::from_array(state.velocities[3..].try_into().unwrap());
            let turn = (exact.conjugate() * attitude).rotation_vector().norm();
            [turn, (rate - exact_rate).norm()]
        };
        let steps = if order == 1 { 1000 } else { 100 };
        let (coarse, fine) = (errors(steps), errors(2 * steps));
        assert_order(&format!("attitude, {integrator:?}"), order, coarse[0], fine[0]);
        assert_order(&format!("angular velocity, {integrator:?}"), order, coarse[1], fine[1]);
    }
}

/// No exact solution is known for a tree. But with order `n` the difference
/// between results falls by `2^n` each time the step is halved. The tree has
/// all kinds of joints, springs, damping, drag and a force that changes.
#[test]
fn a_tree_converges_with_the_order_of_the_integrator() {
    for (integrator, order) in ALL {
        let steps = if order == 1 { 2000 } else { 200 };
        let results = [1, 2, 4].map(|factor| {
            let mut builder = drone_with_arm(0.01);
            builder.options.gravity = Vec3::new(0.0, 0.0, -9.81);
            let state = run(builder, integrator, &push(), set_velocities, factor * steps);
            [state.positions, state.velocities].concat()
        });
        let difference = |a: &[f64], b: &[f64]| {
            a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt()
        };
        let coarse = difference(&results[0], &results[1]);
        let fine = difference(&results[1], &results[2]);
        assert_order(&format!("tree, {integrator:?}"), order, coarse, fine);
    }
}

fn tree<T: Real>(integrator: Integrator) -> Model<T> {
    let mut builder = drone_with_arm(0.01);
    builder.options.integrator = integrator;
    builder.build().unwrap()
}

#[test]
fn a_step_that_fails_changes_nothing_and_names_the_quantity() {
    for (integrator, _) in ALL {
        let model = tree::<f64>(integrator);
        let mut workspace = Workspace::new(&model);
        let mut check = |spoil: &dyn Fn(&mut State<f64>), quantity| {
            let mut state = State::new(&model);
            set_velocities(&mut state);
            step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
            let healthy = state.clone();
            spoil(&mut state);
            let before = format!("{state:?}");
            let result = step(&model, &Stages::new(), &mut state, &mut workspace);
            assert_eq!(result, Err(StateError::NotFinite { quantity }), "{integrator:?}");
            // As text, because NaN is not equal to itself.
            assert_eq!(format!("{state:?}"), before);

            // Nothing of it stays in the workspace.
            let (mut again, mut fresh) = (healthy.clone(), healthy);
            step(&model, &Stages::new(), &mut again, &mut workspace).unwrap();
            step(&model, &Stages::new(), &mut fresh, &mut Workspace::new(&model)).unwrap();
            assert_eq!(again, fresh);
        };
        check(&|state| state.time = f64::INFINITY, Quantity::Time);
        check(&|state| state.time_carry = f64::NAN, Quantity::TimeCarry);
        check(&|state| state.positions[7] = f64::NAN, Quantity::Positions);
        check(&|state| state.velocities[2] = f64::NEG_INFINITY, Quantity::Velocities);
        check(&|state| state.joint_forces[6] = f64::NAN, Quantity::JointForces);
        check(&|state| state.body_forces[2].linear.x = f64::NAN, Quantity::BodyForces);
        check(&|state| state.masses[1].mass = f64::NAN, Quantity::Masses);
        // Finite, but the result is too large.
        check(&|state| state.joint_forces[6] = 1e308, Quantity::Velocities);
        check(&|state| state.positions[3] = 1e200, Quantity::Velocities);
    }
}

#[test]
fn a_state_of_another_model_is_refused() {
    let model = tree::<f32>(Integrator::Euler);
    let mut state = State::new(&ModelBuilder::new().build::<f32>().unwrap());
    let before = state.clone();
    let result = step(&model, &Stages::new(), &mut state, &mut Workspace::new(&model));
    assert!(matches!(result, Err(StateError::WrongSize { .. })), "{result:?}");
    assert_eq!(state, before);
}
