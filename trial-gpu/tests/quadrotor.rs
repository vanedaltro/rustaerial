//! The quadcopter on the GPU of this machine against the CPU. Fails without a GPU.

use std::sync::Arc;

use rustaerial::math::{SpatialForce, Vec3};
use rustaerial::model::{BatchState, Integrator, Model, Quantity, State};
use trial_gpu::batch::{Compiled, GpuBatch, Guards, Rhythm, Tuning};
use trial_gpu::compare::{LIMIT, flights, rearranged, simulation};
use trial_gpu::gpu::{Choice, Gpu};
use trial_gpu::models::{self, FLIGHT, WILD};
use trial_gpu::quadrotor;

// Not a multiple of a block or of a work group.
const COPIES: usize = 100;

fn gpu() -> Gpu {
    Gpu::open(&Choice::of_environment(), wgpu::Limits::defaults()).expect("there is a GPU")
}

fn model(integrator: Integrator) -> Arc<Model<f32>> {
    let builder = models::quadrotor(integrator).expect("the example loads");
    Arc::new(builder.build().expect("the model is valid"))
}

/// Flies on the GPU and returns the states in blocks of 8, and the failures.
fn fly(
    gpu: &Gpu,
    model: &Model<f32>,
    start: &BatchState<f32>,
    steps: u32,
    tuning: Tuning,
    rhythm: Rhythm,
) -> (BatchState<f32>, Vec<(usize, Quantity)>) {
    let kernel = quadrotor::kernel(model, tuning).expect("the kernel has it all");
    let compiled = Compiled::new(gpu, kernel).expect("the shader is valid");
    let batch = GpuBatch::new(gpu, &compiled, start.copies()).expect("there is room");
    let width = compiled.kernel.layout.batch_width(start.copies());
    let mut states = rearranged(model, start, width).expect("the states fit");
    batch.upload(&states).expect("the GPU works");
    batch.step(steps, rhythm).expect("the GPU works");
    let (_, failures) = batch.download(&mut states, 0.002).expect("the GPU works");
    (rearranged(model, &states, 8).expect("the states fit"), failures)
}

/// Two steps from wild states with every model. Flights of some of them end farther apart than the
/// limit, but two steps may differ only by a few roundings, so a part that is wrong shows here.
/// Rotors start at the speed of their commands, and the second step gives them new ones.
#[test]
fn every_part_makes_the_steps_of_the_cpu() {
    let gpu = gpu();
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        for (name, builder) in models::parts(integrator).expect("the example loads") {
            let result = flights(&gpu, &builder, Tuning::default(), COPIES, 2, 1, WILD);
            let result = result.expect("the GPU works");
            assert_eq!(result["failures_gpu"], 0, "{name}");
            // One rounding of 10 m/s or 10 rad/s is 1e-6, and one of 1,000 rad/s is 6e-5.
            for (kind, most) in
                [("velocity m/s", 3e-6), ("rate rad/s", 3e-6), ("rotor speed rad/s", 1e-3)]
            {
                let far = result["differences"][kind]["gpu_to_cpu32"]["max"].as_f64();
                let far = far.expect("a number");
                assert!(far <= most, "{name} {integrator:?}: {far:e} {kind}");
            }
        }
    }
}

#[test]
fn flights_agree_with_the_cpu() {
    let gpu = gpu();
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        let plain = models::quadrotor(integrator).expect("the example loads");
        for builder in [plain.clone(), models::with_tables(plain)] {
            let result = flights(&gpu, &builder, Tuning::default(), COPIES, 500, 10, FLIGHT);
            let result = result.expect("the GPU works");
            let most = result["max_position_difference_m"].as_f64().expect("a number");
            assert!(most <= LIMIT, "{integrator:?}: {most:e}");
        }
    }
}

/// Layouts and rhythms give the same bits. Without the guards of loops the compiler of the GPU
/// arranges sums in another order, which WGSL allows it, so only the last digits may differ.
#[test]
fn settings_do_not_change_results() {
    let (gpu, model) = (gpu(), model(Integrator::Euler));
    let start = simulation(&model, COPIES, 1, FLIGHT).expect("the model is valid");
    let start = start.states();
    let usual = (Tuning::default(), Rhythm::default());
    let (expected, _) = fly(&gpu, &model, start, 103, usual.0, usual.1);
    let one_by_one = Rhythm { steps_per_dispatch: 1, dispatches_per_submission: 7 };
    for (tuning, rhythm, most) in [
        (usual.0, usual.1, 0.0),
        (Tuning { width: Some(8), ..usual.0 }, usual.1, 0.0),
        (Tuning { width: Some(1), group: 7, ..usual.0 }, usual.1, 0.0),
        (usual.0, one_by_one, 0.0),
        (Tuning { guards: Guards::ALL, ..usual.0 }, usual.1, 1e-5),
    ] {
        let (found, _) = fly(&gpu, &model, start, 103, tuning, rhythm);
        let positions = |states: &BatchState<f32>| states.array(Quantity::Positions).to_vec();
        let pairs = positions(&found).into_iter().zip(positions(&expected));
        let far = pairs.map(|(a, b)| (a - b).abs()).fold(0.0, f32::max);
        assert!(far <= most, "{tuning:?} {rhythm:?}: {far:e}");
        assert_eq!(found.steps(), expected.steps());
    }
}

/// A copy that fails keeps the state of before that step, and the others fly on.
#[test]
fn a_failure_stops_one_copy_as_on_the_cpu() {
    let (gpu, model) = (gpu(), model(Integrator::Euler));
    let mut cpu = simulation(&model, COPIES, 1, FLIGHT).expect("the model is valid");
    let states = cpu.states_mut();
    states.array_mut(Quantity::Controls)[3] = f32::NAN;
    // Copies 3 and 5 are in the first block, whose first lanes are these.
    states.array_mut(Quantity::Velocities)[5] = f32::NAN;
    // Fast enough to leave the range of the number type after some steps.
    let mut state = State::new(&model);
    states.load(7, &mut state).expect("it exists");
    state.velocities[2] = 1e18;
    states.store(7, &state).expect("it exists");
    let start = cpu.states().clone();
    cpu.step(50).expect("the states fit");
    let expected: Vec<_> = cpu.failures().map(|failure| failure.copy).collect();
    let (found, failures) = fly(&gpu, &model, &start, 50, Tuning::default(), Rhythm::default());
    let copies: Vec<_> = failures.iter().map(|(copy, _)| *copy).collect();
    assert_eq!(copies, expected);
    for &copy in &expected {
        assert_eq!(found.steps()[copy], cpu.states().steps()[copy], "copy {copy}");
    }
    let mut other = State::new(&model);
    for copy in (0..COPIES).filter(|copy| !expected.contains(copy)) {
        found.load(copy, &mut state).expect("it exists");
        cpu.states().load(copy, &mut other).expect("it exists");
        assert!((state.positions[0] - other.positions[0]).abs() < 1e-4, "copy {copy}");
    }
}

/// Forces of the user, on the joint and on the body.
#[test]
fn applied_forces_act_as_on_the_cpu() {
    let gpu = gpu();
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        let model = model(integrator);
        let mut cpu = simulation(&model, COPIES, 1, FLIGHT).expect("the model is valid");
        let mut state = State::new(&model);
        for copy in 0..COPIES {
            cpu.states().load(copy, &mut state).expect("it exists");
            state.joint_forces.copy_from_slice(&[1.0, -2.0, 0.5, 0.01, -0.02, 0.03]);
            state.body_forces[1] =
                SpatialForce::new(Vec3::new(0.02, 0.01, -0.01), Vec3::new(-0.5, 1.0, 2.0));
            state.masses[1].center = Vec3::new(0.01, -0.02, 0.005);
            cpu.states_mut().store(copy, &state).expect("it exists");
        }
        let start = cpu.states().clone();
        cpu.step(100).expect("the states fit");
        let (found, _) = fly(&gpu, &model, &start, 100, Tuning::default(), Rhythm::default());
        let pairs =
            found.array(Quantity::Positions).iter().zip(cpu.states().array(Quantity::Positions));
        let most = pairs.map(|(a, b)| (a - b).abs()).fold(0.0, f32::max);
        assert!(most < 1e-5, "{integrator:?}: {most:e}");
    }
}

/// After a minute the charge is that of the CPU, although the summation is another one.
#[test]
fn charge_does_not_drift() {
    let (gpu, model) = (gpu(), model(Integrator::Euler));
    let mut start = simulation(&model, 8, 1, FLIGHT).expect("the model is valid");
    // All rotors the same, so that no copy tumbles.
    start.states_mut().array_mut(Quantity::Controls).fill(2.5);
    let states = start.states().clone();
    let steps = 30_000;
    start.step(steps as usize).expect("the states fit");
    let (found, _) = fly(&gpu, &model, &states, steps, Tuning::default(), Rhythm::default());
    for copy in 0..8 {
        let charge = |states: &BatchState<f32>| {
            let battery = states.copy(copy).and_then(|copy| copy.battery(0)).expect("it exists");
            f64::from(battery.charge_used) - f64::from(battery.charge_carry)
        };
        let (gpu, cpu) = (charge(&found), charge(start.states()));
        assert!((gpu / cpu - 1.0).abs() < 1e-4, "copy {copy}: {gpu} instead of {cpu}");
    }
}
