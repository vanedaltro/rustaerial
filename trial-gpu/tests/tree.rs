//! The tree on the GPU of this machine against the CPU. Fails without a GPU, except for the
//! tests of the text.

use naga::back::{hlsl, spv};
use naga::valid::{Capabilities, ValidationFlags, Validator};
use std::sync::Arc;

use rustaerial::model::{BatchState, Integrator, Model, Quantity};
use serde_json::Value;
use trial_gpu::batch::{Compiled, GpuBatch, Rhythm, Tuning};
use trial_gpu::compare::{LIMIT, rearranged};
use trial_gpu::gpu::{Choice, Gpu};
use trial_gpu::tree::{self, PRIVATE_LIMIT, Way};
use trial_gpu::tree_check::{FLIGHT, Flight, Spread, WILD, flights, parts, simulation};

const INTEGRATORS: [Integrator; 2] = [Integrator::Euler, Integrator::ImplicitFast];

fn gpu() -> Gpu {
    Gpu::open(&Choice::of_environment(), wgpu::Limits::defaults()).expect("there is a GPU")
}

fn largest(result: &Value, kind: &str, pair: &str) -> f64 {
    result["differences"][kind][pair]["max"].as_f64().expect("a number")
}

/// One step from wild states, with every part of the tree, integrator and way to solve. The new
/// rates are compared with 64 bit, and a step may add no more error than a few roundings do.
#[test]
fn every_part_makes_the_step_of_the_cpu() {
    let gpu = gpu();
    for integrator in INTEGRATORS {
        for (name, builder) in parts(integrator).expect("the models are valid") {
            for way in Way::ALL {
                let flight = Flight { copies: 100, steps: 1, steps_per_decision: 1, spread: WILD };
                let result = flights(&gpu, &builder, Tuning::default(), way, flight);
                let result = result.expect("the GPU works");
                assert_eq!(result["failures_gpu"], 0, "{name}");
                // Rates are up to 10 rad/s, more at the hinges after a step, and one rounding of
                // 10 is 1e-6.
                let rate = largest(&result, "largest hinge rate rad/s", "gpu_to_cpu64");
                let cpu = largest(&result, "largest hinge rate rad/s", "cpu32_to_cpu64");
                assert!(rate <= 1e-5 + 3.0 * cpu, "{name} {integrator:?} {way:?}: {rate:e}");
                let place = largest(&result, "farthest origin of any body m", "gpu_to_cpu64");
                assert!(place <= 2e-6, "{name} {integrator:?} {way:?}: {place:e}");
            }
        }
    }
}

/// Hinges that have turned many times. The sine of the shader is its own, see `tree.wgsl`.
#[test]
fn hinges_may_turn_far() {
    let builder = tree::drone_with_arms(Integrator::Euler).expect("the file loads");
    let spread = Spread { angle: 300.0, ..FLIGHT };
    let flight = Flight { copies: 100, steps: 1, steps_per_decision: 1, spread };
    let result = flights(&gpu(), &builder, Tuning::default(), Way::USUAL, flight);
    let kind = "farthest origin of any body m";
    let result = result.expect("the GPU works");
    // One rounding of 300 rad is 1.5e-5, and an arm is about 0.3 m long.
    assert!(largest(&result, kind, "gpu_to_cpu64") <= 1e-5);
}

#[test]
fn flights_with_working_arms_agree_with_the_cpu() {
    let gpu = gpu();
    for integrator in INTEGRATORS {
        let builder = tree::drone_with_arms(integrator).expect("the file loads");
        for way in Way::ALL {
            let flight = Flight { copies: 100, steps: 500, steps_per_decision: 10, spread: FLIGHT };
            let result = flights(&gpu, &builder, Tuning::default(), way, flight);
            let most = largest(
                &result.expect("the GPU works"),
                "farthest origin of any body m",
                "gpu_to_cpu32",
            );
            assert!(most <= LIMIT, "{integrator:?} {way:?}: {most:e}");
        }
    }
}

/// Moves the copies on the GPU and returns the states in blocks of 8, and the copies that failed.
fn fly(
    gpu: &Gpu,
    model: &Model<f32>,
    start: &BatchState<f32>,
    steps: u32,
    tuning: Tuning,
    rhythm: Rhythm,
) -> (BatchState<f32>, Vec<usize>) {
    let kernel = tree::kernel(model, tuning).expect("the kernel has it all");
    let compiled = Compiled::new(gpu, kernel).expect("the shader is valid");
    let batch = GpuBatch::new(gpu, &compiled, start.copies()).expect("there is room");
    let width = compiled.kernel.layout.batch_width(start.copies());
    let mut states = rearranged(model, start, width).expect("the states fit");
    batch.upload(&states).expect("the GPU works");
    batch.step(steps, rhythm).expect("the GPU works");
    let (_, failures) = batch.download(&mut states, 0.002).expect("the GPU works");
    let failed = failures.into_iter().map(|(copy, _)| copy).collect();
    (rearranged(model, &states, 8).expect("the states fit"), failed)
}

fn drone() -> Arc<Model<f32>> {
    let builder = tree::drone_with_arms(Integrator::Euler).expect("the file loads");
    Arc::new(builder.build().expect("the model is valid"))
}

#[test]
fn layouts_and_rhythms_give_the_same_bits() {
    let (gpu, model) = (gpu(), drone());
    let start = simulation(&model, 100, 1, WILD).expect("the model is valid");
    let (tuning, rhythm) = (Tuning::default(), Rhythm::default());
    let (expected, _) = fly(&gpu, &model, start.states(), 103, tuning, rhythm);
    let one_by_one = Rhythm { steps_per_dispatch: 1, dispatches_per_submission: 7 };
    for (tuning, rhythm) in [
        (Tuning { width: Some(8), ..tuning }, rhythm),
        (Tuning { width: Some(1), group: 7, ..tuning }, rhythm),
        (tuning, one_by_one),
    ] {
        let (found, _) = fly(&gpu, &model, start.states(), 103, tuning, rhythm);
        for quantity in [Quantity::Positions, Quantity::Velocities] {
            assert_eq!(found.array(quantity), expected.array(quantity), "{tuning:?} {rhythm:?}");
        }
    }
}

/// A copy that fails keeps the state of before that step, and the others go on.
#[test]
fn a_failure_stops_one_copy_as_on_the_cpu() {
    let (gpu, model) = (gpu(), drone());
    let mut cpu = simulation(&model, 40, 1, FLIGHT).expect("the model is valid");
    let states = cpu.states_mut();
    // Copies 1, 3 and 5 are in the first block, so these are first elements in lanes 1, 3 and 5,
    // and the rate of the first hinge.
    states.array_mut(Quantity::Controls)[1] = f32::NAN;
    states.array_mut(Quantity::Velocities)[3] = f32::NAN;
    let width = states.width();
    states.array_mut(Quantity::Velocities)[6 * width + 5] = 1e19;
    let start = cpu.states().clone();
    cpu.step(50).expect("the states fit");
    let expected: Vec<_> = cpu.failures().map(|failure| failure.copy).collect();
    assert_eq!(expected, [1, 3, 5]);
    let (found, failed) = fly(&gpu, &model, &start, 50, Tuning::default(), Rhythm::default());
    assert_eq!(failed, expected);
    assert_eq!(found.steps()[..40], cpu.states().steps()[..40]);
}

/// The shaders need nothing beyond the standard, translate for Vulkan and Direct3D, and use as
/// much private memory as the kernel says.
#[test]
fn shaders_are_portable_and_small_enough() {
    for integrator in INTEGRATORS {
        for (name, builder) in parts(integrator).expect("the models are valid") {
            let model = builder.build().expect("the model is valid");
            for way in Way::ALL {
                let kernel = tree::kernel_in(&model, Tuning::default(), way).expect("it has all");
                let source = &kernel.source;
                let module = naga::front::wgsl::parse_str(source)
                    .unwrap_or_else(|error| panic!("{name}: {}", error.emit_to_string(source)));
                let info = Validator::new(ValidationFlags::all(), Capabilities::empty())
                    .validate(&module)
                    .unwrap_or_else(|error| panic!("{name}: {}", error.emit_to_string(source)));
                let words = spv::write_vec(&module, &info, &spv::Options::default(), None);
                assert!(!words.expect("it translates").is_empty());
                let options = hlsl::Options { fake_missing_bindings: true, ..Default::default() };
                let mut text = String::new();
                hlsl::Writer::new(&mut text, &options, &hlsl::PipelineOptions::default())
                    .write(&module, &info, None)
                    .expect("it translates");
                let private: u32 = module
                    .global_variables
                    .iter()
                    .filter(|(_, variable)| variable.space == naga::AddressSpace::Private)
                    // The specification gives a bool 4 bytes, naga counts 1.
                    .map(|(_, variable)| {
                        module.types[variable.ty].inner.size(module.to_ctx()).next_multiple_of(4)
                    })
                    .sum();
                let bodies = model.bodies().len() - 1;
                let told = tree::private_bytes(bodies, model.actuators().len(), way.solver);
                assert_eq!(private as usize, told, "{name} {way:?}");
            }
        }
    }
}

#[test]
fn what_does_not_fit_is_refused() {
    let runge_kutta = tree::drone_with_arms(Integrator::RungeKutta4).expect("the file loads");
    let model = runge_kutta.build().expect("the model is valid");
    let problem = tree::kernel(&model, Tuning::default()).expect_err("Runge-Kutta 4");
    assert_eq!(problem, "the kernel cannot simulate: Runge-Kutta 4");
    let large = tree::chains(Integrator::Euler, 5, 8).build().expect("the model is valid");
    let problem = tree::kernel(&large, Tuning::default()).expect_err("41 bodies");
    assert!(problem.contains(&format!("only {PRIVATE_LIMIT} are sure")), "{problem}");
}
