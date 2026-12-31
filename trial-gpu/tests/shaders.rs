//! Every shader is translated for Vulkan and Direct3D too, on any machine. This does not run it
//! there, but it shows that nothing in it belongs to one platform.

use naga::back::{hlsl, spv};
use naga::valid::{Capabilities, ValidationFlags, Validator};
use rustaerial::model::Integrator;
use trial_gpu::batch::{Guards, Tuning};
use trial_gpu::{models, quadrotor};

/// Translates a shader that may use nothing beyond the WebGPU standard.
fn translate(name: &str, source: &str) {
    let module = naga::front::wgsl::parse_str(source)
        .unwrap_or_else(|error| panic!("{name}: {}", error.emit_to_string(source)));
    let info = Validator::new(ValidationFlags::all(), Capabilities::empty())
        .validate(&module)
        .unwrap_or_else(|error| panic!("{name}: {}", error.emit_to_string(source)));
    let words = spv::write_vec(&module, &info, &spv::Options::default(), None);
    assert!(!words.unwrap_or_else(|error| panic!("{name}: {error}")).is_empty());
    let mut text = String::new();
    let options = hlsl::Options { fake_missing_bindings: true, ..hlsl::Options::default() };
    hlsl::Writer::new(&mut text, &options, &hlsl::PipelineOptions::default())
        .write(&module, &info, None)
        .unwrap_or_else(|error| panic!("{name}: {error}"));
}

#[test]
fn shaders_use_nothing_beyond_the_standard() {
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        for (name, builder) in models::parts(integrator).expect("the example loads") {
            let model = builder.build().expect("the model is valid");
            for baked in [false, true] {
                for width in [None, Some(8)] {
                    let tuning = Tuning { width, baked, guards: Guards::ALL, ..Tuning::default() };
                    let kernel = quadrotor::kernel(&model, tuning).expect("the kernel has it all");
                    translate(name, &kernel.source);
                }
            }
        }
    }
}

#[test]
fn a_model_that_needs_more_is_refused() {
    let builder = models::quadrotor(Integrator::RungeKutta4).expect("the example loads");
    let model = builder.build().expect("the model is valid");
    let problem = quadrotor::kernel(&model, Tuning::default()).expect_err("Runge-Kutta 4");
    assert_eq!(problem, "the kernel cannot simulate: Runge-Kutta 4");
}
