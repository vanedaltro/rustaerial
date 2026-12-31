//! The environments around the steps. `exchange.py` compares whole episodes with rustaerial-env and
//! the network with PyTorch; this needs no Python.

use naga::back::{hlsl, spv};
use naga::valid::{Capabilities, ValidationFlags, Validator};
use rustaerial::math::Random;
use trial_gpu::batch::{Compiled, Tuning};
use trial_gpu::exchange::{DONE, Environments, SEEN, Sizes, model, source};
use trial_gpu::gpu::{Choice, Gpu};
use trial_gpu::quadrotor;

// Not a multiple of a work group.
const COPIES: usize = 100;
const SEED: u64 = (5 << 32) + 7;

/// Environments with one action for each exchange, which have begun.
fn fly(use_them: impl FnOnce(&Environments<'_>, Vec<f32>)) {
    let gpu =
        Gpu::open(&Choice::of_environment(), wgpu::Limits::defaults()).expect("there is a GPU");
    let model = model().expect("the example loads");
    let kernel = quadrotor::kernel(&model, Tuning::default()).expect("the kernel has it all");
    let compiled = Compiled::new(&gpu, kernel).expect("the shader is valid");
    let sizes = Sizes { copies: COPIES, decisions: 1, steps_per_action: 5, hidden: 64 };
    let all = Environments::new(&gpu, &compiled, &model, sizes, SEED, 10.0).expect("there is room");
    let seen = all.begin().expect("the GPU works");
    use_them(&all, seen);
}

/// Where the term `start_position` of rustaerial-env puts a copy, as the offset of the target.
fn start(copy: usize, episode: u64) -> [f32; 3] {
    let mut random = Random::new(SEED, copy as u32, episode << 32, 254);
    // From the place of the model, which is the target, up to 0.5 m along each axis. Added there
    // and taken away again, because that rounds.
    [0.0_f32, 0.0, 1.0].map(|at| at - (at + (random.uniform::<f32>() - 0.5)))
}

#[test]
fn episodes_begin_as_on_the_cpu_and_end_alone() {
    fly(|all, first| {
        for (copy, seen) in first.as_chunks::<SEEN>().0.iter().enumerate() {
            assert_eq!(seen[..3], start(copy, 0), "copy {copy}");
        }
        let mut actions = vec![-0.264; COPIES * DONE];
        actions[17 * DONE + 2] = f32::NAN;
        let mut seen = vec![0.0; COPIES * SEEN];
        let (mut rewards, mut reasons) = (vec![0.0; COPIES], vec![0.0; COPIES]);
        let mut last = vec![0.0; COPIES * SEEN];
        let out = [&mut seen[..], &mut rewards, &mut reasons, &mut last];
        all.exchange(&actions, out).expect("the GPU works");
        for (copy, seen) in seen.as_chunks::<SEEN>().0.iter().enumerate() {
            // Only the copy with an impossible action has failed (3) and begun again.
            assert_eq!(reasons[copy], if copy == 17 { 3.0 } else { 0.0 }, "copy {copy}");
            if copy == 17 {
                assert_eq!(seen[..3], start(copy, 1));
            } else {
                // Nearly the weight as thrust for 10 ms: it has hardly moved.
                let moved = seen[..3].iter().zip(start(copy, 0)).map(|(a, b)| (a - b).abs());
                assert!(moved.fold(0.0, f32::max) < 1e-3, "copy {copy}");
            }
        }
    });
}

/// As for the other shaders: translated, not run.
#[test]
fn the_shader_uses_nothing_beyond_the_standard() {
    let text = source(&model().expect("the example loads"), 64).expect("the motors have limits");
    let module = naga::front::wgsl::parse_str(&text)
        .unwrap_or_else(|error| panic!("{}", error.emit_to_string(&text)));
    let info = Validator::new(ValidationFlags::all(), Capabilities::empty())
        .validate(&module)
        .unwrap_or_else(|error| panic!("{}", error.emit_to_string(&text)));
    let words = spv::write_vec(&module, &info, &spv::Options::default(), None);
    assert!(!words.expect("SPIR-V can say it").is_empty());
    let mut out = String::new();
    let options = hlsl::Options { fake_missing_bindings: true, ..hlsl::Options::default() };
    hlsl::Writer::new(&mut out, &options, &hlsl::PipelineOptions::default())
        .write(&module, &info, None)
        .expect("HLSL can say it");
}
