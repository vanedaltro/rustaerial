//! Tendons of model files, compared with MuJoCo. The script `tests/data/tendon.py` stores what
//! it calculates.

use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_format::Loader;
use rustaerial_model::{Stages, State, StateError};

use crate::forces::{cases, difference, numbers};

const FORCES: &str = include_str!("../tendon/forces.json");

#[test]
fn the_forces_of_tendons_are_those_of_mujoco() {
    for case in &cases(FORCES) {
        case.check_forces();
    }
}

#[test]
fn motion_with_tendons_is_that_of_mujoco() {
    for case in &cases(FORCES) {
        case.check_motion();
    }
}

/// The forces in 32 bit are those of MuJoCo, which has only 64, up to rounding.
#[test]
fn forces_in_32_bit_are_those_of_mujoco() {
    let mut largest = [(0.0, String::new()), (0.0, String::new())];
    for case in &cases(FORCES) {
        let loaded = Loader::new().load_text(case.expected["xml"].as_str().unwrap(), "case.xml");
        let model = loaded.unwrap().builder.build::<f32>().unwrap();
        let mut state = State::new(&model);
        #[allow(clippy::cast_possible_truncation, reason = "this is what the test is about")]
        let short = |values: &[f64]| values.iter().map(|value| *value as f32).collect::<Vec<_>>();
        state.positions = short(&case.state.positions);
        state.velocities = short(&case.state.velocities);
        state.controls = short(&case.state.controls);
        state.activations = short(&case.state.activations);
        let mut workspace = Workspace::new(&model);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        let long =
            |values: &[f32]| values.iter().map(|value| f64::from(*value)).collect::<Vec<_>>();
        let tendons = 0..model.tendons().len();
        let lengths: Vec<_> = tendons.map(|own| workspace.tendon(own).unwrap().length).collect();
        for (most, (ours, name)) in largest.iter_mut().zip([
            (long(&lengths), "tendon_lengths"),
            (long(workspace.accelerations()), "accelerations"),
        ]) {
            let found = difference(&ours, &numbers(&case.expected[name]));
            assert!(found.is_finite(), "{name} of {}", case.title);
            if found > most.0 {
                *most = (found, format!("{name} of {}", case.title));
            }
        }
    }
    println!("{largest:?}");
    // Rounding is 6e-8, and a light part at the end of an arm makes it a few hundred times larger.
    assert!(largest[0].0 < 1e-6 && largest[1].0 < 1e-4, "{largest:?}");
}

/// Pulls so strong that speeds become infinite, maybe within a step. That is a message and never a
/// panic, also for a cable without damping.
#[test]
fn a_cable_that_pulls_too_hard_ends_with_a_message() {
    let path = "<site site='hook'/><site site='eye'/>";
    for integrator in ["Euler", "implicitfast", "RK4"] {
        for (mass, stiffness) in [("0.01", "1e5"), ("0.2", "1e9"), ("0.01", "1e300")] {
            for more in ["", "damping='0.1'", "armature='0.1'", "damping='1' armature='1'"] {
                // A cable, and an ordinary spring.
                for rest in ["0 0.5", "0.5"] {
                    let text = format!(
                        "<mujoco><option integrator='{integrator}'/><worldbody>\
                         <site name='hook' pos='0 0 2'/><body pos='0 0 1'><freejoint/>\
                         <geom size='.05' mass='{mass}'/><site name='eye'/></body></worldbody>\
                         <tendon><spatial springlength='{rest}' stiffness='{stiffness}' {more}>\
                         {path}</spatial></tendon></mujoco>"
                    );
                    let model = Loader::new().load_text(&text, "cable.xml").unwrap().model;
                    let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
                    let mut steps = (0..10_000)
                        .map(|_| step(&model, &Stages::new(), &mut state, &mut workspace));
                    let end = steps.find_map(Result::err);
                    let what = format!("{integrator} {mass} {stiffness} {more} {rest}: {end:?}");
                    // With much inertia, the weakest of these is not too hard.
                    if !(more.contains("armature") && stiffness == "1e5") {
                        assert!(matches!(end, Some(StateError::NotFinite { .. })), "{what}");
                    }
                }
            }
        }
    }
}
