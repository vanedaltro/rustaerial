//! Compares controllers and motors inside of actuators with what MuJoCo compiles from the same
//! files.

use rustaerial_format::{Loaded, Loader, Memory};
use rustaerial_model::{Actuator, DcMotor, Inputs, Law, Model, Orientation, Pid, Range, Target};

use crate::compare::{self, Expected, number};
use crate::forces::{Case, cases};

fn word(inputs: Inputs) -> f64 {
    let Inputs { position, velocity, force, voltage } = inputs;
    let all = [(position, 1.0), (velocity, 2.0), (force, 4.0), (voltage, 8.0)];
    let sum = all.iter().map(|(is_there, bit)| if *is_there { *bit } else { 0.0 }).sum();
    if sum == 0.0 { 16.0 } else { sum }
}

/// The numbers of `gainprm`, `biasprm` and `dynprm` that a law has, and what it leaves open.
fn numbers(law: &Law<f64>, actuator: &Actuator<f64>) -> [[Option<f64>; 9]; 3] {
    let some = |values: &[f64]| std::array::from_fn(|at| values.get(at).copied());
    match law {
        Law::Affine => [[None; 9]; 3],
        Law::Pid(pid) => {
            let mut dynamics = [None; 9];
            if !actuator.activations.is_empty() {
                dynamics = some(&[pid.integral_limit, pid.slew_rate]);
            }
            [some(&[pid.integral_gain]), some(&actuator.bias), dynamics]
        }
        Law::Orientation(_) => [some(&actuator.gain[..1]), some(&actuator.bias), [None; 9]],
        Law::DcMotor(motor) => {
            let DcMotor { heat, friction, .. } = motor;
            let [gain, integral, damping] = motor.controller;
            [
                some(&[
                    motor.resistance,
                    motor.constant,
                    heat.coefficient,
                    heat.reference,
                    gain,
                    integral,
                    damping,
                    motor.voltage_limit,
                ]),
                some(
                    &[
                        &motor.cogging[..],
                        &[friction.sliding, friction.static_friction, friction.speed],
                    ]
                    .concat(),
                ),
                some(&[
                    motor.electrical_time,
                    motor.current_rate,
                    heat.resistance,
                    heat.capacity,
                    heat.ambient,
                    friction.stiffness,
                    friction.damping,
                    motor.slew_rate,
                    motor.integral_limit,
                ]),
            ]
        }
    }
}

/// Compares those that have another law than gain and bias.
pub fn compare(model: &Model<f64>, expected: &mut Expected<'_>) {
    if model.laws().is_empty() {
        return;
    }
    let actuators = model.actuators();
    expected.same("actuator_ctrlnum", actuators.iter().map(|own| number(own.controls.len())));
    let words = expected.numbers("actuator_ctrlspec");
    let types = ["gain", "bias", "dyn"].map(|name| {
        let numbers = expected.numbers(&format!("actuator_{name}prm"));
        (name, expected.numbers(&format!("actuator_{name}type")), numbers)
    });
    for (index, actuator) in actuators.iter().enumerate() {
        let Some(law) = actuator.law.map(|law| model.laws()[law]) else { continue };
        let has_states = !actuator.activations.is_empty();
        let (kinds, input) = match law {
            Law::Affine => panic!("such an actuator has no law"),
            Law::Pid(pid) => ([5.0, 1.0, if has_states { 6.0 } else { 0.0 }], word(pid.inputs)),
            Law::DcMotor(motor) => ([3.0, 3.0, 5.0], word(motor.inputs)),
            Law::Orientation(Orientation { takes_quaternion, is_integrated }) => {
                ([4.0, 4.0, f64::from(is_integrated)], if takes_quaternion { 2.0 } else { 1.0 })
            }
        };
        let what = |name: &str| format!("{name} of actuator {index}");
        expected.close(&what("input"), &[words[index]], &[input]);
        for ((name, kind, values), (ours, own)) in
            types.iter().zip(numbers(&law, actuator).iter().zip(kinds))
        {
            expected.close(&what(&format!("{name}type")), &[kind[index]], &[own]);
            let theirs = &values[10 * index..][..9];
            let ours: Vec<_> =
                ours.iter().zip(theirs).map(|(own, other)| own.unwrap_or(*other)).collect();
            expected.close(&what(&format!("{name}prm")), theirs, &ours);
        }
    }
}

/// The limits of each control value. MuJoCo has them one by one.
pub fn control_ranges(model: &Model<f64>, actuator: &Actuator<f64>) -> Vec<Option<Range<f64>>> {
    match actuator.law.map(|law| &model.laws()[law]) {
        Some(Law::Pid(Pid { inputs, velocity_range, input_force_range, .. })) => {
            let all = [
                (inputs.position, actuator.control_range),
                (inputs.velocity, *velocity_range),
                (inputs.force, *input_force_range),
            ];
            all.into_iter().filter_map(|(is_there, range)| is_there.then_some(range)).collect()
        }
        _ => vec![actuator.control_range; actuator.controls.len()],
    }
}

#[test]
fn controllers_and_motors_are_those_of_mujoco() {
    compare::folder("servos");
}

const FORCES: &str = include_str!("../servos/forces.json");

#[test]
fn forces_at_one_moment_are_those_of_mujoco() {
    cases(FORCES).iter().for_each(Case::check_forces);
}

#[test]
fn motion_over_steps_is_that_of_mujoco() {
    cases(FORCES).iter().for_each(Case::check_motion);
}

/// Nothing of what the models for the comparison above have is left out.
#[test]
fn all_servos_act() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/models/servos/kinds.xml");
    let loaded: Loaded = rustaerial_format::load_file(path).unwrap();
    assert!(loaded.model.actuators().iter().all(|actuator| actuator.is_enabled));
}

/// MuJoCo gives three numbers for each of these sensors, and here there is one.
#[test]
fn a_sensor_of_an_attitude_servo_says_that_it_has_one_number() {
    let text = r#"<mujoco>
      <worldbody><body><joint name="neck" type="ball"/><geom size="0.1"/></body></worldbody>
      <actuator><orientation name="head" joint="neck" kp="1"/></actuator>
      <sensor>
        <actuatorfrc actuator="head"/>
      </sensor></mujoco>"#;
    let loaded = rustaerial_format::Loader::new().load_text(text, "head.xml").unwrap();
    let [warning] = loaded.warnings.messages() else { panic!("{}", loaded.warnings) };
    assert!(warning.text.contains("one number") && warning.text.contains("three"), "{warning}");
    assert_eq!((warning.place.line, loaded.model.sensor_value_count()), (5, 1));
}

/// The world can pull as well as any body. That of an attached model is not attached, and its
/// actuator neither, as in MuJoCo.
#[test]
fn the_world_can_pull() {
    let pulls = r#"<actuator><adhesion body="world" gain="20" ctrlrange="0 1"/></actuator>"#;
    let ball = r#"<body name="ball"><freejoint/><geom size="0.1"/></body>"#;
    let part = format!("<mujoco><worldbody>{ball}</worldbody>{pulls}</mujoco>");
    let all = r#"<mujoco><asset><model name="p" file="part.xml"/></asset><worldbody>
        <attach model="p" body="ball" prefix="a"/></worldbody></mujoco>"#;
    let files = Memory::new().with("part.xml", part).with("all.xml", all);
    for (file, count) in [("part.xml", 1), ("all.xml", 0)] {
        let model = Loader::new().with_files(&files).load_file(file).unwrap().model;
        assert_eq!(model.actuators().len(), count, "{file}");
        assert!(model.actuators().iter().all(|own| own.target == Target::Body(0)), "{file}");
    }
}
