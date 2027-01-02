//! Steady flight of vehicles with joints: a quadcopter whose front arm with two rotors tilts.

use std::sync::Arc;

use rustaerial_analysis::{
    Evaluator, Flight, Found, JointRule, Measure, Number, Preference, Trim, Trimmer,
};
use rustaerial_format::Loader;
use rustaerial_model::{Model, State};
use rustaerial_sim::Simulation;

/// `joint` are further attributes of the tilt, and `servo` its actuator, if it has one.
fn model(joint: &str, servo: &str) -> Arc<Model<f64>> {
    let text = format!(
        r#"<mujoco>
  <option timestep="0.002" integrator="RK4"/>
  <custom><text name="rustaerial"><![CDATA[<aerial version="1">
    <default><rotor diameter="0.3" inertia="5e-5" ct="0.11" cp="0.045"><motor time_constant="0.05"/></rotor></default>
    <rotor name="fl" actuator="fl" spin="cw"/> <rotor name="fr" actuator="fr" spin="ccw"/>
    <rotor name="rl" actuator="rl" spin="ccw"/> <rotor name="rr" actuator="rr" spin="cw"/>
    <drag body="hull" area="0.02 0.05 0.05" cd="1"/>
  </aerial>]]></text></custom>
  <worldbody><body name="hull" pos="0 0 20">
    <freejoint/>
    <inertial pos="0 0 0" mass="1.5" diaginertia="0.02 0.02 0.03"/>
    <site name="rl" pos="-0.2 0.2 0"/> <site name="rr" pos="-0.2 -0.2 0"/>
    <body name="arm" pos="0.2 0 0">
      <joint name="tilt" axis="0 1 0" {joint}/>
      <inertial pos="0 0 0.02" mass="0.3" diaginertia="0.004 0.001 0.004"/>
      <site name="fl" pos="0 0.2 0.03"/> <site name="fr" pos="0 -0.2 0.03"/>
    </body>
  </body></worldbody>
  <actuator>
    <motor name="fl" site="fl" gear="0 0 1 0 0 0.02" ctrlrange="0 12"/>
    <motor name="fr" site="fr" gear="0 0 1 0 0 -0.02" ctrlrange="0 12"/>
    <motor name="rl" site="rl" gear="0 0 1 0 0 -0.02" ctrlrange="0 12"/>
    <motor name="rr" site="rr" gear="0 0 1 0 0 0.02" ctrlrange="0 12"/>
    {servo}
  </actuator>
</mujoco>"#
    );
    Arc::new(Loader::new().load_text(&text, "tilt.xml").expect("it loads").model)
}

fn find(model: &Arc<Model<f64>>, trim: &Trim) -> Found {
    let mut trimmer = Trimmer::new(Arc::clone(model), trim).expect("the trim is possible");
    trimmer.find(&State::new(model)).expect("the start is right")
}

#[test]
fn of_many_hovers_the_one_with_the_least_power_is_chosen() {
    let model = model("", "");
    let tilt = model.joint_named("tilt").expect("it is there");
    let mut trim = Trim::new(&model, 1, Flight::hover());
    trim.joints.push((tilt, JointRule::Held(Number::free(0.5, -1.5, 1.5))));
    let near = find(&model, &trim);
    assert!(near.is_steady() && near.is_best, "{near}");
    assert_eq!(near.freedom, 1);
    let angle = near.value("joint tilt").expect("it is free");
    assert!(angle > 0.2, "{angle}");

    trim.preference = Preference::Least(Measure::Power);
    let least = find(&model, &trim);
    assert!(least.is_steady() && least.is_best, "{least}");
    assert!(least.power < near.power, "{} {}", least.power, near.power);
    // A neighbour can begin there, also with its tilt.
    let mut next = trim.clone();
    next.begin_at(&least);
    let JointRule::Held(Number::Free(tilt)) = next.joints[0].1 else { panic!("it is free") };
    assert_eq!(Some(tilt.start), least.value("joint tilt"));
    // The best is where a little more or less tilt does not help.
    let angle = least.value("joint tilt").expect("it is free");
    for other in [angle - 0.02, angle + 0.02] {
        trim.joints[0].1 = JointRule::Held(Number::Given(other));
        let found = find(&model, &trim);
        assert!(found.is_steady() && found.freedom == 0, "{found}");
        assert!(found.power > least.power, "{} {}", found.power, least.power);
    }
    // The state has the force that holds the joint, so a simulation stays there for a while.
    let mut simulation = Simulation::new(Arc::clone(&model), 1).expect("there is memory");
    least.start(&mut simulation).expect("it is the same model");
    simulation.step(50).expect("it steps");
    let now = simulation.states().copy(0).expect("there is one");
    for (now, start) in now.positions().iter().zip(&least.state.positions) {
        assert!((now - start).abs() < 1e-6, "{now} {start}");
    }
}

#[test]
fn a_servo_gives_way_under_its_load() {
    let servo = r#"<position name="servo" joint="tilt" kp="20" kv="0.5" ctrlrange="-1.5 1.5"/>"#;
    let model = model("damping=\"0.1\"", servo);
    let mut trim = Trim::new(&model, 1, Flight::hover());
    let servo = trim.controls.iter_mut().find(|control| control.name == "servo");
    servo.expect("it is there").value = Number::Given(0.3);
    let found = find(&model, &trim);
    assert!(found.is_steady(), "{found}");
    let angle = found.value("joint tilt").expect("it rests");
    // The thrust goes through the axis of the joint, so only the weight of the arm turns it.
    let pitch = found.value("angle of attack").expect("it is free");
    let weight = 0.3 * 9.81 * 0.02 * (angle - pitch).sin();
    assert!((20.0 * (angle - 0.3) - weight).abs() < 1e-3, "{angle} {pitch}");
    assert!((angle - 0.3).abs() > 1e-4, "{angle}");
}

#[test]
fn measures_follow_from_the_state() {
    let model = model("", "");
    let tilt = model.joint_named("tilt").expect("it is there");
    let mut trim = Trim::new(&model, 1, Flight::banked_turn(12.0, 0.5));
    trim.joints.push((tilt, JointRule::Held(Number::Given(0.1))));
    let found = find(&model, &trim);
    assert!(found.is_steady(), "{found}");
    let mut evaluator = Evaluator::new(Arc::clone(&model));
    evaluator.accelerations(&found.state).expect("it fits");
    let measure = |what| evaluator.measure(&found.state, 1, &what);
    let near = |what, right: f64| {
        let value = measure(what);
        assert!((value - right).abs() < 1e-9, "{what:?} is {value}, not {right}");
    };
    near(Measure::Airspeed, 12.0);
    near(Measure::GroundSpeed, 12.0);
    near(Measure::ClimbRate, 0.0);
    near(Measure::Sideslip, 0.0);
    near(Measure::AngleOfAttack, found.value("angle of attack").expect("it is free"));
    near(Measure::Heading, measure(Measure::Heading));
    near(Measure::Power, found.power);
    let turn = found.value("turn rate").expect("it is free");
    // To the right, so negative about the vertical axis, which the body shares out.
    assert!(turn < 0.0);
    let rates = [0, 1, 2].map(|axis| measure(Measure::Rate(axis)));
    assert!((rates.iter().map(|rate| rate * rate).sum::<f64>().sqrt() + turn).abs() < 1e-9);
    // In a turn the vehicle carries more than its weight.
    let load = measure(Measure::LoadFactor);
    assert!(load > 1.05 && load < 1.3, "{load}");
    assert!(measure(Measure::Rate(3)).is_nan());
    assert!(evaluator.measure(&found.state, 7, &Measure::Roll).is_nan());
}
