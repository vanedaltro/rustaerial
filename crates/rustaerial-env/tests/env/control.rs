//! How vehicles answer to each action level.

use std::fmt::Write;

use rustaerial_env::{EnvBatch, Registry, ResetMode, Task, TermSpec, Value};
use rustaerial_math::{Quat, Vec3};

use crate::common::{EXAMPLES, hexarotor, options, quadrotor, vehicle};
use rustaerial_model::ModelBuilder;

/// Vehicles that differ in all that matters to a controller. None has settings of its own.
fn vehicles() -> [(&'static str, ModelBuilder); 3] {
    // 6 kg, with rotors that follow a speed with a time constant, and arms that are longer to
    // the front than to the side.
    let heavy = r#"<mujoco>
      <option timestep="0.002"/>
      <custom><text name="rustaerial"><![CDATA[
        <aerial version="1">
          <default><rotor diameter="0.45" inertia="4e-4" ct="0.1" cp="0.04" command="speed">
            <motor time_constant="0.05"/></rotor></default>
          <rotor name="r1" actuator="m1" spin="cw"/>
          <rotor name="r2" actuator="m2" spin="ccw"/>
          <rotor name="r3" actuator="m3" spin="cw"/>
          <rotor name="r4" actuator="m4" spin="ccw"/>
        </aerial>]]></text></custom>
      <worldbody>
        <body name="freighter" pos="0 0 1">
          <freejoint/>
          <inertial pos="0.01 0 -0.03" mass="6" diaginertia="0.15 0.25 0.35"/>
          <site name="s1" pos=" 0.4  0.3 0.05"/>
          <site name="s2" pos="-0.4  0.3 0.05"/>
          <site name="s3" pos="-0.4 -0.3 0.05"/>
          <site name="s4" pos=" 0.4 -0.3 0.05"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="m1" site="s1" gear="0 0 1 0 0 0" ctrlrange="0 550"/>
        <motor name="m2" site="s2" gear="0 0 1 0 0 0" ctrlrange="0 550"/>
        <motor name="m3" site="s3" gear="0 0 1 0 0 0" ctrlrange="0 550"/>
        <motor name="m4" site="s4" gear="0 0 1 0 0 0" ctrlrange="0 550"/>
      </actuator>
    </mujoco>"#;
    [("quadrotor", quadrotor()), ("hexarotor", hexarotor()), ("heavy", vehicle(heavy))]
}

/// The same task for every level, with other settings.
fn task(action: TermSpec, random: Vec<TermSpec>) -> Task {
    let base = "action = 'motor'\ntime_limit = 60\nsteps_per_action = 5\nobservation = ['velocity']\n\
                integrator = 'euler'\ntimestep = 0.002";
    Task { action, random, ..Task::from_toml(base).unwrap() }
}

fn new(model: &ModelBuilder, task: &Task, envs: usize) -> EnvBatch<f64> {
    EnvBatch::new(task, model, &options(envs, 4, ResetMode::SameStep), Registry::default()).unwrap()
}

/// Where a vehicle is and how it moves.
#[derive(Clone, Debug)]
struct Moment {
    position: Vec3<f64>,
    attitude: Quat<f64>,
    velocity: Vec3<f64>,
    turn_rate: Vec3<f64>,
}

impl Moment {
    fn heading(&self) -> f64 {
        let forward = self.attitude.rotate(Vec3::new(1.0, 0.0, 0.0));
        forward.y.atan2(forward.x)
    }
}

/// All environments do this action for so long.
fn hold(batch: &mut EnvBatch<f64>, action: [f64; 4], seconds: f64) {
    let step = batch.setup().action_time;
    let calls = (0..).take_while(|call| f64::from(*call) * step < seconds - 0.5 * step);
    for _ in calls {
        for own in batch.actions_mut().chunks_mut(4) {
            own.copy_from_slice(&action);
        }
        batch.step().unwrap();
    }
    assert!(batch.episodes().iter().all(|episode| *episode == 0), "one has ended");
}

fn moments(batch: &EnvBatch<f64>) -> Vec<Moment> {
    let of = |env| {
        let copy = batch.states().copy(env).unwrap();
        let p = |at| copy.positions().get(at).unwrap();
        let v = |at| copy.velocities().get(at).unwrap();
        Moment {
            position: Vec3::new(p(0), p(1), p(2)),
            attitude: Quat::new(p(3), p(4), p(5), p(6)),
            velocity: Vec3::new(v(0), v(1), v(2)),
            turn_rate: Vec3::new(v(3), v(4), v(5)),
        }
    };
    (0..batch.envs()).map(of).collect()
}

#[track_caller]
fn near(name: &str, found: f64, expected: f64, most: f64) {
    assert!((found - expected).abs() <= most, "{name}: {found}, not {expected}");
}

/// Far above the ground.
fn high() -> TermSpec {
    let place = Value::from([0.0, 0.0, 30.0, 0.0]);
    TermSpec::new("start_place").with("places", Value::List(vec![place]))
}

/// Everything that a controller does not know, by as much as real drones differ.
fn differences() -> Vec<TermSpec> {
    vec![
        high(),
        TermSpec::new("mass").with("factor", [0.8, 1.2]),
        TermSpec::new("inertia").with("factor", [0.8, 1.2]),
        TermSpec::new("center_of_mass").with("offset", [-0.003, 0.003]),
        TermSpec::new("motor").with("thrust", [0.9, 1.1]).with("torque", [0.9, 1.1]),
        TermSpec::new("air"),
    ]
}

/// The requirement of the change: within 5 % after 0.2 s, and it stays there, for every command
/// that the default settings allow. Nobody has tuned anything for the three vehicles.
#[test]
fn turn_rates_are_reached_in_a_fifth_of_a_second() {
    for (name, model) in vehicles() {
        for index in [1, 2] {
            for part in [0.1, 0.3, 0.5, 0.7, 0.85, 1.0, -0.3, -1.0] {
                let mut batch = new(&model, &task(TermSpec::new("rates"), vec![high()]), 1);
                let mut action = [0.0; 4];
                action[index] = part;
                let wanted = 10.0 * part;
                let name = format!("{name}, axis {index}, {wanted} rad/s");
                let mut peak = 0.0_f64;
                for call in 0..40 {
                    hold(&mut batch, action, 0.01);
                    let rate = moments(&batch)[0].turn_rate.to_array();
                    peak = peak.max(rate[index - 1] / wanted);
                    if call >= 19 {
                        near(&name, rate[index - 1], wanted, 0.05 * wanted.abs());
                        // An unwanted turn is small beside the wanted one.
                        near(&name, rate[2 - index], 0.0, 0.02 * wanted.abs());
                        near(&name, rate[2], 0.0, 0.02 * wanted.abs());
                    }
                }
                assert!(peak < 1.05, "{name}: {peak}");
            }
        }
    }
}

/// The rotors have little torque about z, so this takes longer, and is limited by them. But while
/// they carry the vehicle, none turns it further than it was told, however large the command is.
#[test]
fn the_heading_rate_never_overshoots() {
    for (name, model) in vehicles() {
        for (level, most) in [("rates", 3.0), ("attitude", 2.0), ("velocity", 2.0)] {
            for part in [0.3, 0.6, 1.0, -1.0] {
                let random = vec![high()];
                let mut batch = new(&model, &task(TermSpec::new(level), random), 1);
                let name = format!("{name}, {level}, {part}");
                let mut peak = 0.0_f64;
                for _ in 0..150 {
                    hold(&mut batch, [0.0, 0.0, 0.0, part], 0.01);
                    peak = peak.max(moments(&batch)[0].turn_rate.z / (most * part));
                }
                assert!(peak < 1.02, "{name}: {peak}");
                near(&name, moments(&batch)[0].turn_rate.z, most * part, 0.05 * most * part.abs());
            }
        }
        let mut batch = new(&model, &task(TermSpec::new("rates"), vec![]), 1);
        hold(&mut batch, [0.0, 0.0, 0.0, 0.3], 0.5);
        near(name, moments(&batch)[0].turn_rate.z, 0.9, 0.045);
    }
}

/// What roll, pitch and thrust need of the rotors changes all the time in flight, and the heading
/// must not feel it. A policy cannot learn to fly well if it does.
#[test]
fn the_heading_stays_while_the_vehicle_moves() {
    // The rotors of the last one follow slowly.
    for ((name, model), most) in vehicles().into_iter().zip([0.035, 0.035, 0.07]) {
        let mut batch = new(&model, &task(TermSpec::new("rates"), differences()), 32);
        for call in 0..200 {
            let (sin, cos) = (0.05 * f64::from(call)).sin_cos();
            hold(&mut batch, [0.1 * sin, 0.2 * sin, 0.2 * cos, 0.0], 0.01);
            if call >= 50 {
                for moment in moments(&batch) {
                    near(name, moment.turn_rate.z, 0.0, most);
                }
            }
        }
    }
}

/// With so large differences it takes longer until all are near: measured are 12 % after 0.2 s
/// for the largest command, and up to 0.8 rad/s about the other axis for a moment.
#[test]
fn turn_rates_are_reached_by_vehicles_that_differ_from_the_model() {
    for (name, model) in vehicles() {
        for (index, part) in [(1, 0.3), (1, -1.0), (2, 0.6), (2, 1.0)] {
            let random = differences();
            let mut batch = new(&model, &task(TermSpec::new("rates"), random), 64);
            // First it learns what is different.
            hold(&mut batch, [0.0; 4], 0.5);
            let mut action = [0.0; 4];
            action[index] = part;
            let wanted = 10.0 * part;
            // Smaller commands disturb the other axis less.
            let small = if part < 0.5 && part > 0.0 { 0.033 } else { 0.1 };
            for (seconds, most, other) in [(0.2, 0.13, small), (0.1, 0.1, 0.04), (0.2, 0.05, 0.03)]
            {
                hold(&mut batch, action, seconds);
                for moment in moments(&batch) {
                    let rate = moment.turn_rate.to_array();
                    near(name, rate[index - 1], wanted, most * wanted.abs());
                    near(name, rate[2 - index], 0.0, other * wanted.abs());
                }
            }
        }
    }
}

#[test]
fn thrust_is_in_weights() {
    for (name, model) in vehicles() {
        let action = TermSpec::new("rates").with("most_thrust", 2.0);
        for (thrust, acceleration) in [(0.0, 0.0), (0.5, 0.5), (-0.5, -0.5)] {
            let mut batch = new(&model, &task(action.clone(), vec![]), 1);
            // Until the rotors have the right speed.
            hold(&mut batch, [thrust, 0.0, 0.0, 0.0], 0.3);
            let before = moments(&batch)[0].velocity.z;
            hold(&mut batch, [thrust, 0.0, 0.0, 0.0], 0.05);
            let change = (moments(&batch)[0].velocity.z - before) / 0.05;
            // The air and the speed of the vehicle take a few percent.
            near(name, change / 9.81, acceleration, 0.08);
        }
    }
}

#[test]
fn attitudes_are_reached_and_held() {
    for (name, model) in vehicles() {
        let mut batch = new(&model, &task(TermSpec::new("attitude"), vec![]), 1);
        hold(&mut batch, [0.0, 0.5, 0.0, 0.0], 1.0);
        let up = moments(&batch)[0].attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
        // Half of 0.6 rad to the right, which is where -y is.
        near(name, -up.y.atan2(up.z), 0.3, 0.015);
        near(name, up.x, 0.0, 0.01);
        hold(&mut batch, [0.0, 0.0, -0.5, 0.25], 1.0);
        let moment = moments(&batch)[0].clone();
        let up = moment.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
        near(name, up.z.acos(), 0.3, 0.02);
        near(name, moment.turn_rate.norm(), 0.5, 0.05);
        // Forwards down is positive, so this is to the back, wherever that is now.
        let back = up.y.atan2(up.x) - moment.heading();
        near(name, back.cos(), -1.0, 0.01);
    }
}

/// Here also wind has to be found out.
#[test]
fn velocities_are_reached_whatever_is_different() {
    for (name, model) in vehicles() {
        let mut random = differences();
        random.push(TermSpec::new("wind").with("speed", [0.0, 3.0]));
        let mut batch = new(&model, &task(TermSpec::new("velocity"), random), 32);
        hold(&mut batch, [0.5, -0.25, 0.25, 0.0], 8.0);
        for moment in moments(&batch) {
            let expected = Vec3::new(1.5, -0.75, 0.5);
            near(name, (moment.velocity - expected).norm(), 0.0, 0.05);
        }
    }
}

#[test]
fn positions_are_reached_whatever_is_different() {
    for (name, model) in vehicles() {
        let mut random = differences();
        random.push(TermSpec::new("wind").with("speed", [0.0, 3.0]));
        let mut batch = new(
            &model,
            &task(TermSpec::new("position").with("center", [0.0, 0.0, 30.0]), random),
            32,
        );
        hold(&mut batch, [0.5, -0.25, 0.5, -0.75], 14.0);
        for moment in moments(&batch) {
            let expected = Vec3::new(1.0, -0.5, 30.5);
            near(name, (moment.position - expected).norm(), 0.0, 0.05);
            near(name, moment.heading(), -0.75 * std::f64::consts::PI, 0.02);
        }
    }
}

/// From upside down it takes the way over the side, and does not crash into itself.
#[test]
fn a_vehicle_gets_up_from_any_attitude() {
    for (name, model) in vehicles() {
        let random =
            vec![high(), TermSpec::new("start_attitude").with("tilt", [0.0, std::f64::consts::PI])];
        let mut batch = new(&model, &task(TermSpec::new("velocity"), random), 32);
        hold(&mut batch, [0.0; 4], 0.0);
        let up = |moment: &Moment| moment.attitude.rotate(Vec3::new(0.0, 0.0, 1.0)).z;
        assert!(moments(&batch).iter().any(|moment| up(moment) < -0.9));
        hold(&mut batch, [0.0; 4], if name == "heavy" { 3.0 } else { 1.5 });
        for moment in moments(&batch) {
            assert!(up(&moment) > 0.95, "{name}: {moment:?}");
        }
    }
}

/// The controllers work once in five engine steps here, and the rotors keep their commands
/// in between.
#[test]
fn controllers_have_their_own_rate() {
    let action = TermSpec::new("rates").with("controller_rate", 100.0);
    let task = Task { steps_per_action: 1, ..task(action, vec![]) };
    let mut batch = new(&quadrotor(), &task, 1);
    let mut last: Option<Vec<f64>> = None;
    for call in 0..50 {
        batch.actions_mut().copy_from_slice(&[0.1, 0.5, 0.0, 0.0]);
        batch.step().unwrap();
        let copy = batch.states().copy(0).unwrap();
        let controls: Vec<f64> = copy.controls().iter().collect();
        if let Some(last) = last {
            assert_eq!(last != controls, call % 5 == 0, "{call}");
        }
        last = Some(controls);
    }
}

/// What the gains follow from can be replaced.
#[test]
fn gains_can_be_set() {
    let action = TermSpec::new("attitude").with("rate_gain", 11.0).with("most_tilt", 0.3);
    let batch = new(&quadrotor(), &task(action, vec![]), 1);
    let settings = &batch.task().action.settings;
    assert_eq!(settings["rate_gain"], 11.0.into());
    assert_eq!(settings["attitude_gain"], 2.75.into());
    assert_eq!(settings["most_tilt"], 0.3.into());
}

/// Tilted rotors can turn a vehicle against the torque of the air, and so against themselves while
/// they gain speed. The loop about z is slower then, and a gain that would let it swing is refused.
#[test]
fn rotors_that_are_tilted_against_the_air_are_flown() {
    let mut text = std::fs::read_to_string(format!("{EXAMPLES}/quadrotor.xml")).unwrap();
    for (x, y, tilt) in [
        (" 0.15", " 0.15", "0.1 -0.1"),
        ("-0.15", " 0.15", "-0.1 -0.1"),
        ("-0.15", "-0.15", "-0.1 0.1"),
        (" 0.15", "-0.15", "0.1 0.1"),
    ] {
        let place = format!("pos=\"{x} {y} 0.02\"");
        assert!(text.contains(&place));
        text = text.replace(&place, &format!("{place} zaxis=\"{tilt} 1\""));
    }
    let model = vehicle(&text);
    let yaw = |gain: Option<f64>| {
        let action = TermSpec::new("rates");
        let action = if let Some(gain) = gain { action.with("yaw_gain", gain) } else { action };
        task(action, vec![high()])
    };
    let mut batch = new(&model, &yaw(None), 1);
    // A third of 3 rad/s, the most.
    hold(&mut batch, [0.0, 0.0, 0.0, 1.0 / 3.0], 4.0);
    near("yaw rate", moments(&batch)[0].turn_rate.z, 1.0, 0.04);
    let options = options(1, 1, ResetMode::SameStep);
    let result = EnvBatch::<f64>::new(&yaw(Some(30.0)), &model, &options, Registry::default());
    let message = result.expect_err("it is accepted").to_string();
    assert!(message.contains("'yaw_gain' can be"), "{message}");
}

/// A vehicle that no controller can fly is refused with the reason.
#[test]
fn impossible_vehicles_are_explained() {
    let refused = |text: &str| {
        let options = options(1, 1, ResetMode::SameStep);
        let task = task(TermSpec::new("rates"), vec![]);
        let result = EnvBatch::<f64>::new(&task, &vehicle(text), &options, Registry::default());
        result.expect_err("it is accepted").to_string()
    };
    let with = |mass: f64, sites: &[[f64; 2]], range: &str| {
        let (mut places, mut motors) = (String::new(), String::new());
        for (index, [x, y]) in sites.iter().enumerate() {
            write!(places, "<site name='s{index}' pos='{x} {y} 0'/>").unwrap();
            let turn = if index % 2 == 0 { 0.02 } else { -0.02 };
            write!(motors, "<motor site='s{index}' gear='0 0 1 0 0 {turn}' {range}/>").unwrap();
        }
        format!(
            "<mujoco><worldbody><body name='it'><freejoint/>\
             <inertial pos='0 0 0' mass='{mass}' diaginertia='0.01 0.01 0.02'/>{places}\
             </body></worldbody><actuator>{motors}</actuator></mujoco>"
        )
    };
    let four = [[0.1, 0.1], [-0.1, 0.1], [-0.1, -0.1], [0.1, -0.1]];
    let range = "ctrlrange='0 5'";
    for (text, part) in [
        (with(3.0, &four, range), "its rotors lift 20.0000 N, but it weighs 29.4300 N"),
        (with(1.0, &four[..3], range), "cannot turn it about every axis"),
        (with(1.0, &[], range), "cannot turn it about every axis"),
        (with(1.0, &four, ""), "has no limits"),
    ] {
        let message = refused(&text);
        assert!(message.contains(part) && message.contains("vehicle 'it'"), "{message}");
    }
    // Plain MuJoCo motors at sites are enough otherwise.
    let task = task(TermSpec::new("rates"), vec![]);
    let mut batch = new(&vehicle(&with(1.0, &four, range)), &task, 1);
    hold(&mut batch, [0.0, 0.3, 0.0, 0.0], 0.2);
    near("motors", moments(&batch)[0].turn_rate.x, 3.0, 0.15);
}

/// A controller that the model itself has changes nothing: the policy flies, and the gains are
/// the same.
#[test]
fn a_policy_takes_the_place_of_the_controller_of_the_model() {
    let text = std::fs::read_to_string(format!("{EXAMPLES}/quadrotor.xml")).unwrap();
    let controller = "<controller name='own' body='chassis' level='position'/></aerial>";
    let text = text.replace("</aerial>", controller);
    for level in ["motor", "rates", "velocity"] {
        let fly = |model: &ModelBuilder| {
            let mut batch = new(model, &task(TermSpec::new(level), differences()), 9);
            hold(&mut batch, [0.2, -0.1, 0.3, 0.1], 1.0);
            (batch.task().clone(), format!("{:?}", moments(&batch)))
        };
        assert_eq!(fly(&vehicle(&text)), fly(&quadrotor()), "{level}");
    }
}
