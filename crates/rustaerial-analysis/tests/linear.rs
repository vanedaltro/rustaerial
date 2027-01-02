//! Linear models beside what can be written down for them.

use std::f64::consts::TAU;
use std::sync::Arc;

use rustaerial_analysis::linear::{
    Coordinate, LinearModel, Linearization, Linearizer, Output, StateOf,
};
use rustaerial_analysis::{Control, Evaluator, Flight, Measure, Number, Trim, Trimmer};
use rustaerial_format::Loader;
use rustaerial_model::{Model, State};
use rustaerial_sim::Simulation;

fn load(text: &str) -> Arc<Model<f64>> {
    Arc::new(Loader::new().load_text(text, "test.xml").expect("it loads").model)
}

/// The number of a state, input or output.
fn place(signals: &[rustaerial_analysis::linear::Signal], name: &str) -> usize {
    signals.iter().position(|signal| signal.name == name).unwrap_or_else(|| {
        let names: Vec<_> = signals.iter().map(|signal| &signal.name).collect();
        panic!("no '{name}' in {names:?}")
    })
}

/// What a state does to the change of another one.
fn a(linear: &LinearModel, to: &str, from: &str) -> f64 {
    linear.a[(place(&linear.states, to), place(&linear.states, from))]
}

fn b(linear: &LinearModel, to: &str, from: &str) -> f64 {
    linear.b[(place(&linear.states, to), place(&linear.inputs, from))]
}

#[track_caller]
fn assert_near(value: f64, right: f64) {
    let most = 1e-8 * (1.0 + right.abs());
    assert!((value - right).abs() < most, "{value} is not {right}");
}

/// Checks the steps that were chosen. None of these models has a corner.
fn assert_good(linear: &LinearModel, most: f64) {
    for check in &linear.checks {
        assert!(check.error < most, "{check:?}");
        assert!(check.corner < 0.05, "{check:?}");
    }
}

#[test]
fn a_pendulum_swings_as_its_formula_says() {
    let model = load(
        r#"<mujoco><option timestep="0.001" integrator="RK4"/><worldbody>
          <body pos="0 0 2"><joint name="pin" axis="0 1 0" damping="0.05"/>
            <inertial pos="0 0 -0.4" mass="0.7" diaginertia="0.01 0.01 0.002"/></body>
        </worldbody></mujoco>"#,
    );
    let inertia = 0.01 + 0.7 * 0.4 * 0.4;
    let weight = 0.7 * 9.81 * 0.4;
    for angle in [0.0, 0.5, 3.0] {
        let mut state = State::new(&*model);
        state.positions[0] = angle;
        // What holds it there.
        state.joint_forces[0] = weight * angle.sin();
        let asked = Linearization::new(&model);
        let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
        let linear = linearizer.at(&state).expect("it is finite");
        assert_good(&linear, 1e-7);
        assert_eq!(linear.states[0].name, "joint pin");
        assert_eq!([&linear.states[0].unit, &linear.states[1].unit], ["rad", "rad/s"]);
        assert!(linear.drift.iter().all(|rate| rate.abs() < 1e-12));
        let (stiffness, damping) = (weight * angle.cos() / inertia, 0.05 / inertia);
        for (place, right) in [0.0, 1.0, -stiffness, -damping].into_iter().enumerate() {
            assert_near(linear.a.values()[place], right);
        }
        let modes = linear.modes().expect("it has some");
        if angle < 1.0 {
            // It swings to both sides.
            assert_eq!(modes.len(), 1);
            assert_near(modes[0].frequency, stiffness.sqrt());
            assert_near(modes[0].damping, damping / (2.0 * stiffness.sqrt()));
        } else {
            // It falls over, or goes up and stops there.
            let root = (damping * damping / 4.0 - stiffness).sqrt();
            assert_near(modes[0].growth, root - damping / 2.0);
            assert_near(modes[1].growth, -root - damping / 2.0);
        }
    }
}

#[test]
fn a_pendulum_on_a_ball_joint_swings_to_all_sides() {
    let model = load(
        r#"<mujoco><option timestep="0.001" integrator="RK4"/><worldbody>
          <body pos="0 0 2"><joint name="ball" type="ball"/>
            <inertial pos="0 0 -0.4" mass="0.7" diaginertia="0.01 0.01 0.02"/></body>
        </worldbody></mujoco>"#,
    );
    let (inertia, weight) = (0.01 + 0.7 * 0.4 * 0.4, 0.7 * 9.81 * 0.4);
    for spin in [0.0, 3.0] {
        let mut state = State::new(&*model);
        state.velocities[2] = spin;
        let asked = Linearization::new(&model);
        let linear = Linearizer::new(Arc::clone(&model), &asked).expect("it fits").at(&state);
        let linear = linear.expect("it is finite");
        assert_good(&linear, 1e-6);
        // A hanging top: in the world it goes round with the two rates of this equation, and in
        // the axes of its body the spin is taken off. The turn about its axis stays.
        let half = 0.02 * spin / (2.0 * inertia);
        let root = (half * half + weight / inertia).sqrt();
        let mut right = [half + root - spin, root - half + spin, 0.0, 0.0];
        right.sort_by(f64::total_cmp);
        let modes = linear.modes().expect("it has some");
        let mut swings: Vec<_> = modes.iter().map(|mode| mode.swing.abs()).collect();
        swings.sort_by(f64::total_cmp);
        assert!(modes.iter().all(|mode| mode.growth.abs() < 1e-6), "{modes:?}");
        assert_eq!(swings.len(), right.len(), "{modes:?}");
        for (swing, right) in swings.iter().zip(right) {
            assert!((swing - right).abs() < 1e-5 * (1.0 + right), "{spin}: {swings:?} {right}");
        }
    }
}

#[test]
fn a_mass_on_a_spring_goes_from_step_to_step() {
    let model = load(
        r#"<mujoco><option timestep="0.01" integrator="RK4"/><worldbody>
          <body><joint name="rail" type="slide" axis="1 0 0" stiffness="20" damping="0.3"/>
            <inertial pos="0 0 0" mass="0.5" diaginertia="0.1 0.1 0.1"/></body>
        </worldbody><actuator><motor name="push" joint="rail" gear="2"/></actuator></mujoco>"#,
    );
    let mut asked = Linearization::new(&model);
    asked.inputs[0].unit = "N".into();
    // In centimetres, and with a name of its own.
    asked.states[0] = asked.states[0].clone().named("way").in_unit("cm", 100.0);
    asked.show_states();
    let state = State::new(&*model);
    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    let linear = linearizer.at(&state).expect("it is finite");
    assert_good(&linear, 1e-7);
    let (stiffness, damping) = (20.0 / 0.5, 0.3 / 0.5);
    for (place, right) in [0.0, 100.0, -stiffness / 100.0, -damping].into_iter().enumerate() {
        assert_near(linear.a.values()[place], right);
    }
    assert_near(linear.b.values()[0], 0.0);
    assert_near(linear.b.values()[1], 2.0 / 0.5);
    assert_eq!([linear.outputs[0].unit.as_str(), linear.inputs[0].unit.as_str()], ["cm", "N"]);

    // The formula of a damped oscillation, for a free motion and for a force that stays.
    let step = 0.35_f64;
    let sampled = linear.sampled(step).expect("the step is possible");
    let half = damping / 2.0;
    let swing = (stiffness - half * half).sqrt();
    let (decay, sin, cos) = ((-half * step).exp(), (swing * step).sin(), (swing * step).cos());
    let kept = decay * (cos + half / swing * sin);
    assert_near(sampled.a[(0, 0)], kept);
    assert_near(sampled.a[(0, 1)], 100.0 * decay * sin / swing);
    assert_near(sampled.a[(1, 0)], -stiffness * decay * sin / swing / 100.0);
    assert_near(sampled.a[(1, 1)], decay * (cos - half / swing * sin));
    assert_near(sampled.b[(0, 0)], 100.0 * 4.0 / stiffness * (1.0 - kept));
    assert_near(sampled.b[(1, 0)], 4.0 * decay * sin / swing);
    let [one, other] = [&linear, &sampled].map(|linear| linear.modes().expect("it has one")[0]);
    assert_near(one.frequency, other.frequency);
    assert_near(one.damping, other.damping);

    // A step of Runge and Kutta is the series of the exponential up to the fourth power.
    let over = linearizer.over_steps(&state, 1).expect("it steps");
    assert_eq!(over.timestep, Some(0.01));
    let own = [[0.0, 1.0], [-stiffness, -damping]];
    let mut sum = [[1.0, 0.0], [0.0, 1.0]];
    for power in [4.0, 3.0, 2.0, 1.0] {
        let product = |row: usize, column: usize| {
            (0..2).map(|at| own[row][at] * sum[at][column]).sum::<f64>() * 0.01 / power
        };
        let next = [[product(0, 0), product(0, 1)], [product(1, 0), product(1, 1)]];
        sum = [[1.0 + next[0][0], next[0][1]], [next[1][0], 1.0 + next[1][1]]];
    }
    assert_near(over.a[(0, 0)], sum[0][0]);
    assert_near(over.a[(0, 1)], sum[0][1] * 100.0);
    assert_near(over.a[(1, 0)], sum[1][0] / 100.0);
    assert_near(over.a[(1, 1)], sum[1][1]);
}

/// A drone with four rotors that follow their commands with a lag, and with arms of 0.2 m ahead
/// and 0.25 m to the side.
fn drone() -> Arc<Model<f64>> {
    let rotor = |name: &str, x: f64, y: f64, spin: &str| {
        (
            format!(r#"<site name="{name}" pos="{x} {y} 0.03"/>"#),
            format!(r#"<rotor name="{name}" actuator="{name}" spin="{spin}"/>"#),
            format!(r#"<motor name="{name}" site="{name}" gear="0 0 1" ctrlrange="0 12"/>"#),
        )
    };
    let all = [
        rotor("fl", 0.2, 0.25, "cw"),
        rotor("fr", 0.2, -0.25, "ccw"),
        rotor("rl", -0.2, 0.25, "ccw"),
        rotor("rr", -0.2, -0.25, "cw"),
    ];
    let join = |part: fn(&(String, String, String)) -> &str| {
        all.iter().map(part).collect::<Vec<_>>().join("\n")
    };
    load(&format!(
        r#"<mujoco><option timestep="0.002" integrator="RK4" density="1.2"/>
  <custom><text name="rustaerial"><![CDATA[<aerial version="1">
    <default><rotor diameter="0.3" inertia="5e-5" ct="0.11" cp="0.045"><motor time_constant="0.05"/></rotor></default>
    {}
    <drag body="hull" area="0.02 0.05 0.05" cd="1"/>
  </aerial>]]></text></custom>
  <worldbody><body name="hull" pos="0 0 20">
    <freejoint/>
    <inertial pos="0 0 0" mass="1.5" diaginertia="0.02 0.025 0.03"/>
    {}
  </body></worldbody>
  <actuator>{}</actuator></mujoco>"#,
        join(|rotor| &rotor.1),
        join(|rotor| &rotor.0),
        join(|rotor| &rotor.2)
    ))
}

#[test]
fn a_hovering_drone_has_the_matrices_of_its_formulas() {
    let model = drone();
    let trim = Trim::new(&model, 1, Flight::hover());
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("it can be asked");
    let found = trimmer.find(&State::new(&*model)).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    let asked = Linearization::new(&model);
    assert_eq!(asked.states.len(), 16);
    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    let linear = linearizer.at(&found.state).expect("it is finite");
    // Drag has the square of the speed, with the sign of its direction. So at rest its slope falls
    // with the step itself, 0.02 / m here, and not with its square.
    assert_good(&linear, 2e-5);
    assert!(linear.drift.iter().all(|rate| rate.abs() < 1e-7), "{:?}", linear.drift);

    // thrust = thrust_size speed^2, and the torque of the air in the same way.
    let density = model.options().air_density;
    let thrust_size = 0.11 * density * 0.3_f64.powi(4) / TAU.powi(2);
    let torque_size = 0.045 * density * 0.3_f64.powi(5) / TAU.powi(3);
    let (mass, gravity, lag, inertia) = (1.5, 9.81, 0.05, 5e-5);
    let speed = (mass * gravity / 4.0 / thrust_size).sqrt();
    let (push, drag) = (2.0 * thrust_size * speed, 2.0 * torque_size * speed);
    for (name, x, y, spin) in [
        ("fl", 0.2, 0.25, -1.0),
        ("fr", 0.2, -0.25, 1.0),
        ("rl", -0.2, 0.25, 1.0),
        ("rr", -0.2, -0.25, -1.0),
    ] {
        let rotor = format!("speed of rotor {name}");
        let per_command = 1.0 / (push * lag);
        assert_near(linear.states[place(&linear.states, &rotor)].value, speed);
        assert_near(a(&linear, "speed up", &rotor), push / mass);
        assert_near(a(&linear, "roll rate", &rotor), y * push / 0.02);
        // Positive upwards.
        assert_near(a(&linear, "pitch rate", &rotor), x * push / 0.025);
        // While a rotor speeds up, it also turns the body by its inertia.
        assert_near(a(&linear, "yaw rate", &rotor), -spin * (drag - inertia / lag) / 0.03);
        // The rates of rotors come from a short step, whose square leaves some 1e-8 of them.
        let yaw = -spin * inertia * per_command / 0.03;
        assert!((b(&linear, "yaw rate", name) / yaw - 1.0).abs() < 1e-6);
        assert!((a(&linear, &rotor, &rotor) * lag + 1.0).abs() < 1e-6);
        assert!((b(&linear, &rotor, name) / per_command - 1.0).abs() < 1e-6);
        assert_near(b(&linear, "speed up", name), 0.0);
    }
    assert_near(a(&linear, "speed forward", "tilt up"), -gravity);
    assert_near(a(&linear, "speed to the left", "tilt to the right"), -gravity);
    assert_near(a(&linear, "way ahead", "speed forward"), 1.0);
    assert_near(a(&linear, "height", "speed up"), 1.0);
    assert_near(a(&linear, "tilt up", "pitch rate"), 1.0);
    assert_near(a(&linear, "turn to the left", "yaw rate"), 1.0);
    // Everything else is exactly zero, so that the chains of integrators can be seen.
    let used = linear.a.values().iter().filter(|value| **value != 0.0).count();
    assert_eq!(used, 6 + 2 + 4 * 5);
    let modes = linear.modes().expect("it has some");
    assert_eq!(modes.iter().filter(|mode| mode.frequency == 0.0).count(), 12);
    for mode in &modes[12..] {
        assert!((mode.growth * lag + 1.0).abs() < 1e-6 && mode.damping == 1.0, "{mode:?}");
    }

    // What the simulation does in half a second is what the matrices say.
    let over = linearizer.over_steps(&found.state, 250).expect("it steps");
    let sampled = linear.sampled(0.5).expect("the step is possible");
    for (over, sampled) in [(&over.a, &sampled.a), (&over.b, &sampled.b)] {
        for (over, sampled) in over.values().iter().zip(sampled.values()) {
            // Rotors take the mean of each step, which shifts their thrust by half of one.
            assert!((over - sampled).abs() < 0.01 * (1.0 + sampled.abs()), "{over} {sampled}");
        }
    }
}

/// The rotor of a speed controller is at its speed after one step, and pushes the body around by
/// its inertia meanwhile.
#[test]
fn speeding_up_a_controlled_motor_turns_the_body() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/quadrotor.xml"
    ));
    let model = load(&text.expect("it is there"));
    for speed in [0.0, 8.0] {
        let trim = Trim::new(&model, 1, Flight::level(speed));
        let mut start = State::new(&*model);
        start.positions[2] = 50.0;
        let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("it can be asked");
        let found = trimmer.find(&start).expect("the start is right");
        assert!(found.is_steady(), "{found}");
        let asked = Linearization::new(&model);
        assert_eq!(asked.states.len(), 16);
        let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
        let linear = linearizer.at(&found.state).expect("it is finite");
        let input = place(&linear.inputs, "m1");
        for steps in [5_u32, 50, 200] {
            let fly = |change: f64| {
                let mut simulation = Simulation::new(Arc::clone(&model), 1).expect("it fits");
                let mut state = found.state.clone();
                state.controls[input] += change;
                simulation.states_mut().store(0, &state).expect("it fits");
                simulation.step(steps as usize).expect("it steps");
                simulation.states().load(0, &mut state).expect("it is there");
                state.velocities[5]
            };
            let flown = (fly(1e-3) - fly(-1e-3)) / 2e-3;
            let time = f64::from(steps) * model.options().timestep;
            let sampled = linear.sampled(time).expect("it is possible");
            let over = linearizer.over_steps(&found.state, steps as usize).expect("it steps");
            // The speed of the controllers is the only thing that is a little different.
            for model in [&sampled, &over] {
                let yaw = b(model, "yaw rate", "m1");
                assert!((yaw / flown - 1.0).abs() < 1e-3, "{speed} {steps}: {yaw} {flown}");
            }
        }
    }
}

#[test]
fn power_grows_with_the_speed_of_a_rotor_as_its_formula_says() {
    let model = drone();
    let trim = Trim::new(&model, 1, Flight::hover());
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("it can be asked");
    let found = trimmer.find(&State::new(&*model)).expect("the start is right");
    let mut asked = Linearization::new(&model);
    asked.outputs = vec![Output::new("power", "W", 1, Measure::Power)];
    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    let linear = linearizer.at(&found.state).expect("it is finite");
    // It is the torque of the air times the speed, so it has the third power of the speed. What
    // speeds the rotor up is no power that the flight takes.
    for name in ["fl", "fr", "rl", "rr"] {
        let rotor = place(&linear.states, &format!("speed of rotor {name}"));
        let right = 3.0 * found.power / 4.0 / linear.states[rotor].value;
        let slope = linear.c[(0, rotor)];
        assert!((slope / right - 1.0).abs() < 1e-5, "{slope} {right}");
        assert!(linear.d[(0, place(&linear.inputs, name))].abs() < 1e-9);
    }
}

#[test]
fn a_steady_turn_has_a_model_that_stays() {
    let model = drone();
    let trim = Trim::new(&model, 1, Flight::banked_turn(9.0, 0.5));
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("it can be asked");
    let found = trimmer.find(&State::new(&*model)).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    let asked = Linearization::new(&model);
    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    let linear = linearizer.at(&found.state).expect("it is finite");
    assert!(linear.drift.iter().all(|rate| rate.abs() < 1e-7), "{:?}", linear.drift);
    // Later in the turn, the vehicle has another heading and place, and the same matrices.
    let mut later = State::new(&*model);
    let mut simulation = rustaerial_sim::Simulation::new(Arc::clone(&model), 1).expect("memory");
    found.start(&mut simulation).expect("it is the same model");
    simulation.step(500).expect("it steps");
    simulation.states().load(0, &mut later).expect("there is one");
    let other = linearizer.at(&later).expect("it is finite");
    for (one, other) in linear.a.values().iter().zip(other.a.values()) {
        assert!((one - other).abs() < 1e-5 * (1.0 + one.abs()), "{one} {other}");
    }
    // And the simulation does in many steps what they say, also about place and heading.
    let over = linearizer.over_steps(&found.state, 300).expect("it steps");
    let sampled = linear.sampled(0.6).expect("the step is possible");
    for (place, (over, sampled)) in over.a.values().iter().zip(sampled.a.values()).enumerate() {
        let names = (&linear.states[place / 16].name, &linear.states[place % 16].name);
        let most = 0.01 * (1.0 + sampled.abs());
        assert!((over - sampled).abs() < most, "{names:?}: {over} {sampled}");
    }
}

#[test]
fn outputs_are_measures() {
    let model = drone();
    let trim = Trim::new(&model, 1, Flight::level(10.0));
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("it can be asked");
    let found = trimmer.find(&State::new(&*model)).expect("the start is right");
    let mut asked = Linearization::new(&model);
    asked
        .take_states(&["speed forward", "speed up", "tilt up", "pitch rate"])
        .expect("they are there");
    assert!(asked.take_states(&["tilt"]).is_err());
    asked.outputs = vec![
        Output {
            factor: 1.0_f64.to_degrees(),
            ..Output::new("alpha", "deg", 1, Measure::AngleOfAttack)
        },
        Output::new("airspeed", "m/s", 1, Measure::Airspeed),
        Output::new("pitch", "rad", 1, Measure::Pitch),
        Output::new("load", "", 1, Measure::LoadFactor),
    ];
    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    let linear = linearizer.at(&found.state).expect("it is finite");
    assert_eq!([linear.a.rows(), linear.c.rows(), linear.c.columns()], [4, 4, 4]);
    let (forward, up) = (linear.states[0].value, linear.states[1].value);
    let attack = (-up).atan2(forward);
    assert_near(linear.outputs[0].value, attack.to_degrees());
    // The angle of attack is that of the velocity in the axes of the body.
    assert_near(linear.c[(0, 0)], (up / 100.0).to_degrees());
    assert_near(linear.c[(0, 1)], (-forward / 100.0).to_degrees());
    assert_near(linear.c[(1, 0)], forward / 10.0);
    assert_near(linear.c[(1, 1)], up / 10.0);
    assert_near(linear.c[(2, 2)], 1.0);
    assert_near(linear.outputs[3].value, attack.cos());
    // Rotors are no states here, so their thrust follows the command at once.
    let input = place(&linear.inputs, "fl");
    assert_near(linear.b[(1, input)], 1.0 / 1.5);
    assert_near(linear.d[(3, input)], 1.0 / 1.5 / 9.81);
}

#[test]
fn a_corner_is_noted() {
    // The motor pushes with its command, but not backwards.
    let model = load(
        r#"<mujoco><worldbody><body><joint type="slide"/>
            <inertial pos="0 0 0" mass="2" diaginertia="0.1 0.1 0.1"/></body></worldbody>
        <actuator><motor joint="" ctrlrange="0 1"/></actuator></mujoco>"#
            .replace("joint type", "joint name=\"rail\" type")
            .replace("joint=\"\"", "joint=\"rail\"")
            .as_str(),
    );
    let asked = Linearization::new(&model);
    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    let mut state = State::new(&*model);
    let linear = linearizer.at(&state).expect("it is finite");
    assert_near(linear.b[(1, 0)], 0.25);
    assert_near(linear.checks[2].corner, 2.0);
    state.controls[0] = 0.5;
    let linear = linearizer.at(&state).expect("it is finite");
    assert_near(linear.b[(1, 0)], 0.5);
    assert!(linear.checks[2].corner < 1e-9);
}

#[test]
fn what_cannot_be_asked_says_why() {
    let model = drone();
    let state = State::new(&*model);
    let says = |asked: &Linearization, part: &str| {
        let error = Linearizer::new(Arc::clone(&model), asked).expect_err("it is wrong");
        assert!(error.to_string().contains(part), "{error}");
    };
    let asked = Linearization::new(&model);
    let mut wrong = asked.clone();
    wrong.states.push(Coordinate::new("what", "", StateOf::Rotor(4)));
    says(&wrong, "'what' belongs to another model");
    let mut wrong = asked.clone();
    wrong.states.push(asked.states[3].clone());
    says(&wrong, "'tilt to the right' is in the list twice");
    let mut wrong = asked.clone();
    wrong.states[0].factor = 0.0;
    says(&wrong, "'way ahead' has to be finite");
    let mut wrong = asked.clone();
    wrong.outputs.push(Output::new("roll", "rad", 9, Measure::Roll));
    says(&wrong, "'roll' shows");
    let mut wrong = asked.clone();
    wrong.inputs[0].control.places[0].index = 99;
    says(&wrong, "belongs to another model");

    let mut linearizer = Linearizer::new(Arc::clone(&model), &asked).expect("it fits");
    for steps in [0, usize::MAX] {
        assert!(linearizer.over_steps(&state, steps).is_err());
    }
    let linear = linearizer.at(&state).expect("it is finite");
    for step in [0.0, -1.0, f64::NAN, f64::INFINITY, 1e300] {
        assert!(linear.sampled(step).is_err());
    }
    let mut broken = state.clone();
    broken.velocities[2] = f64::NAN;
    assert!(linearizer.at(&broken).is_err());
    let other = Evaluator::new(load("<mujoco/>"));
    assert!(linearizer.at(&State::new(&**other.model())).is_err());
    // The value of a control has nothing to do with it.
    let mut odd = asked;
    odd.inputs[0].control.value = Number::Given(f64::NAN);
    assert!(Linearizer::new(Arc::clone(&model), &odd).is_ok());
    assert!(Control::actuator(&model, 9).is_err());
}
