//! The tasks that come with the engine. `manipulation` has more about the last three.

use rustaerial_env::{EnvBatch, Registry, ResetMode, Task, TermSpec, Value};
use rustaerial_format::Loader;
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{Form, ModelBuilder, Shape};

use crate::common::{EXAMPLES, act, average, options, results};

pub fn load(name: &str) -> (Task, ModelBuilder) {
    let text = std::fs::read_to_string(format!("{EXAMPLES}/{name}.toml")).unwrap();
    let task = Task::from_toml(&text).unwrap();
    let model = Loader::new().load_file(format!("{EXAMPLES}/{}", task.model)).unwrap().builder;
    (task, model)
}

const TASKS: [&str; 9] = [
    "hover",
    "wind",
    "trajectory",
    "race",
    "landing",
    "motor_failure",
    "slung_load",
    "grasp",
    "formation",
];

#[test]
fn all_tasks_run_and_do_not_depend_on_threads() {
    for name in TASKS {
        let (task, model) = load(name);
        assert_eq!(task.name, name);
        let new = |threads| {
            let options = options(24, threads, ResetMode::SameStep);
            EnvBatch::<f32>::new(&task, &model, &options, Registry::default()).unwrap()
        };
        let (mut batch, mut other) = (new(1), new(5));
        // Some tasks act less often. 8 s are an episode of those.
        for call in 0..(4000 / task.steps_per_action).clamp(81, 400) {
            for batch in [&mut batch, &mut other] {
                act(batch, call.into());
                batch.step().unwrap();
                assert!(!batch.reasons().contains(&2), "{name}: something is not finite");
            }
            assert_eq!(results(&batch), results(&other), "{name}, call {call}");
        }
        println!("{name}: {:?}", batch.layout().observations.len());
        assert!(batch.episodes().iter().any(|episode| *episode > 0), "{name}");
    }
}

/// The task says where the gates are, and so does the model.
#[test]
fn the_gates_of_the_race_are_where_the_model_has_them() {
    let (task, model) = load("race");
    let options = options(1, 1, ResetMode::SameStep);
    let batch = EnvBatch::<f64>::new(&task, &model, &options, Registry::default()).unwrap();
    let Value::List(gates) = &task.commands[0].settings["gates"] else { unreachable!() };
    assert_eq!(gates.len(), 4);
    // Shapes of the world, with those of the drone.
    let shapes = batch.setup().model.shapes().iter();
    let bars: Vec<_> =
        shapes.filter(|shape| shape.body == 0 && shape.form != Form::Plane).copied().collect();
    assert_eq!(bars.len(), 16);
    for (index, gate) in gates.iter().enumerate() {
        let Value::List(numbers) = gate else { unreachable!() };
        let number = |at: usize| match numbers[at] {
            Value::Number(number) => number,
            _ => unreachable!(),
        };
        // Each gate has a bar on both sides, above and below.
        let bars = &bars[4 * index..][..4];
        let middle = |bars: &[Shape<f64>]| (bars[0].frame.position + bars[1].frame.position) * 0.5;
        let center = Vec3::new(number(0), number(1), number(2));
        assert!((middle(bars) - center).norm() < 1e-12, "{index}");
        assert!((middle(&bars[2..]) - center).norm() < 1e-12, "{index}");
        let (sin, cos) = number(3).to_radians().sin_cos();
        let direction = Vec3::new(cos, sin, 0.0);
        for bar in bars {
            // Through the opening is along the thin side of every bar.
            let along = bar.frame.rotation * Vec3::new(1.0, 0.0, 0.0);
            assert!((along - direction).norm() < 1e-9, "{index}");
        }
    }
}

/// The drone has to fit through with its rotors, not only with its body.
#[test]
fn a_rotor_in_the_bar_of_a_gate_is_a_crash() {
    let (task, model) = load("race");
    // The front rotors are in the first gate, whose inner edges are at x = 3.4 and 4.6. They
    // reach 0.27 m to each side, and the body, which is still before the gate, only 0.1 m.
    for (x, is_crash) in [(4.0, false), (4.32, false), (4.34, true), (4.4, true), (3.66, true)] {
        let place = Value::from([x, -0.15, 1.5, 90.0]);
        let place = TermSpec::new("start_place").with("places", Value::List(vec![place]));
        let task = Task { random: vec![place], ..task.clone() };
        let options = options(1, 1, ResetMode::Manual);
        let mut batch = EnvBatch::<f32>::new(&task, &model, &options, Registry::default()).unwrap();
        for _ in 0..2 {
            batch.step().unwrap();
        }
        let reason = &batch.layout().reasons[batch.reasons()[0] as usize];
        assert_eq!(reason, if is_crash { "touching" } else { "running" }, "{x}");
    }
}

/// Only its shapes make the drone of the race another one than the example quadrotor.
#[test]
fn the_drone_of_the_race_flies_like_the_quadrotor() {
    let load = |file: &str| {
        let loaded = Loader::new().load_file(format!("{EXAMPLES}/{file}")).unwrap();
        loaded.builder.build::<f64>().unwrap()
    };
    let (ours, other) = (load("race_drone.xml"), load("quadrotor.xml"));
    assert_eq!(ours.shapes().len(), other.shapes().len() + 4);
    assert_eq!(ours.options(), other.options());
    assert_eq!(ours.bodies(), other.bodies());
    assert_eq!(ours.actuators(), other.actuators());
    assert_eq!(ours.rotors(), other.rotors());
    assert_eq!(ours.batteries(), other.batteries());
    assert_eq!(ours.sensors(), other.sensors());
    // The rotors turn above the shapes that stand for them.
    for (shape, rotor) in ours.shapes()[2..].iter().zip(ours.rotors()) {
        assert_eq!((shape.form, shape.body), (Form::Cylinder, rotor.body));
        assert!((shape.frame.position - rotor.position).norm() < 1e-12);
        assert!((2.0 * shape.size.x - rotor.diameter).abs() < 1e-12);
    }
}

/// The sum of the rewards of each environment in its first episode, and how long that was.
/// `policy` gets the number of the environment, the time, and the batch.
fn fly(
    name: &str,
    action: TermSpec,
    seconds: f64,
    policy: impl Fn(usize, f64, &EnvBatch<f64>) -> [f64; 4],
) -> Vec<(f64, f64)> {
    let (task, model) = load(name);
    let task = Task { action, ..task };
    let options = options(16, 4, ResetMode::SameStep);
    let mut batch = EnvBatch::<f64>::new(&task, &model, &options, Registry::default()).unwrap();
    let mut results = vec![None; 16];
    let step = batch.setup().action_time;
    for call in 0.. {
        let time = f64::from(call) * step;
        if time > seconds || results.iter().all(Option::is_some) {
            break;
        }
        let actions: Vec<_> = (0..16).map(|env| policy(env, time, &batch)).collect();
        for (place, action) in batch.actions_mut().chunks_mut(4).zip(actions) {
            place.copy_from_slice(&action);
        }
        batch.step().unwrap();
        for (env, result) in results.iter_mut().enumerate() {
            if batch.started()[env] && result.is_none() {
                let length = f64::from(batch.final_lengths()[env]) * step;
                *result = Some((batch.final_returns()[env], length));
            }
        }
    }
    results.into_iter().map(Option::unwrap).collect()
}

/// A number of an environment that the batch calls so.
fn told(batch: &EnvBatch<f64>, env: usize, name: &str) -> f64 {
    let fields = &batch.layout().commands;
    let place = fields.iter().position(|field| field.name == name).unwrap();
    batch.commands()[env * fields.len() + place]
}

fn mean(results: &[(f64, f64)]) -> f64 {
    average(&results.iter().map(|(sum, _)| *sum).collect::<Vec<_>>())
}

/// Whether what a cheat would earn is really less. The honest ones are flown by the
/// controllers of the engine, with no learning, so a policy can do better.
#[test]
fn landing_early_and_softly_earns_the_most() {
    let level = || {
        TermSpec::new("position")
            .with("center", [0.0, 0.0, 0.0])
            .with("reach", [1.0, 1.0, 1.0])
            .with("most_speed", [1.0, 1.0, 0.5])
    };
    let land = |after: f64| {
        fly("landing", level(), 9.0, |_, time, _| {
            // Below the ground, so that it really comes down.
            [0.0, 0.0, if time < after { 0.3 } else { -0.3 }, 0.0]
        })
    };
    let (soon, late, never) = (land(2.0), land(4.0), land(f64::INFINITY));
    println!(
        "landing: soon {:.0}, late {:.0}, never {:.0}",
        mean(&soon),
        mean(&late),
        mean(&never)
    );
    assert!(soon.iter().all(|(_, time)| *time > 7.9), "{soon:?}");
    for ((soon, late), never) in soon.iter().zip(&late).zip(&never) {
        assert!(soon.0 > late.0 && late.0 > never.0, "{soon:?} {late:?} {never:?}");
    }
    // Dropped as a stone.
    let level = TermSpec::new("velocity").with("most_speed", [3.0, 3.0, 5.0]);
    let dropped = fly("landing", level, 9.0, |_, _, _| [0.0, 0.0, -1.0, 0.0]);
    println!("landing: dropped {:.0}", mean(&dropped));
    assert!(mean(&dropped) < 0.25 * mean(&never));
}

#[test]
fn only_flying_through_the_gates_pays() {
    let level = || {
        TermSpec::new("position")
            .with("center", [0.0, 0.0, 2.0])
            .with("reach", [10.0, 10.0, 2.0])
            .with("most_speed", [4.0, 4.0, 2.0])
    };
    let to = |x: f64, y: f64, z: f64| [x / 10.0, y / 10.0, (z - 2.0) / 2.0, 0.0];
    let gate = |batch: &EnvBatch<f64>, env: usize| {
        ["x", "y", "z", "direction_x", "direction_y"]
            .map(|name| told(batch, env, &format!("gates/{name}")))
    };
    let position = |batch: &EnvBatch<f64>, env: usize| {
        let copy = batch.states().copy(env).unwrap();
        [0, 1].map(|axis| copy.positions().get(batch.setup().vehicles[0].positions + axis).unwrap())
    };
    // First to the line through the gate, and then along it.
    let through = fly("race", level(), 16.0, |env, _, batch| {
        let ([x, y, z, dx, dy], [px, py]) = (gate(batch, env), position(batch, env));
        let beyond = (px - x) * dx + (py - y) * dy;
        let aside = ((px - x) * dy - (py - y) * dx).abs();
        let ahead = if aside < 0.35 { 1.5 } else { (beyond * 0.5).min(-0.8) };
        to(x + dx * ahead, y + dy * ahead, z)
    });
    // To the front of the gate and back again and again.
    let back_and_forth = fly("race", level(), 16.0, |env, time, batch| {
        let [x, y, z, dx, dy] = gate(batch, env);
        let ahead = if time % 2.0 < 1.0 { -0.5 } else { -2.0 };
        to(x + dx * ahead, y + dy * ahead, z)
    });
    let wait = fly("race", level(), 16.0, |env, _, batch| {
        let [x, y, z, dx, dy] = gate(batch, env);
        to(x - dx, y - dy, z)
    });
    // Straight to the middle of the round.
    let around = fly("race", level(), 16.0, |_, _, _| to(0.0, 0.0, 2.0));
    println!(
        "race: through {:.1} {through:?}, back and forth {:.1}, waiting {:.1}, middle {:.1}",
        mean(&through),
        mean(&back_and_forth),
        mean(&wait),
        mean(&around)
    );
    assert!(mean(&through) > 10.0);
    // Away from the round, which must not be a cheap way to avoid a crash.
    let leave = fly("race", level(), 16.0, |env, _, batch| {
        let [x, y] = position(batch, env);
        to(3.0 * x, 3.0 * y, 2.0)
    });
    println!("race: leaving {leave:?}");
    assert!(leave.iter().all(|(sum, time)| *sum < -5.0 && *time < 14.0), "{leave:?}");
    for cheat in [back_and_forth, wait, around] {
        // At most the way to the first gate.
        assert!(cheat.iter().all(|(sum, _)| *sum < 4.0), "{cheat:?}");
    }
}

/// With the controllers of the engine the point can be followed, and waiting does not pay.
#[test]
fn following_the_trajectory_pays() {
    let level = || TermSpec::new("velocity").with("most_speed", [5.0, 5.0, 3.0]);
    let follow = fly("trajectory", level(), 11.0, |env, _, batch| {
        let copy = batch.states().copy(env).unwrap();
        let toward = |axis: usize, name: &str, speed: &str| {
            let place = copy.positions().get(axis).unwrap();
            let ahead = told(batch, env, &format!("trajectory/{name}"));
            2.0 * (ahead - place) + told(batch, env, &format!("trajectory/{speed}"))
        };
        [
            toward(0, "x", "velocity_x") / 5.0,
            toward(1, "y", "velocity_y") / 5.0,
            toward(2, "z", "velocity_z") / 3.0,
            0.0,
        ]
    });
    let wait = fly("trajectory", level(), 11.0, |_, _, _| [0.0; 4]);
    println!("trajectory: following {:.0}, waiting {:.0}", mean(&follow), mean(&wait));
    assert!(follow.iter().all(|(_, time)| *time > 9.9), "{follow:?}");
    assert!(mean(&follow) > 3.0 * mean(&wait));
}

/// The task can be solved: a controller that knows which rotor has failed stops the one across
/// from it, and holds the drone with the other four. A policy has to find that out.
#[test]
fn a_hexarotor_can_hover_with_five_rotors() {
    let (task, model) = load("motor_failure");
    let options = options(48, 4, ResetMode::SameStep);
    let mut batch = EnvBatch::<f64>::new(&task, &model, &options, Registry::default()).unwrap();
    let places = [30.0_f64, 90.0, 150.0, 210.0, 270.0, 330.0].map(|degrees| {
        let (sin, cos) = degrees.to_radians().sin_cos();
        [0.3 * cos, 0.3 * sin]
    });
    let mut returns = Vec::new();
    for _ in 0..800 {
        let actions: Vec<[f64; 6]> = (0..48)
            .map(|env| {
                let copy = batch.states().copy(env).unwrap();
                let p = |at| copy.positions().get(at).unwrap();
                let v = |at| copy.velocities().get(at).unwrap();
                let failed = (0..6).find(|at| copy.rotor(*at).unwrap().effectiveness < 1.0);
                let works = |rotor: usize| failed.is_none_or(|failed| rotor % 3 != failed % 3);
                let attitude = Quat::new(p(3), p(4), p(5), p(6));
                // Where the thrust should point, as the drone sees it.
                let pull = |axis: usize, target: f64| 4.0 * (target - p(axis)) - 3.5 * v(axis);
                let force = Vec3::new(pull(0, 0.0), pull(1, 0.0), pull(2, 1.5) + 9.81);
                let up = attitude.inverse_rotate(force * (1.0 / force.norm()));
                let torque_x = 0.04 * (-60.0 * up.y - 12.0 * v(3));
                let torque_y = 0.04 * (60.0 * up.x - 12.0 * v(4));
                // Least squares for the thrusts that give this.
                let sum = |of: &dyn Fn([f64; 2]) -> f64| {
                    (0..6).filter(|rotor| works(*rotor)).map(|rotor| of(places[rotor])).sum::<f64>()
                };
                let (xx, xy, yy) =
                    (sum(&|[x, _]| x * x), sum(&|[x, y]| x * y), sum(&|[_, y]| y * y));
                let size = xx * yy - xy * xy;
                let a = (xx * torque_x + xy * torque_y) / size;
                let b = -(xy * torque_x + yy * torque_y) / size;
                let lift = 2.4 * force.norm() / sum(&|_| 1.0);
                std::array::from_fn(|rotor| {
                    let [x, y] = places[rotor];
                    let thrust = if works(rotor) { lift + a * y + b * x } else { 0.0 };
                    thrust / 5.0 - 1.0
                })
            })
            .collect();
        for (own, action) in batch.actions_mut().chunks_mut(6).zip(actions) {
            own.copy_from_slice(&action);
        }
        batch.step().unwrap();
        // Nobody falls: all episodes last until the time is over.
        assert!(!batch.ended().contains(&true));
        returns.extend_from_slice(batch.rewards());
    }
    let mean = average(&returns);
    println!("motor_failure: {mean:.2} for each action");
    assert!(mean > 1.4, "{mean}");
}
