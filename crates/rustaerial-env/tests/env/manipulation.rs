//! Drones that carry and fly together: the example that moves a box, and what the terms for
//! loads and formations say.

#[path = "../../examples/pick_and_place/carrier.rs"]
mod carrier;

use std::path::Path;

use carrier::{ARM, SUCTION, pick_and_place};
use rustaerial_env::{EnvBatch, Field, Registry, ResetMode, Task, Value};
use rustaerial_format::Loader;
use rustaerial_math::{Real, Vec3};

use crate::common::{EXAMPLES, average, options};

/// The requirement: the box of 0.2 kg ends within 2 cm of its place.
#[test]
fn a_box_is_taken_and_put_down_where_it_should_be() {
    for carrier in [ARM, SUCTION] {
        let file = carrier.file;
        let model = Loader::new().load_file(format!("{EXAMPLES}/{file}")).unwrap().model;
        let body = (0..model.bodies().len()).find(|&body| model.body_name(body) == "box").unwrap();
        assert!((model.bodies()[body].mass.mass - 0.2).abs() < 1e-12, "{file}");
        for place in [[1.0, 0.5], [-0.6, 0.4]] {
            let report = pick_and_place(Path::new(EXAMPLES), &carrier, place, |_, _| {}).unwrap();
            assert!(report.miss < 0.02, "{file}: {report:?}");
            assert!(report.speed < 0.01 && report.seconds < 45.0, "{file}: {report:?}");
            assert!(report.highest > 0.3, "{file}: {report:?}");
        }
    }
}

fn load(name: &str, envs: usize) -> EnvBatch<f64> {
    let text = std::fs::read_to_string(format!("{EXAMPLES}/{name}.toml")).unwrap();
    let task = Task::from_toml(&text).unwrap();
    let model = Loader::new().load_file(format!("{EXAMPLES}/{}", task.model)).unwrap().builder;
    EnvBatch::new(&task, &model, &options(envs, 7, ResetMode::Manual), Registry::default()).unwrap()
}

/// Three numbers of an observation or of another list of fields.
fn vector<T: Real>(fields: &[Field], values: &[T], name: &str) -> Vec3<f64> {
    let first = fields.iter().position(|field| field.name == name).unwrap_or_else(|| {
        let names: Vec<_> = fields.iter().map(|field| &field.name).collect();
        panic!("no {name} in {names:?}")
    });
    Vec3::new(values[first].to_f64(), values[first + 1].to_f64(), values[first + 2].to_f64())
}

/// The requirement: 32 drones in one environment each get an own observation and reward.
#[test]
fn each_of_32_drones_sees_and_earns_its_own() {
    let mut batch = load("formation", 2);
    let layout = batch.layout().clone();
    assert_eq!(layout.agents.len(), 32);
    let seen = layout.observations.len();
    assert_eq!(batch.observations().len(), 2 * 32 * seen);
    assert_eq!(batch.rewards().len(), 2 * 32);
    // Only the first drone of the first environment flies away from its place, sideways and up.
    let size = layout.actions.len();
    for _ in 0..20 {
        let own: Vec<f64> = batch.observations().to_vec();
        for (agent, action) in batch.actions_mut().chunks_mut(size).enumerate() {
            let way = vector(&layout.observations, &own[agent * seen..], "target_offset/x");
            action.fill(0.0);
            for (axis, way) in way.to_array().into_iter().enumerate() {
                let wanted = if agent == 0 { -2.0 * way.signum() } else { way };
                action[axis] = (wanted / [3.0, 3.0, 2.0][axis]).clamp(-1.0, 1.0);
            }
        }
        batch.step().unwrap();
    }
    let all: Vec<&[f64]> = batch.observations().chunks(seen).collect();
    for (agent, own) in all.iter().enumerate() {
        for (other, its) in all.iter().enumerate().skip(agent + 1) {
            assert_ne!(own, its, "{agent} and {other}");
        }
    }
    let rewards = &batch.rewards()[..32];
    for (agent, reward) in rewards.iter().enumerate().skip(1) {
        assert!(rewards[0] < *reward, "{agent}: {rewards:?}");
        assert_ne!(rewards[1 + agent % 31], *reward, "{agent}: {rewards:?}");
    }
}

/// `nearest` has the same numbers as `others`, for the vehicles in the order of their distance.
#[test]
fn the_nearest_are_those_with_the_smallest_distances() {
    let text = std::fs::read_to_string(format!("{EXAMPLES}/formation.toml")).unwrap();
    let text =
        text.replace(r#"{ term = "nearest", count = 4, scale = 0.5 }"#, "'nearest', 'others'");
    let task = Task::from_toml(&text).unwrap();
    let model = Loader::new().load_file(format!("{EXAMPLES}/{}", task.model)).unwrap().builder;
    let options = options(1, 3, ResetMode::SameStep);
    let mut batch = EnvBatch::<f64>::new(&task, &model, &options, Registry::default()).unwrap();
    batch.step().unwrap();
    let fields = batch.layout().observations.clone();
    let first = |name: &str| fields.iter().position(|field| field.name == name).unwrap();
    let (nearest, others) = (first("nearest/x1"), first("others/x1"));
    for own in batch.observations().chunks(fields.len()) {
        let mut all: Vec<&[f64]> = own[others..others + 31 * 6].chunks(6).collect();
        let far = |other: &[f64]| other[..3].iter().map(|number| number * number).sum::<f64>();
        all.sort_by(|a, b| far(a).total_cmp(&far(b)));
        for (number, seen) in own[nearest..nearest + 4 * 6].chunks(6).enumerate() {
            assert_eq!(seen, all[number]);
        }
    }
}

/// The places of a formation are a grid: no two are the same, and neighbours are `spacing` apart,
/// whatever the heading is.
#[test]
fn places_of_a_formation_are_a_grid() {
    let batch = load("formation", 3);
    let layout = batch.layout();
    let count = layout.commands.len();
    for commands in batch.commands().chunks(32 * count) {
        let place =
            |agent: usize| vector(&layout.commands, &commands[agent * count..], "formation/x");
        let velocity = |agent: usize| {
            vector(&layout.commands, &commands[agent * count..], "formation/velocity_x")
        };
        for agent in 0..32 {
            let apart = |other: usize| (place(agent) - place(other)).norm();
            let least = (0..32).filter(|&other| other != agent).map(apart).fold(9.0, f64::min);
            assert!((least - 1.2).abs() < 1e-9, "{agent}: {least}");
            assert!((velocity(agent) - velocity(0)).norm() < 1e-12);
        }
        let middle = (0..32).fold(Vec3::ZERO, |sum, agent| sum + place(agent)) * (1.0 / 32.0);
        assert!((middle - Vec3::new(0.0, 0.0, 1.5)).norm() < 1e-9, "{middle:?}");
    }
}

/// A term with the setting `body` is about that body, and not about the vehicle.
#[test]
fn terms_can_be_about_a_load() {
    let mut batch = load("slung_load", 3);
    batch.step().unwrap();
    let layout = batch.layout();
    let count = layout.commands.len();
    let seen = layout.observations.len();
    let all = batch.commands().chunks(count).zip(batch.observations().chunks(seen));
    for (commands, own) in all {
        let [goal, load] = ["goal/x", "load/x"].map(|at| vector(&layout.commands, commands, at));
        let found = vector(&layout.observations, own, "target_offset/x");
        assert!((found - (goal - load)).norm() < 1e-12, "{found:?}");
        // The rope has 0.8 m and the load began 0.6 m below the drone.
        let below = vector(&layout.observations, own, "load/x");
        assert!(below.z < -0.55 && below.norm() < 0.81, "{below:?}");
    }
}

/// The suction is one of the numbers of the action, and starts as near to zero as it can be.
#[test]
fn tools_are_numbers_of_the_action() {
    let batch = load("grasp", 1);
    let names: Vec<_> = batch.layout().actions.iter().map(|field| &*field.name).collect();
    assert_eq!(names, ["velocity_x", "velocity_y", "velocity_z", "heading_rate", "suction"]);
}

#[test]
fn mistakes_in_the_terms_for_loads_say_what_to_do() {
    let problem = |name: &str, [from, to]: [&str; 2]| {
        let text = std::fs::read_to_string(format!("{EXAMPLES}/{name}.toml")).unwrap();
        assert!(text.contains(from), "{from}");
        let task = Task::from_toml(&text.replacen(from, to, 1)).unwrap();
        let model = Loader::new().load_file(format!("{EXAMPLES}/{}", task.model)).unwrap().builder;
        let options = options(1, 1, ResetMode::SameStep);
        EnvBatch::<f64>::new(&task, &model, &options, Registry::default()).unwrap_err().to_string()
    };
    let text = problem("slung_load", [r#"body = "load""#, r#"body = "laod""#]);
    assert!(text.contains("'laod'") && text.contains("'load'"), "{text}");
    let text = problem("formation", ["count = 4", "count = 32"]);
    assert!(text.contains("count") && text.contains("31"), "{text}");
    let text = problem("formation", ["spacing = 1.2", "spacing = 0"]);
    assert!(text.contains("spacing"), "{text}");
    let text = problem("formation", ["columns = 8", "columns = 33"]);
    assert!(text.contains("columns"), "{text}");
}

/// What an agent sees, by name.
struct Seen<'a> {
    fields: &'a [Field],
    values: &'a [f64],
}

impl Seen<'_> {
    fn get(&self, name: &str) -> Vec3<f64> {
        vector(self.fields, self.values, &format!("{name}/x"))
    }
}

/// Flies one episode in 8 environments with a simple policy, which gives a velocity in m/s and
/// the numbers of the tools. The `bool` is kept for it. Returns the mean sum of the rewards of an
/// agent, and how far the worst one is from its target in the end.
fn fly(name: &str, policy: impl Fn(&Seen<'_>, &mut bool) -> (Vec3<f64>, Vec<f64>)) -> (f64, f64) {
    let mut batch = load(name, 8);
    let layout = batch.layout().clone();
    let (seen, size) = (layout.observations.len(), layout.actions.len());
    let Value::List(most) = &batch.task().action.settings["most_speed"] else { unreachable!() };
    let most: Vec<f64> = most
        .iter()
        .map(|most| if let Value::Number(most) = most { *most } else { unreachable!() })
        .collect();
    let mut kept = vec![false; 8 * layout.agents.len()];
    let mut far = 0.0_f64;
    while batch.reasons().contains(&0) {
        let all = batch.observations().to_vec();
        for ((action, values), kept) in
            batch.actions_mut().chunks_mut(size).zip(all.chunks(seen)).zip(&mut kept)
        {
            let (speed, tools) = policy(&Seen { fields: &layout.observations, values }, kept);
            for ((action, speed), most) in action.iter_mut().zip(speed.to_array()).zip(&most) {
                *action = (speed / most).clamp(-1.0, 1.0);
            }
            action[3] = 0.0;
            action[4..].copy_from_slice(&tools);
        }
        batch.step().unwrap();
    }
    for values in batch.final_observations().chunks(seen) {
        let own = Seen { fields: &layout.observations, values };
        far = far.max(own.get("target_offset").norm());
    }
    (average(batch.final_returns()), far)
}

/// The same direction, but no longer than this.
fn at_most(vector: Vec3<f64>, most: f64) -> Vec3<f64> {
    vector * (most / vector.norm()).min(1.0)
}

/// Each task can be done with a few lines, so a policy can learn it, and what a cheat would earn
/// is less.
#[test]
fn the_tasks_can_be_done_and_cheats_earn_less() {
    // Toward the goal, and after the load where it swings.
    let (honest, far) = fly("slung_load", |seen, _| {
        let swing = seen.get("load");
        let after = Vec3::new(swing.x, swing.y, 0.0);
        (at_most(seen.get("target_offset"), 1.0) + after, vec![])
    });
    // The drone itself at the goal, with the load below.
    let (cheat, _) = fly("slung_load", |seen, _| {
        (at_most(seen.get("target_offset") + seen.get("load"), 1.0), vec![])
    });
    println!("slung_load: {honest:.1}, {far:.3} m, the drone at the goal {cheat:.1}");
    assert!(far < 0.1 && cheat < 0.5 * honest, "{honest} {far} {cheat}");

    let to_box = |seen: &Seen<'_>, holds: &mut bool| {
        let way = seen.get("box");
        let beside = way.x.hypot(way.y);
        // The spring of the cup gives way when it is pressed on the box.
        *holds |= beside < 0.03 && way.z > 0.003;
        // First above the box, and then slowly down.
        let down = if beside < 0.03 { (2.0 * way.z).max(-0.4) - 0.1 } else { 2.0 * (way.z + 0.15) };
        Vec3::new(2.0 * way.x, 2.0 * way.y, down)
    };
    let (honest, far) = fly("grasp", |seen, holds| {
        let to_box = to_box(seen, holds);
        let goal = at_most(seen.get("target_offset"), 0.6);
        (if *holds { goal } else { to_box }, vec![1.0])
    });
    let (cheat, _) = fly("grasp", |seen, holds| (to_box(seen, holds), vec![-1.0]));
    println!("grasp: {honest:.1}, {far:.3} m, only at the box {cheat:.1}");
    assert!(far < 0.1 && cheat < 0.7 * honest, "{honest} {far} {cheat}");

    let (honest, far) = fly("formation", |seen, _| {
        let grid = seen.get("velocity_offset") + seen.get("velocity");
        (seen.get("target_offset") * 1.5 + grid, vec![])
    });
    let (cheat, _) = fly("formation", |_, _| (Vec3::ZERO, vec![]));
    println!("formation: {honest:.1}, {far:.3} m, staying in place {cheat:.1}");
    assert!(far < 0.1 && cheat < 0.6 * honest, "{honest} {far} {cheat}");
}
