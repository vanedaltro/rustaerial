use rustaerial_env::{EnvBatch, Registry, ResetMode, Task, TermSpec};

use crate::common::{act, batch, hover, options, pair, results, short_hover};

#[test]
fn each_agent_sees_and_moves_its_own_vehicle() {
    let options = options(9, 1, ResetMode::SameStep);
    let mut batch = EnvBatch::<f64>::new(&hover(), &pair(), &options, Registry::default()).unwrap();
    assert_eq!(batch.layout().agents, ["left_chassis", "right_chassis"]);
    assert_eq!((batch.agents(), batch.actions_mut().len()), (2, 9 * 2 * 4));
    let width = batch.layout().observations.len();
    assert_eq!(batch.observations().len(), 9 * 2 * width);
    // The left one flies up, and the right one falls.
    for _ in 0..20 {
        for actions in batch.actions_mut().chunks_mut(8) {
            actions[..4].fill(0.5);
            actions[4..].fill(-1.0);
        }
        batch.step().unwrap();
    }
    for env in 0..9 {
        let copy = batch.states().copy(env).unwrap();
        for (agent, vehicle) in batch.setup().vehicles.iter().enumerate() {
            let seen = &batch.observations()[(env * 2 + agent) * width..][..width];
            for (axis, target) in [0.0, 0.0, 1.0].into_iter().enumerate() {
                let position = copy.positions().get(vehicle.positions + axis).unwrap();
                assert_eq!(seen[axis], target - position);
                assert_eq!(
                    seen[3 + axis],
                    copy.velocities().get(vehicle.velocities + axis).unwrap()
                );
            }
            assert_eq!(seen[5] > 0.0, agent == 0, "{}", seen[5]);
        }
    }
}

/// An episode is over for both, and it can be told who ended it.
#[test]
fn one_agent_ends_the_episode_for_all() {
    let new = |threads| {
        let options = options(20, threads, ResetMode::SameStep);
        EnvBatch::<f32>::new(&short_hover(), &pair(), &options, Registry::default()).unwrap()
    };
    let (mut batch, mut other) = (new(1), new(3));
    let mut single = 0;
    for call in 0..100 {
        for batch in [&mut batch, &mut other] {
            act(batch, call);
            batch.step().unwrap();
        }
        assert_eq!(results(&batch), results(&other));
        for (env, caught) in batch.term_ends().chunks(2).enumerate() {
            assert_eq!(batch.ended()[env], caught[0] || caught[1]);
            single += u32::from(caught[0] != caught[1]);
        }
    }
    assert!(single > 20, "{single}");
}

/// Two drones a metre apart that are told their velocities, and see whether they touch.
fn touching(ends: Vec<TermSpec>) -> Task {
    Task {
        // Forces, as the model has them.
        contact: None,
        action: TermSpec::new("velocity"),
        random: Vec::new(),
        commands: Vec::new(),
        observations: vec![
            TermSpec::new("touching").with("what", "vehicle"),
            TermSpec::new("touching").named("ground").with("what", "world"),
            TermSpec::new("others"),
        ],
        rewards: vec![TermSpec::new("impact").with("weight", -1.0)],
        ends,
        ..hover()
    }
}

/// In the environments of `meeting` the left one, which begins at y = 0.5, flies to the right
/// with 1 m/s. All others hold their places.
fn meet(batch: &mut EnvBatch<f64>, meeting: &[usize]) {
    for (env, actions) in batch.actions_mut().chunks_mut(8).enumerate() {
        actions.fill(0.0);
        actions[1] = if meeting.contains(&env) { -1.0 / 3.0 } else { 0.0 };
    }
    batch.step().unwrap();
}

#[test]
fn both_vehicles_are_told_that_they_touch_and_others_are_not_affected() {
    let new = |threads| {
        let options = options(6, threads, ResetMode::SameStep);
        let task = touching(Vec::new());
        EnvBatch::<f64>::new(&task, &pair(), &options, Registry::default()).unwrap()
    };
    let (mut batch, mut quiet) = (new(3), new(1));
    let mut met = [None; 6];
    for call in 0..200 {
        meet(&mut batch, &[1, 4]);
        meet(&mut quiet, &[]);
        for (env, met) in met.iter_mut().enumerate() {
            let seen = &batch.observations()[env * 2 * 8..][..16];
            let rewards = &batch.rewards()[env * 2..][..2];
            // Told in the same moment, with the same speed.
            assert_eq!((seen[0], rewards[0]), (seen[8], rewards[1]));
            assert_eq!((seen[1], seen[9]), (0.0, 0.0), "there is no ground");
            if seen[0] == 1.0 && met.is_none() {
                *met = Some((call, -rewards[0]));
            }
            assert!(seen[0] == 1.0 || rewards[0] == 0.0);
            if env != 1 && env != 4 {
                // Bit for bit as if nobody had met anywhere.
                assert_eq!(seen, &quiet.observations()[env * 2 * 8..][..16]);
            }
        }
    }
    for (env, met) in met.into_iter().enumerate() {
        assert_eq!(met.is_some(), env == 1 || env == 4);
        // The boxes are 0.2 m wide, so 0.8 m are flown until then.
        if let Some((call, speed)) = met {
            assert!((80..160).contains(&call), "{call}");
            assert!((speed - 1.0).abs() < 0.05, "{speed}");
        }
    }
    // The right one was pushed away, although it wants to stay.
    let place = |env: usize| {
        let right = batch.setup().vehicles[1].positions;
        batch.states().copy(env).unwrap().positions().get(right + 1).unwrap()
    };
    assert!(place(1) < -0.51 && (place(0) + 0.5).abs() < 0.01, "{} {}", place(1), place(0));
}

#[test]
fn a_collision_ends_only_its_own_environment() {
    let ends = vec![TermSpec::new("touching").with("what", "vehicle")];
    let options = options(5, 2, ResetMode::SameStep);
    let mut batch =
        EnvBatch::<f64>::new(&touching(ends), &pair(), &options, Registry::default()).unwrap();
    let mut ended = 0;
    for _ in 0..200 {
        meet(&mut batch, &[2]);
        for (env, reason) in batch.reasons().iter().enumerate() {
            if *reason != 0 {
                assert_eq!((env, &batch.layout().reasons[*reason as usize][..]), (2, "touching"));
                assert!(batch.ended()[2] && !batch.timed_out()[2]);
                assert_eq!(batch.term_ends()[4..6], [true, true]);
                ended += 1;
            }
        }
    }
    assert!(ended > 0);
    assert_eq!(batch.episodes(), [0, 0, ended, 0, 0]);
}

/// A drone falls. The speed that counts is that right before it touches the ground.
#[test]
fn the_ground_is_no_vehicle() {
    let mut task = touching(Vec::new());
    (task.action, task.steps_per_action) = (hover().action, 1);
    task.observations.pop();
    let mut batch = batch::<f64>(&task, &options(1, 1, ResetMode::SameStep)).unwrap();
    let speed = |batch: &EnvBatch<f64>| batch.states().copy(0).unwrap().velocities().get(2);
    let mut last = 0.0;
    for _ in 0..1000 {
        batch.actions_mut().fill(-1.0);
        batch.step().unwrap();
        let [vehicle, world] = batch.observations()[..] else { unreachable!() };
        assert_eq!(vehicle, 0.0);
        if world == 1.0 {
            // Level, so all of the speed is square to the ground.
            assert!((batch.rewards()[0] - last).abs() < 1e-9, "{} {last}", batch.rewards()[0]);
            assert!(last < -2.0, "{last}");
            return;
        }
        last = speed(&batch).unwrap();
    }
    panic!("it never came down");
}
