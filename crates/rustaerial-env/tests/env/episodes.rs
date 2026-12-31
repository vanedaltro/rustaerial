use rustaerial_env::{EnvBatch, EnvError, ResetMode, SavedBatch, Task};
use rustaerial_math::Real;
use rustaerial_model::Quantity;

use crate::common::{SHORT_DISTANCE, act, batch, hover, options, results, short_hover};

const TIME_LIMIT: u32 = 1;
const NOT_FINITE: u32 = 2;
const TOO_FAR: u32 = 3;

fn threads_change_nothing<T: Real>() {
    // The last block is not full.
    let envs = 61;
    let mut batches: Vec<EnvBatch<T>> = [1, 2, 3, 8]
        .map(|threads| batch(&short_hover(), &options(envs, threads, ResetMode::SameStep)).unwrap())
        .into();
    assert_eq!(batches[3].threads(), 8);
    let mut reasons = [0; 4];
    for call in 0..200 {
        for batch in &mut batches {
            act(batch, call);
            batch.step().unwrap();
        }
        let expected = results(&batches[0]);
        for other in &batches[1..] {
            assert!(results(other) == expected, "call {call}, {} threads", other.threads());
            // With the noise of the sensors and everything else.
            assert!(other.states() == batches[0].states(), "call {call}");
        }
        batches[0].reasons().iter().for_each(|reason| reasons[*reason as usize] += 1);
    }
    // Many resets of both kinds.
    assert!(reasons[TIME_LIMIT as usize] > 100 && reasons[TOO_FAR as usize] > 100, "{reasons:?}");
}

#[test]
fn threads_change_nothing_in_32_bit() {
    threads_change_nothing::<f32>();
}

#[test]
fn threads_change_nothing_in_64_bit() {
    threads_change_nothing::<f64>();
}

#[test]
fn an_end_and_the_time_limit_are_never_mixed_up() {
    let task = short_hover();
    let limit = 30;
    let mut batch = batch::<f64>(&task, &options(64, 2, ResetMode::SameStep)).unwrap();
    let width = batch.layout().observations.len();
    let (mut ends, mut limits, mut both) = (0, 0, 0);
    for call in 0..400 {
        act(&mut batch, call);
        let before = batch.actions_made().to_vec();
        batch.step().unwrap();
        for (env, before) in before.into_iter().enumerate() {
            let made = before + 1;
            let [ended, timed_out] = [batch.ended()[env], batch.timed_out()[env]];
            let is_over = ended || timed_out;
            let seen = if is_over { batch.final_observations() } else { batch.observations() };
            // The first three numbers are the way to the target.
            let offset = &seen[env * width..][..3];
            let distance = offset.iter().map(|value| value * value).sum::<f64>().sqrt();
            // Both are calculated here again, without the code under test.
            assert_eq!(ended, distance > SHORT_DISTANCE, "{distance}");
            assert_eq!(timed_out, made == limit && !ended);
            let reason = if ended { TOO_FAR } else { u32::from(timed_out) * TIME_LIMIT };
            assert_eq!(batch.reasons()[env], reason);
            assert_eq!(batch.started()[env], is_over);
            assert_eq!(batch.actions_made()[env], if is_over { 0 } else { made });
            if is_over {
                assert_eq!(batch.final_lengths()[env], made);
            }
            ends += u32::from(ended);
            limits += u32::from(timed_out);
            both += u32::from(ended && made == limit);
        }
    }
    // The case that is easy to get wrong must have happened.
    assert!(ends > 100 && limits > 100 && both > 0, "{ends} {limits} {both}");
}

#[test]
fn returns_are_the_sums_of_the_rewards() {
    let mut batch = batch::<f64>(&short_hover(), &options(16, 1, ResetMode::SameStep)).unwrap();
    let mut sums = [0.0; 16];
    let mut finished = 0;
    let count = batch.layout().rewards.len();
    for call in 0..200 {
        act(&mut batch, call);
        batch.step().unwrap();
        for (env, sum) in sums.iter_mut().enumerate() {
            *sum += batch.rewards()[env];
            let terms: f64 = batch.term_rewards()[env * count..][..count].iter().sum();
            assert_eq!(terms, batch.rewards()[env]);
            if batch.started()[env] {
                assert_eq!(batch.final_returns()[env], *sum);
                let terms: f64 = batch.final_term_returns()[env * count..][..count].iter().sum();
                assert!((terms - *sum).abs() < 1e-12);
                *sum = 0.0;
                finished += 1;
            }
            assert_eq!(batch.returns()[env], *sum);
        }
    }
    assert!(finished > 100);
}

#[test]
fn a_seed_gives_the_same_episodes_and_another_seed_others() {
    let options = options(20, 2, ResetMode::SameStep);
    let mut batch = batch::<f32>(&short_hover(), &options).unwrap();
    let first = batch.observations().to_vec();
    // Not the arrays of finished episodes, which keep what was before the reset.
    let fly = |batch: &mut EnvBatch<f32>| {
        batch.reset(Some(1)).unwrap();
        assert_eq!(batch.episodes(), [0; 20]);
        let mut all = batch.observations().to_vec();
        for call in 0..80 {
            act(batch, call);
            batch.step().unwrap();
            all.extend(batch.observations().iter().chain(batch.rewards()));
        }
        (all, batch.states().clone())
    };
    assert_eq!(fly(&mut batch), fly(&mut batch));
    batch.reset(Some(1)).unwrap();
    let start = batch.observations().to_vec();
    batch.reset(Some(1)).unwrap();
    assert_eq!(batch.observations(), start);
    batch.reset(Some(2)).unwrap();
    assert_ne!(batch.observations(), start);
    // The seed of the options is as good as one that is given later.
    batch.reset(Some(options.seed)).unwrap();
    assert_eq!(batch.observations(), first);
    // Without a seed the next episode begins, which is another one.
    batch.reset(None).unwrap();
    assert_eq!(batch.episodes(), [1; 20]);
    assert_ne!(batch.observations(), first);
    // No two environments are the same.
    let width = first.len() / 20;
    let mut starts: Vec<_> = first.chunks(width).map(|row| row[0].to_bits()).collect();
    starts.sort_unstable();
    starts.dedup();
    assert_eq!(starts.len(), 20);
}

/// Including the noise of the sensors, which the engine draws.
#[test]
fn an_episode_does_not_depend_on_those_before() {
    let task = Task { sensors: true, ..hover() };
    let make = || batch::<f64>(&task, &options(3, 1, ResetMode::SameStep)).unwrap();
    let (mut long, mut short) = (make(), make());
    for call in 0..37 {
        act(&mut long, call);
        long.step().unwrap();
    }
    for batch in [&mut long, &mut short] {
        batch.reset(None).unwrap();
        for call in 0..20 {
            act(batch, call);
            batch.step().unwrap();
        }
    }
    let readings = |batch: &EnvBatch<f64>| batch.states().array(Quantity::SensorValues).to_vec();
    assert_eq!(readings(&long), readings(&short));
    assert!(readings(&long).iter().any(|value| *value != 0.0));
    assert_eq!(long.states(), short.states());
}

#[test]
fn chosen_environments_begin_again_with_their_seeds() {
    let mut batch = batch::<f32>(&hover(), &options(10, 1, ResetMode::Manual)).unwrap();
    let chosen: Vec<bool> = (0..10).map(|env| env % 3 == 0).collect();
    let seeds: Vec<u64> = (100..110).collect();
    batch.reset_some(&chosen, Some(&seeds)).unwrap();
    let start = batch.observations().to_vec();
    act(&mut batch, 0);
    batch.step().unwrap();
    let after = batch.observations().to_vec();
    batch.reset_some(&chosen, Some(&seeds)).unwrap();
    let width = start.len() / 10;
    for env in 0..10 {
        let expected = if chosen[env] { &start } else { &after };
        let row = env * width..(env + 1) * width;
        assert_eq!(batch.observations()[row.clone()], expected[row], "{env}");
        assert_eq!(batch.seeds()[env], if chosen[env] { seeds[env] } else { 5 });
    }
    assert_eq!(batch.started(), chosen);
    let error = batch.reset_some(&chosen[1..], None).unwrap_err();
    let expected = "the list of chosen environments has 9 values, but there are 10 environments";
    assert_eq!(error.to_string(), expected);
}

/// All modes give the same episodes; only the call that shows them differs.
#[test]
fn the_reset_modes_differ_only_in_when() {
    const ENVS: usize = 8;
    let make = |mode| batch::<f64>(&short_hover(), &options(ENVS, 1, mode)).unwrap();
    // For each environment, everything that it showed, in order.
    let mut stories: Vec<Vec<Vec<Vec<f64>>>> = Vec::new();
    for mode in [ResetMode::SameStep, ResetMode::NextStep, ResetMode::Manual] {
        let mut batch = make(mode);
        let width = batch.layout().observations.len();
        let mut story = vec![Vec::new(); ENVS];
        for _ in 0..120 {
            // An action that depends only on what is seen, as that of a policy does.
            let seen = batch.observations().to_vec();
            for (action, seen) in batch.actions_mut().chunks_mut(4).zip(seen.chunks(width)) {
                action.fill(-0.264 - 0.5 * seen[0]);
            }
            batch.step().unwrap();
            let is_over: Vec<bool> =
                batch.ended().iter().zip(batch.timed_out()).map(|(a, b)| *a || *b).collect();
            for env in 0..ENVS {
                let row = env * width..(env + 1) * width;
                let mut result = vec![batch.rewards()[env], f64::from(batch.reasons()[env])];
                if mode != ResetMode::SameStep && is_over[env] {
                    assert!(!batch.started()[env]);
                    assert_eq!(
                        batch.observations()[row.clone()],
                        batch.final_observations()[row.clone()]
                    );
                }
                if mode == ResetMode::NextStep && batch.started()[env] {
                    // The call that only begins the next episode.
                    assert_eq!(result, [0.0, 0.0]);
                    assert_eq!(batch.actions_made()[env], 0);
                    story[env].push(batch.observations()[row].to_vec());
                    continue;
                }
                let shown =
                    if is_over[env] { batch.final_observations() } else { batch.observations() };
                result.extend(&shown[row.clone()]);
                story[env].push(result);
                if mode == ResetMode::SameStep && is_over[env] {
                    assert!(batch.started()[env]);
                    story[env].push(batch.observations()[row].to_vec());
                }
            }
            if mode == ResetMode::Manual && is_over.contains(&true) {
                // Steps leave those alone that wait, and give no reward.
                let states = batch.states().clone();
                let saved = batch.save().unwrap();
                batch.step().unwrap();
                for env in (0..ENVS).filter(|env| is_over[*env]) {
                    assert_eq!(batch.rewards()[env], 0.0);
                    let positions = |states: &rustaerial_model::BatchState<f64>| {
                        states.copy(env).unwrap().positions().iter().collect::<Vec<_>>()
                    };
                    assert_eq!(positions(batch.states()), positions(&states));
                }
                batch.restore(&saved).unwrap();
                batch.reset_some(&is_over, None).unwrap();
                for env in (0..ENVS).filter(|env| is_over[*env]) {
                    story[env].push(batch.observations()[env * width..][..width].to_vec());
                }
            }
        }
        stories.push(story);
    }
    for other in &stories[1..] {
        for (story, other) in stories[0].iter().zip(other) {
            let length = story.len().min(other.len());
            assert!(length > 100);
            assert_eq!(story[..length], other[..length]);
        }
    }
}

#[test]
fn a_saved_batch_goes_on_in_the_middle_of_its_episodes() {
    let options = options(20, 2, ResetMode::SameStep);
    let mut batch = batch::<f32>(&short_hover(), &options).unwrap();
    let go_on = |batch: &mut EnvBatch<f32>| {
        let mut all = Vec::new();
        for call in 50..150 {
            act(batch, call);
            batch.step().unwrap();
            all.extend(results(batch));
        }
        all
    };
    for call in 0..50 {
        act(&mut batch, call);
        batch.step().unwrap();
    }
    assert!(batch.actions_made().iter().any(|made| *made != batch.actions_made()[0]));
    let places = |batch: &EnvBatch<f32>| (batch.observations().as_ptr(), batch.rewards().as_ptr());
    let place = places(&batch);
    let saved: SavedBatch<f32> = batch.save().unwrap();
    let expected = go_on(&mut batch);
    batch.restore(&saved).unwrap();
    assert_eq!(go_on(&mut batch), expected);
    // Python has views of the arrays, so they must not move.
    batch.reset(Some(3)).unwrap();
    assert_eq!(places(&batch), place);

    let mut other = crate::common::batch::<f32>(&short_hover(), &options).unwrap();
    other.restore(&saved).unwrap();
    assert_eq!(go_on(&mut other), expected);

    let smaller = rustaerial_env::BatchOptions { envs: 19, ..options };
    let mut smaller = crate::common::batch::<f32>(&short_hover(), &smaller).unwrap();
    let before = results(&smaller);
    assert!(matches!(smaller.restore(&saved), Err(EnvError::Batch(_))));
    assert_eq!(results(&smaller), before);

    // The sizes are the same, but the numbers would mean something else.
    let mut task = short_hover();
    task.rewards[0].settings.insert("width".into(), 0.25.into());
    let mut different = crate::common::batch::<f32>(&task, &options).unwrap();
    let error = different.restore(&saved).unwrap_err().to_string();
    assert!(error.contains("of another task"), "{error}");
}

/// One environment gets impossible numbers in several ways. It ends with its own reason, and
/// the others go on as if nothing had happened.
#[test]
fn what_is_not_finite_ends_only_its_own_environment() {
    let options = options(16, 2, ResetMode::SameStep);
    let make = || batch::<f32>(&hover(), &options).unwrap();
    let (mut healthy, mut harmed) = (make(), make());
    let width = healthy.layout().observations.len();
    let victim = 9;
    for call in 0..60 {
        for batch in [&mut healthy, &mut harmed] {
            act(batch, call);
        }
        let is_harmed = call % 20 == 10;
        if is_harmed {
            match call / 20 {
                0 => harmed.actions_mut()[victim * 4 + 1] = f32::NAN,
                1 => {
                    let mut copy = harmed.states_mut().copy_mut(victim).unwrap();
                    *copy.velocities_mut().get_mut(2).unwrap() = f32::INFINITY;
                }
                // Finite, but its square is not.
                _ => {
                    let mut copy = harmed.states_mut().copy_mut(victim).unwrap();
                    *copy.velocities_mut().get_mut(4).unwrap() = 1e30;
                }
            }
        }
        healthy.step().unwrap();
        harmed.step().unwrap();
        assert_eq!(harmed.reasons()[victim], if is_harmed { NOT_FINITE } else { 0 }, "{call}");
        assert_eq!(harmed.ended()[victim], is_harmed);
        assert!(!harmed.timed_out()[victim]);
        for numbers in [harmed.observations(), harmed.final_observations(), harmed.rewards()] {
            assert!(numbers.iter().all(|number| number.is_finite()));
        }
        for env in (0..16).filter(|env| *env != victim) {
            let row = env * width..(env + 1) * width;
            assert_eq!(harmed.observations()[row.clone()], healthy.observations()[row]);
            assert_eq!(harmed.rewards()[env], healthy.rewards()[env]);
        }
    }
    assert_eq!(harmed.episodes()[victim], 3);
}

/// A drone that hovers is worth close to one reward for each action.
#[test]
fn a_simple_controller_hovers() {
    let mut batch = batch::<f32>(&hover(), &options(32, 2, ResetMode::SameStep)).unwrap();
    let width = batch.layout().observations.len();
    for _ in 0..500 {
        let seen = batch.observations().to_vec();
        for (action, seen) in batch.actions_mut().chunks_mut(4).zip(seen.chunks(width)) {
            let [px, py, pz, vx, vy, vz] = *seen[..6].as_array().unwrap();
            // The third body axis in the world, and the turn rates.
            let (up, rate) = (&seen[12..15], &seen[15..18]);
            let tilt = |offset: f32, speed: f32| (0.15 * offset - 0.2 * speed).clamp(-0.3, 0.3);
            let (lean_x, lean_y) = (tilt(px, vx) - up[0], tilt(py, vy) - up[1]);
            let lift = -0.264 + 0.5 * pz - 0.4 * vz;
            // Leaning forward is turning about +y, and leaning left about -x.
            let (pitch, roll) = (0.6 * lean_x - 0.1 * rate[1], -0.6 * lean_y - 0.1 * rate[0]);
            // Front left, rear left, rear right, front right.
            action[0] = lift - pitch + roll;
            action[1] = lift + pitch + roll;
            action[2] = lift + pitch - roll;
            action[3] = lift - pitch - roll;
        }
        batch.step().unwrap();
    }
    assert_eq!(batch.timed_out(), [true; 32]);
    let worst = batch.final_returns().iter().copied().fold(f32::MAX, f32::min);
    assert!(worst > 300.0, "{worst}");
    for last in batch.final_observations().chunks(width) {
        let distance = last[..3].iter().map(|value| value * value).sum::<f32>().sqrt();
        assert!(distance < 0.1, "{distance}");
    }
}
