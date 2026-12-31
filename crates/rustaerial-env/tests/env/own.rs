use rustaerial_env::{
    EnvBatch, EnvError, Field, OwnInput, OwnKind, OwnTerm, Registry, ResetMode, TermSpec,
};

use crate::common::{SHORT_DISTANCE, act, options, quadrotor, results, short_hover};

fn own(
    name: &str,
    kind: OwnKind,
    inputs: &[&str],
    run: impl FnMut(&OwnInput<'_, f64>, &mut [f64]) -> Result<(), String> + Send + 'static,
) -> OwnTerm<f64> {
    let inputs = inputs.iter().map(|name| TermSpec::new(name)).collect();
    OwnTerm { name: name.into(), kind, inputs, run: Box::new(run) }
}

/// Our terms written again as own terms give the same episodes to the last bit.
#[test]
fn own_terms_do_what_ours_do() {
    let mut task = short_hover();
    // What every observation can have, whoever calculates it.
    let velocity = TermSpec::new("velocity").with("history", 3.0).with("scale", 0.5);
    task.observations[1] = velocity.clone();
    let options = options(20, 2, ResetMode::SameStep);
    let mut ours = EnvBatch::new(&task, &quadrotor(), &options, Registry::default()).unwrap();

    let mut registry = Registry::default();
    let length = |row: &[f64]| (row[0] * row[0] + row[1] * row[1] + row[2] * row[2]).sqrt();
    registry.own = vec![
        own("speed", OwnKind::Observation(Field::vector("m/s")), &["velocity"], |input, values| {
            for (value, row) in values.chunks_mut(3).zip(input.rows("velocity").unwrap()) {
                value.copy_from_slice(row);
            }
            Ok(())
        }),
        // It asks for more than it needs, so that the places in the table matter.
        own("near", OwnKind::Reward, &["attitude", "target_offset"], move |input, values| {
            for (value, row) in values.iter_mut().zip(input.rows("target_offset").unwrap()) {
                let distance = length(row) / 0.5;
                *value = (-0.5 * distance * distance).exp();
            }
            Ok(())
        }),
        own("far", OwnKind::End, &["target_offset"], move |input, values| {
            for (value, row) in values.iter_mut().zip(input.rows("target_offset").unwrap()) {
                *value = f64::from(u8::from(length(row) > SHORT_DISTANCE));
            }
            Ok(())
        }),
    ];
    task.observations[1] = TermSpec { term: "speed".into(), name: "velocity".into(), ..velocity };
    task.rewards[0] = TermSpec::new("near").named("closeness");
    task.ends[0] = TermSpec::new("far").named("too_far");
    let mut theirs = EnvBatch::new(&task, &quadrotor(), &options, registry).unwrap();
    assert_eq!(theirs.layout(), ours.layout());
    assert_eq!(theirs.observations(), ours.observations());
    for call in 0..100 {
        for batch in [&mut ours, &mut theirs] {
            act(batch, call);
            batch.step().unwrap();
        }
        assert!(results(&ours) == results(&theirs), "call {call}");
    }
    assert!(ours.episodes().iter().all(|episode| *episode > 1));
}

#[test]
fn an_own_term_that_fails_stops_the_batch_until_a_reset() {
    let mut calls = 0;
    let mut registry = Registry::default();
    registry.own.push(own("fragile", OwnKind::Reward, &[], move |_, _| {
        calls += 1;
        if calls == 3 { Err("no more".into()) } else { Ok(()) }
    }));
    let mut task = short_hover();
    task.rewards.push(TermSpec::new("fragile"));
    let options = options(4, 1, ResetMode::SameStep);
    let mut batch = EnvBatch::new(&task, &quadrotor(), &options, registry).unwrap();
    batch.step().unwrap();
    batch.step().unwrap();
    let before = batch.save().unwrap();
    let error = batch.step().unwrap_err();
    assert_eq!(error.to_string(), "own term 'fragile': no more");
    assert_eq!(batch.step(), Err(EnvError::NeedsReset));
    // Going back to this moment would only hide it.
    assert_eq!(batch.save().unwrap_err(), EnvError::NeedsReset);
    assert_eq!(batch.reset_some(&[true, false, true, true], None), Err(EnvError::NeedsReset));
    batch.restore(&before).unwrap();
    batch.step().unwrap();
    assert_eq!(batch.actions_made(), [3; 4]);
    batch.reset(None).unwrap();
    batch.step().unwrap();
}

/// Earlier values must not hide that something was wrong.
#[test]
fn an_observation_that_is_not_finite_ends_the_episode_with_or_without_history() {
    for history in [1.0, 3.0] {
        // In the third step, or at the start of all episodes but the first.
        for is_at_start in [false, true] {
            let mut registry = Registry::default();
            let mut calls = 0;
            let kind = OwnKind::Observation(vec![Field::new("x", "1")]);
            registry.own.push(own("broken", kind, &[], move |input, values| {
                calls += u32::from(input.started.is_none());
                values.fill(0.0);
                if if is_at_start { calls > 0 && input.started.is_some() } else { calls == 3 } {
                    values[1] = f64::NAN;
                }
                Ok(())
            }));
            let mut task = short_hover();
            task.observations = vec![TermSpec::new("broken").with("history", history)];
            // So that nothing else ends an episode.
            (task.random, task.ends) = (Vec::new(), Vec::new());
            let options = options(3, 1, ResetMode::Manual);
            let mut batch = EnvBatch::new(&task, &quadrotor(), &options, registry).unwrap();
            for reasons in [[0; 3], [0; 3], [0, u32::from(!is_at_start) * 2, 0]] {
                batch.step().unwrap();
                assert_eq!(batch.reasons(), reasons, "{history} {is_at_start}");
                assert!(batch.observations().iter().all(|value| value.is_finite()));
            }
            if is_at_start {
                batch.reset(None).unwrap();
                batch.step().unwrap();
                assert_eq!(batch.reasons(), [0, 2, 0], "{history}");
            }
        }
        // A term of ours, whose numbers become too large for 32 bit.
        let mut task = short_hover();
        let large = TermSpec::new("attitude").with("scale", 1e300);
        task.observations = vec![large.with("history", history)];
        let options = options(3, 1, ResetMode::SameStep);
        let mut batch = crate::common::batch::<f32>(&task, &options).unwrap();
        batch.step().unwrap();
        assert_eq!(batch.reasons(), [2; 3], "{history}");
    }
}
