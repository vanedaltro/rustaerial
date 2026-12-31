use rustaerial_env::{BatchOptions, EnvBatch, Registry, ResetMode, Task, TermSpec};
use rustaerial_model::ContactMode;

use crate::common::{EXAMPLES, batch, hover, options, quadrotor, results};

/// A task with all settings, printed and read again, is the same task.
#[test]
fn a_task_can_be_printed_and_read_again() {
    let options = options(4, 1, ResetMode::SameStep);
    let batch = batch::<f32>(&hover(), &options).unwrap();
    let full = batch.task();
    // Settings that the file leaves out.
    assert_eq!(full.timestep, Some(0.002));
    assert_eq!(full.vehicles, ["chassis"]);
    assert_eq!(full.observations[0].settings["axes"], "world".into());
    assert_eq!(full.ends[0].settings["target"], "position".into());
    let toml = full.to_toml().unwrap();
    println!("{toml}");
    assert_eq!(&Task::from_toml(&toml).unwrap(), &named(full));
    assert_eq!(&Task::from_json(&full.to_json().unwrap()).unwrap(), &named(full));
    let again = Task::from_toml(&toml).unwrap();
    let again = crate::common::batch::<f32>(&again, &options).unwrap();
    assert_eq!(again.task(), full);
    assert_eq!(results(&again), results(&batch));
}

/// A name that is that of the term is not printed.
fn named(task: &Task) -> Task {
    let mut task = task.clone();
    let lists = [
        &mut task.commands,
        &mut task.random,
        &mut task.observations,
        &mut task.rewards,
        &mut task.ends,
    ];
    for spec in lists.into_iter().flatten().chain([&mut task.action]) {
        if spec.name == spec.term {
            spec.name.clear();
        }
    }
    task
}

#[test]
fn every_number_has_a_name_a_unit_and_a_place() {
    let mut task = hover();
    task.observations[1] = TermSpec::new("velocity").with("scale", 0.5).named("speed");
    let batch = batch::<f64>(&task, &options(1, 1, ResetMode::SameStep)).unwrap();
    let layout = batch.layout();
    let names: Vec<&str> = layout.observations.iter().map(|field| &field.name[..]).collect();
    assert_eq!(
        names[..7],
        [
            "target_offset/x",
            "target_offset/y",
            "target_offset/z",
            "speed/x",
            "speed/y",
            "speed/z",
            "attitude/x_x"
        ]
    );
    assert_eq!((names.len(), batch.observations().len()), (18, 18));
    assert_eq!((&layout.observations[4].unit[..], layout.observations[4].scale), ("m/s", 0.5));
    assert_eq!(layout.actions[2].name, "m3");
    assert_eq!(layout.actions[2].range, Some([-1.0, 1.0]));
    assert_eq!(layout.reasons, ["running", "time_limit", "not_finite", "too_far", "touching"]);
}

#[test]
fn mistakes_are_named_with_what_would_be_right() {
    let text = std::fs::read_to_string(format!("{}/hover.toml", crate::common::EXAMPLES)).unwrap();
    for (right, wrong, message) in [
        ("time_limit", "time_limt", "unknown setting 'time_limt'; did you mean 'time_limit'?"),
        ("time_limit = 5", "time_limit = 0", "'time_limit' must be a number above 0, not 0"),
        (
            "= 5\ntime",
            "= 2.5\ntime",
            "'steps_per_action' must be a whole number from 1 to 10000, not 2.5; the default is 10",
        ),
        (
            "= 5\ntime",
            "= 4294967295\ntime",
            "'steps_per_action' must be a whole number from 1 to 10000, not 4294967295; the \
             default is 10",
        ),
        (
            "integrator = \"euler\"",
            "integrator = \"eular\"",
            "there is no integrator 'eular'; did you mean 'euler'?",
        ),
        (
            "contact = \"detect\"",
            "contact = \"detct\"",
            "there is no contact 'detct'; did you mean 'detect'?",
        ),
        (
            "sensors = false",
            "sensors = 0",
            "'sensors' must be true or false, not 0; the default is true",
        ),
        (
            "observation = [",
            "observation = [{ term = \"sensor\", sensor = \"gyro\" }, ",
            "observation 'sensor': vehicle 'chassis' has no sensor 'gyro'; the model has none, or \
             the task leaves them out with 'sensors'",
        ),
        (
            "term = \"closeness\"",
            "term = \"closenes\"",
            "reward 'closenes': there is no term 'closenes'; did you mean 'closeness'?",
        ),
        (
            "width = 0.5",
            "widht = 0.5",
            "reward 'closeness': unknown setting 'widht'; did you mean 'width'?",
        ),
        (
            "width = 0.5",
            "width = -1",
            "reward 'closeness': 'width' must be a number above 0, not -1; the default is 0.5",
        ),
        (
            "spread = [0.5, 0.5, 0.5]",
            "spread = [0.5, 0.5]",
            "random 'start_position': 'spread' must be a list of 3 numbers, not [0.5,0.5]; the \
             default is [0.5,0.5,0.5]",
        ),
        (
            "distance = 2",
            "distance = 2\ntarget = \"postion\"",
            "end 'too_far': 'target': no command 'postion' is a position; did you mean \
             'position'?",
        ),
        (
            "\"velocity\",",
            "\"velocity\", \"velocity\",",
            "observation 'velocity': another one has this name; give this one a 'name' of its own",
        ),
        (
            "start = -0.264",
            "start = -2",
            "action 'motor': 'start' must be a number from -1 to 1, \
             not -2; the default is 0",
        ),
        (
            "model =",
            "vehicles = [\"chasis\"]\nmodel =",
            "vehicles: no body 'chasis' has a free \
             joint; did you mean 'chassis'?",
        ),
        ("[action]\nterm = \"motor\"", "[action]", "action: 'term' is missing"),
    ] {
        assert!(text.contains(right), "{right}");
        let task = Task::from_toml(&text.replacen(right, wrong, 1));
        let options = options(1, 1, ResetMode::SameStep);
        let error = task.and_then(|task| batch::<f32>(&task, &options)).err();
        let error = error.map_or(String::new(), |error| error.to_string());
        assert_eq!(error, format!("task: {message}"));
    }
    let error = Task::from_toml("name = ").unwrap_err().to_string();
    assert!(error.contains("line 1"), "{error}");
    assert!(Task::from_json("[1]").is_err());
}

#[test]
fn impossible_batches_are_refused() {
    let new = |options: &BatchOptions| {
        EnvBatch::<f32>::new(&hover(), &quadrotor(), options, Registry::default())
            .map(|_| ())
            .unwrap_err()
            .to_string()
    };
    let default = BatchOptions::default();
    assert_eq!(new(&BatchOptions { envs: 0, ..default }), "'envs' must be at least 1");
    let error = new(&BatchOptions { threads: Some(0), ..default });
    assert_eq!(error, "'threads' must be at least 1; leave it out for one on each processor");
    let error = new(&BatchOptions { envs: usize::MAX, ..default });
    assert!(error.contains("no memory"), "{error}");
}

/// A drone that falls from 1 m: what the settings for contact and sensors change.
#[test]
fn a_task_can_leave_out_contact_and_sensors() {
    let fall = |contact, sensors| {
        let task = Task { contact: Some(contact), sensors, random: Vec::new(), ..hover() };
        let mut batch = batch::<f64>(&task, &options(1, 1, ResetMode::Manual)).unwrap();
        assert_eq!(batch.setup().model.sensors().is_empty(), !sensors);
        while !(batch.ended()[0] || batch.timed_out()[0]) {
            batch.actions_mut().fill(-1.0);
            batch.step().unwrap();
        }
        let reason = batch.layout().reasons[batch.reasons()[0] as usize].clone();
        (reason, batch.final_lengths()[0], results(&batch))
    };
    let (reason, length, seen) = fall(ContactMode::Detect, false);
    assert_eq!(reason, "touching");
    // Sensors that nobody looks at change nothing but the time that it takes.
    assert_eq!(fall(ContactMode::Detect, true).2, seen);
    assert_eq!(fall(ContactMode::Solve, false).1, length);
    // Without contact it falls through the ground, until it is too far away.
    let (reason, further, _) = fall(ContactMode::Off, false);
    assert_eq!(reason, "too_far");
    assert!(further > length);
}

/// Whoever writes a task in Python learns from the guide what there is.
#[test]
fn the_guide_names_every_term() {
    let guide = std::fs::read_to_string(format!("{EXAMPLES}/../docs/learning.md")).unwrap();
    let all = Registry::<f64>::default();
    // Lists of the guide by the first word of their row.
    let row = |list: &str| {
        let start = format!("| `{list}` | `");
        let found = guide.lines().find(|line| line.starts_with(&start));
        found.unwrap_or_else(|| panic!("no row '{start}'")).to_owned()
    };
    let has = |text: &str, name: &str| assert!(text.contains(&format!("`{name}`")), "{name}");
    all.commands.iter().for_each(|entry| has(&row("command"), entry.name));
    all.observations.iter().for_each(|entry| has(&row("observation"), entry.name));
    all.rewards.iter().for_each(|entry| has(&row("reward"), entry.name));
    all.ends.iter().for_each(|entry| has(&row("end"), entry.name));
    all.actions.iter().for_each(|entry| has(&guide, entry.name));
    all.random.iter().for_each(|entry| has(&guide, entry.name));
}
