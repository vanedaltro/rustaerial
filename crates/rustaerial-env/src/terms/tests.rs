//! Each term alone, against values worked out by hand.

use rustaerial_format::Loader;
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::State;

use crate::draw::Purpose;
use crate::plan::{Compiled, Source, compile};
use crate::{Draw, EnvError, Registry, ResetMode, Task, Touch, View};

const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

/// One moment in one environment.
struct Scene {
    compiled: Compiled<f64>,
    state: State<f64>,
    actions: Vec<f64>,
    previous: Vec<f64>,
    commands: Vec<f64>,
    touches: Vec<Touch<f64>>,
    actions_made: u32,
}

fn compiled(model: &str, task: &str) -> Result<Compiled<f64>, EnvError> {
    let text = format!(
        "time_limit = 1\nsteps_per_action = 5\n{}{task}",
        if task.contains("action =") { "" } else { "action = 'motor'\n" }
    );
    let text = if task.contains("observation =") || task.contains("[[observation]]") {
        text
    } else {
        format!("observation = ['velocity']\n{text}")
    };
    let model = if model.starts_with('<') {
        Loader::new().load_text(model, &format!("{EXAMPLES}/scene.xml"))
    } else {
        Loader::new().load_file(format!("{EXAMPLES}/{model}"))
    };
    let task = Task::from_toml(&text)?;
    compile(&task, &model.unwrap().builder, Registry::default(), ResetMode::SameStep)
}

const PAIR: &str = r#"<mujoco>
  <asset><model name="drone" file="quadrotor.xml"/></asset>
  <worldbody>
    <frame pos="0 0.5 0"><attach model="drone" body="chassis" prefix="left_"/></frame>
    <frame pos="0 -0.5 0"><attach model="drone" body="chassis" prefix="right_"/></frame>
  </worldbody>
</mujoco>"#;

impl Scene {
    /// The vehicle is at (1, 2, 3) with its x axis along the y axis of the world, flies along
    /// the x axis of the world and turns.
    fn new(task: &str) -> Self {
        Self::with("quadrotor.xml", task)
    }

    fn with(model: &str, task: &str) -> Self {
        let compiled = compiled(model, task).unwrap();
        let sizes = &compiled.plan.sizes;
        let agents = sizes.agents;
        let mut state = State::new(&compiled.plan.setup.model);
        let half = 0.5_f64.sqrt();
        state.positions[..7].copy_from_slice(&[1.0, 2.0, 3.0, half, 0.0, 0.0, half]);
        state.velocities[..6].copy_from_slice(&[0.5, 0.0, -2.0, 1.0, 2.0, 3.0]);
        let mut scene = Self {
            state,
            actions: vec![0.0; agents * sizes.actions],
            previous: vec![0.0; agents * sizes.actions],
            commands: vec![0.0; agents * sizes.commands],
            touches: vec![Touch::default(); agents],
            actions_made: 0,
            compiled,
        };
        scene.command(0);
        scene
    }

    fn view(&self, agent: usize) -> View<'_, f64> {
        View {
            setup: &self.compiled.plan.setup,
            state: &self.state,
            agent,
            actions_made: self.actions_made,
            actions: &self.actions,
            previous: &self.previous,
            commands: &self.commands,
            touches: &self.touches,
        }
    }

    /// Starts the commands of the first agent, or updates them after this action.
    fn command(&mut self, action: u32) {
        self.actions_made = action;
        let mut commands = std::mem::take(&mut self.commands);
        for (index, term) in self.compiled.plan.commands.iter().enumerate() {
            let mut draw = Draw::new(7, 0, 0, Purpose::Command(index)).for_action(action);
            let values = &mut commands[self.compiled.plan.setup.commands[index].columns.clone()];
            if action == 0 {
                term.start(&self.view(0), &mut draw, values);
            } else {
                term.update(&self.view(0), &mut draw, values);
            }
        }
        self.commands = commands;
    }

    /// The number of a command by name.
    fn told(&self, name: &str) -> f64 {
        let fields = &self.compiled.layout.commands;
        self.commands[fields.iter().position(|field| field.name == name).unwrap()]
    }

    /// The first observation of an agent.
    fn seen(&self, agent: usize) -> Vec<f64> {
        let placed = &self.compiled.plan.observations[0];
        let Source::Here(term) = &placed.term else { unreachable!() };
        let mut values = vec![0.0; term.fields().len()];
        term.observe(&self.view(agent), &mut values);
        values
    }

    /// The first reward of the first agent, without its weight.
    fn reward(&self) -> f64 {
        let Source::Here(term) = &self.compiled.plan.rewards[0].term else { unreachable!() };
        term.reward(&self.view(0))
    }

    fn has_ended(&self) -> bool {
        let Source::Here(term) = &self.compiled.plan.ends[0].term else { unreachable!() };
        term.has_ended(&self.view(0))
    }

    fn place(&mut self, position: [f64; 3]) {
        self.state.positions[..3].copy_from_slice(&position);
    }

    fn tilt(&mut self, axis: [f64; 3], angle: f64) {
        let q = Quat::from_axis_angle(Vec3::from_array(axis), angle);
        self.state.positions[3..7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
    }
}

#[track_caller]
fn close(found: &[f64], expected: &[f64]) {
    assert_eq!(found.len(), expected.len(), "{found:?}");
    for (a, b) in found.iter().zip(expected) {
        assert!((a - b).abs() < 1e-12, "{found:?}, not {expected:?}");
    }
}

/// The world as the vehicle sees it: its x axis is the world's y, and its y the world's -x.
#[test]
fn observations_of_the_vehicle_itself() {
    let seen = |task: &str| Scene::new(&format!("observation = [{task}]")).seen(0);
    close(&seen("'position'"), &[1.0, 2.0, 3.0]);
    close(&seen("'velocity'"), &[0.5, 0.0, -2.0]);
    close(&seen("{ term = 'velocity', axes = 'body' }"), &[0.0, -0.5, -2.0]);
    close(&seen("'turn_rate'"), &[1.0, 2.0, 3.0]);
    // One after the other the axes x, y and z of the body.
    close(&seen("'attitude'"), &[0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
}

#[test]
fn observations_of_what_it_is_told() {
    let task = |observation: &str| {
        format!(
            "observation = [{observation}]\n[[command]]\nterm = 'position'\nposition = [2, 4, 2]"
        )
    };
    close(&Scene::new(&task("'target_offset'")).seen(0), &[1.0, 2.0, -1.0]);
    let body = Scene::new(&task("{ term = 'target_offset', axes = 'body' }"));
    close(&body.seen(0), &[2.0, -1.0, -1.0]);
    // From where the model has the drone, which is (0, 0, 1).
    let start = Scene::new(&(task("'target_offset'") + "\nfrom = 'start'"));
    close(&start.seen(0), &[1.0, 2.0, 0.0]);

    let task = "observation = [{ term = 'gates', axes = 'body' }]\n[[command]]\nterm = 'gates'\n\
                gates = [[1, 5, 3, 90], [0, 5, 3, 180]]";
    let expected = [3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 3.0, 1.0, 0.0, 0.0, 1.0, 0.0];
    close(&Scene::new(task).seen(0), &expected);
}

#[test]
fn observations_of_actions_and_touches() {
    let mut scene = Scene::new("observation = ['last_action']");
    scene.actions.copy_from_slice(&[0.1, 0.2, 0.3, 0.4]);
    scene.previous.fill(9.0);
    close(&scene.seen(0), &[0.1, 0.2, 0.3, 0.4]);

    for (what, expected) in [("anything", 1.0), ("world", 0.0), ("vehicle", 1.0)] {
        let task = format!("observation = [{{ term = 'touching', what = '{what}' }}]");
        let mut scene = Scene::new(&task);
        close(&scene.seen(0), &[0.0]);
        scene.touches[0].vehicle = true;
        close(&scene.seen(0), &[expected]);
    }
}

#[test]
fn observations_of_other_vehicles_and_sensors() {
    let mut scene = Scene::with(PAIR, "observation = [{ term = 'others', axes = 'body' }]");
    // The second one is at (0, -0.5, 1), at rest, and not turned.
    close(&scene.seen(0), &[-2.5, 1.0, -2.0, 0.0, 0.5, 2.0]);
    close(&scene.seen(1), &[1.0, 2.5, 2.0, 0.5, 0.0, -2.0]);
    scene.state.positions[7..10].copy_from_slice(&[1.0, 2.0, 4.0]);
    close(&scene.seen(0)[..3], &[0.0, 0.0, 1.0]);

    // Each vehicle has its own, whose names have a prefix in the model.
    let mut scene = Scene::with(PAIR, "observation = [{ term = 'sensor', sensor = 'gyro' }]");
    assert_eq!(scene.compiled.layout.observations[0].unit, "rad/s");
    let model = scene.compiled.plan.setup.model.clone();
    for (name, first) in [("left_gyro", 1.0), ("right_gyro", 11.0)] {
        let sensor = &model.sensors()[model.sensor_named(name).unwrap()];
        let value = [first, first + 1.0, first + 2.0];
        scene.state.sensor_values[sensor.values.clone()].copy_from_slice(&value);
    }
    close(&scene.seen(0), &[1.0, 2.0, 3.0]);
    close(&scene.seen(1), &[11.0, 12.0, 13.0]);

    let name = |scene: &Scene| scene.compiled.task.observations[0].settings["sensor"].clone();
    assert_eq!(name(&scene), "gyro".into());
    // For a single vehicle, what was found is written down.
    let left = "vehicles = ['left_chassis']\nobservation = [{ term = 'sensor', sensor = 'gyro' }]";
    assert_eq!(name(&Scene::with(PAIR, left)), "left_gyro".into());

    let mut scene = Scene::with(PAIR, "observation = ['rotor_health']");
    let rotor = scene.compiled.plan.setup.vehicles[1].rotors[1];
    scene.state.rotors[rotor].effectiveness = 0.25;
    close(&scene.seen(0), &[1.0; 4]);
    close(&scene.seen(1), &[1.0, 0.25, 1.0, 1.0]);
}

/// The end of a name is no name.
#[test]
fn sensors_are_never_guessed() {
    let with = |first: &str, second: &str, prefix: &str| {
        format!(
            "<mujoco><worldbody><body name='{prefix}it'><freejoint/>\
             <geom type='sphere' size='0.1' mass='1'/><site name='{prefix}s'/></body></worldbody>\
             <sensor><gyro name='{prefix}{first}' site='{prefix}s'/>\
             <accelerometer name='{prefix}{second}' site='{prefix}s'/></sensor>\
             <actuator><motor site='{prefix}s' ctrlrange='0 1'/></actuator></mujoco>"
        )
    };
    let find = |model: &str, name: &str| {
        let task = format!("observation = [{{ term = 'sensor', sensor = '{name}' }}]");
        compiled(model, &task)
            .map(|found| found.task.observations[0].settings["sensor"].to_string())
            .map_err(|error| error.to_string())
    };
    let two = with("front_gyro", "back_gyro", "");
    for wrong in ["gyro", "yro", "o", "_gyro", ""] {
        let error = find(&two, wrong).unwrap_err();
        assert!(error.contains(&format!("vehicle 'it' has no sensor '{wrong}'")), "{error}");
    }
    assert!(find(&two, "gyro").unwrap_err().contains("there is front_gyro, back_gyro"));
    assert_eq!(find(&two, "back_gyro").unwrap(), "\"back_gyro\"");
    let attached = with("gyro", "accel", "left_");
    for name in ["gyro", "left_gyro"] {
        assert_eq!(find(&attached, name).unwrap(), "\"left_gyro\"");
    }
    assert!(find(&attached, "yro").unwrap_err().contains("no sensor 'yro'"));
    assert!(find(&attached, "t_gyro").unwrap_err().contains("no sensor 't_gyro'"));
    // Two prefixes fit here, and nobody can say which one was meant.
    let error = find(&with("x", "left_x", "left_left_"), "left_x").unwrap_err();
    assert!(error.contains("these sensors: left_left_x, left_left_left_x"), "{error}");
}

#[test]
fn rewards() {
    let new = |term: &str| Scene::new(&format!("[[reward]]\nterm = {term}"));
    let target = "\n[[command]]\nterm = 'position'\nposition = [1, 2, 4]";
    // One metre is two widths, and exp(-4 / 2) is left.
    let closeness = new(&format!("'closeness'\nwidth = 0.5{target}"));
    close(&[closeness.reward()], &[(-2.0_f64).exp()]);

    close(&[new("'alive'").reward()], &[1.0]);
    close(&[new("'speed'").reward()], &[4.25]);
    close(&[new("'turning'").reward()], &[14.0]);
    close(&[new("'turning'\naxes = [1, 0.5, 0]").reward()], &[3.0]);

    let mut upright = new("'upright'");
    close(&[upright.reward()], &[1.0]);
    upright.tilt([0.6, 0.8, 0.0], std::f64::consts::FRAC_PI_3);
    close(&[upright.reward()], &[0.5]);

    let mut change = new("'action_change'");
    change.actions.copy_from_slice(&[0.5, 0.0, -1.0, 1.0]);
    change.previous.copy_from_slice(&[0.0, 0.0, 1.0, 1.0]);
    close(&[change.reward()], &[4.25]);
    let mut effort = new("'effort'");
    effort.actions.copy_from_slice(&[0.5, 0.0, -1.0, 1.0]);
    close(&[effort.reward()], &[2.25]);

    let mut touching = new("'touching'\nwhat = 'world'");
    touching.touches[0].vehicle = true;
    close(&[touching.reward()], &[0.0]);
    touching.touches[0].world = true;
    close(&[touching.reward()], &[1.0]);
    let mut impact = new("'impact'");
    impact.touches[0].impact = 1.5;
    close(&[impact.reward()], &[1.5]);
}

#[test]
fn ends() {
    let new = |term: &str| Scene::new(&format!("[[end]]\nterm = {term}"));
    let mut far =
        new("'too_far'\ndistance = 1.5\n[[command]]\nterm = 'position'\nposition = [1, 2, 4]");
    assert!(!far.has_ended());
    far.place([1.0, 2.0, 2.4]);
    assert!(far.has_ended());

    let space = "'outside'\nlow = [0, 0, 1]\nhigh = [2, 2.5, 4]";
    let mut outside = new(space);
    // The reward of that name tells the same.
    let mut told = Scene::new(&format!("[[reward]]\nterm = {space}"));
    assert!(!outside.has_ended());
    for (place, expected) in [
        ([1.0, 2.6, 3.0], true),
        ([1.0, 1.0, 0.9], true),
        ([-0.1, 1.0, 2.0], true),
        ([0.1, 0.1, 1.1], false),
    ] {
        outside.place(place);
        told.place(place);
        close(&[told.reward()], &[f64::from(u8::from(expected))]);
        assert_eq!(outside.has_ended(), expected, "{place:?}");
    }

    let mut tilted = new("'tilted'\nangle = 1");
    for (angle, expected) in [(0.99, false), (1.01, true), (3.0, true), (-1.01, true)] {
        tilted.tilt([1.0, 0.0, 0.0], angle);
        assert_eq!(tilted.has_ended(), expected, "{angle}");
    }

    let mut touching = new("'touching'\nwhat = 'vehicle'");
    touching.touches[0].world = true;
    assert!(!touching.has_ended());
    touching.touches[0].vehicle = true;
    assert!(touching.has_ended());

    let mut impact = new("'impact'\nspeed = 1");
    impact.touches[0].impact = 0.9;
    assert!(!impact.has_ended());
    impact.touches[0].impact = 1.1;
    assert!(impact.has_ended());
}

/// A circle of 2 m with 1 m/s: after 3 s the point is at the angle 1.5 from where it began.
#[test]
fn a_circle_is_flown_with_constant_speed() {
    let mut scene = Scene::new(
        "observation = ['targets_ahead']\n[[command]]\nterm = 'trajectory'\nshape = 'circle'\n\
         radius = 2\nspeed = 1\nposition = [1, 2, 3]\nahead = 2\nspacing = 0.5\n\
         [[reward]]\nterm = 'velocity_match'\nwidth = 0.5",
    );
    let at = |scene: &Scene, name: &str| {
        Vec3::from_array(
            ["x", "y", "z"]
                .map(|axis| scene.told(&format!("trajectory/{}", name.replace('#', axis)))),
        )
    };
    let first = at(&scene, "#");
    close(&first.to_array(), &[1.0, 2.0, 3.0]);
    let velocity = at(&scene, "velocity_#");
    assert!((velocity.norm() - 1.0).abs() < 1e-12 && velocity.z == 0.0);
    // The middle is square to the velocity, on the left or on the right.
    let side = Vec3::new(-velocity.y, velocity.x, 0.0) * 2.0;
    let ahead = at(&scene, "#1");
    scene.command(50);
    // 50 actions of 10 ms are the first point ahead.
    close(&at(&scene, "#").to_array(), &ahead.to_array());
    let is_there = |middle: Vec3<f64>, place: Vec3<f64>, angle: f64| {
        let (from, to) = (first - middle, place - middle);
        (to.norm() - 2.0).abs() < 1e-12 && (from.dot(to) / 4.0 - angle.cos()).abs() < 1e-12
    };
    scene.command(300);
    let place = at(&scene, "#");
    assert!([first + side, first - side].iter().any(|&middle| is_there(middle, place, 1.5)));

    // The drone stays at the start, so what it sees are the points ahead without that place.
    let expected = [at(&scene, "#1") - first, at(&scene, "#2") - first];
    close(&scene.seen(0), &[expected[0].to_array(), expected[1].to_array()].concat());
    let off = (at(&scene, "velocity_#") - Vec3::new(0.5, 0.0, -2.0)).norm();
    close(&[scene.reward()], &[(-0.5 * (off / 0.5).powi(2)).exp()]);
}

/// The eight has its greatest speed in the middle. Everywhere the velocity is the change of the
/// place.
#[test]
fn a_figure_eight_has_the_right_size_and_speed() {
    let mut scene = Scene::new(
        "observation = ['velocity_offset']\n[[command]]\nterm = 'trajectory'\nradius = 1.5\n\
         speed = 2\nposition = [0, 0, 1]\nahead = 0",
    );
    let (mut low, mut high, mut fastest) = ([f64::MAX; 2], [f64::MIN; 2], 0.0_f64);
    let mut last: Option<[f64; 4]> = None;
    // 2 pi 1.5 sqrt(2) / 2 = 6.66 s for a round.
    for action in 0..700 {
        scene.command(action);
        let now = ["x", "y", "velocity_x", "velocity_y"]
            .map(|name| scene.told(&format!("trajectory/{name}")));
        for axis in 0..2 {
            low[axis] = low[axis].min(now[axis]);
            high[axis] = high[axis].max(now[axis]);
            if let Some(last) = last {
                let mean = f64::midpoint(now[axis + 2], last[axis + 2]);
                assert!((now[axis] - last[axis] - mean * 0.01).abs() < 1e-5);
            }
        }
        fastest = fastest.max(now[2].hypot(now[3]));
        last = Some(now);
    }
    assert!((high[0] - low[0] - 3.0).abs() < 1e-3, "{low:?} {high:?}");
    assert!((high[1] - low[1] - 1.5).abs() < 1e-3, "{low:?} {high:?}");
    assert!((fastest - 2.0).abs() < 1e-3, "{fastest}");
    let last = last.unwrap();
    close(&scene.seen(0), &[last[2] - 0.5, last[3], 2.0]);
}

/// Three gates in a row to +x, 2 m apart.
#[test]
fn gates_count_only_in_their_order() {
    let task = |term: &str| {
        format!(
            "[[reward]]\nterm = '{term}'\n[[end]]\nterm = 'gate_missed'\n[[command]]\n\
             term = 'gates'\ngates = [[0, 0, 1, 0], [2, 0, 1, 0], [4, 0, 1, 0]]\nsize = [1, 1]"
        )
    };
    let mut scene = Scene::new(&task("gate_passed"));
    // It begins at (1, 2, 3), between the first two.
    assert_eq!(scene.told("gates/next"), 1.0);
    let mut action = 0;
    let mut fly = |scene: &mut Scene, x: f64, y: f64| {
        action += 1;
        scene.place([x, y, 1.0]);
        scene.command(action);
        (scene.reward(), scene.has_ended(), scene.told("gates/next"))
    };
    // To the middle of the way, past the gate on the wrong side, and back.
    assert_eq!(fly(&mut scene, 1.0, 0.0), (0.0, false, 1.0));
    assert_eq!(fly(&mut scene, 1.0, 0.8), (0.0, false, 1.0));
    assert_eq!(fly(&mut scene, 2.5, 0.8), (0.0, true, 1.0));
    assert_eq!(fly(&mut scene, 1.0, 0.0), (0.0, false, 1.0));
    // Through it, back through it, and again.
    assert_eq!(fly(&mut scene, 2.5, 0.2), (1.0, false, 2.0));
    assert_eq!(fly(&mut scene, 1.0, 0.0), (0.0, false, 2.0));
    assert_eq!(fly(&mut scene, 2.5, 0.0), (0.0, false, 2.0));
    // Both that are left in one action count as one, and the round begins again.
    assert_eq!(fly(&mut scene, 9.0, 0.0), (1.0, false, 0.0));
    assert_eq!(scene.told("gates/passes"), 2.0);
    assert_eq!(scene.told("gates/x"), 0.0);
    assert_eq!(scene.told("gates/x1"), 2.0);

    // Progress is lost again on the way back, and the rest of the way beyond a gate too.
    let mut scene = Scene::new(&task("gate_progress"));
    let mut sum = 0.0;
    let mut action = 0;
    let mut fly = |scene: &mut Scene, x: f64| {
        action += 1;
        scene.place([x, 0.0, 1.0]);
        scene.command(action);
        sum += scene.reward();
        sum
    };
    // From (1, 2, 3) to the gate at (2, 0, 1) it is 3 m.
    close(&[fly(&mut scene, 1.0), fly(&mut scene, 0.0)], &[2.0, 1.0]);
    close(&[fly(&mut scene, 1.0), fly(&mut scene, 1.8)], &[2.0, 2.8]);
    // Through it to 2.5: 0.5 m beyond, so 2.5 m of 3 m. Then the next one is 1.5 m away.
    close(&[fly(&mut scene, 2.5), fly(&mut scene, 3.5)], &[2.5, 3.5]);
}

#[test]
fn a_landing_needs_everything_at_once() {
    let mut scene = Scene::new(
        "[[reward]]\nterm = 'landed'\n[[end]]\nterm = 'landed'\n[[command]]\nterm = 'landing'\n\
         position = [1, 2, 3]\nhold = 0.03\nradius = 0.5",
    );
    let stand = |scene: &mut Scene| {
        scene.place([1.2, 2.0, 3.0]);
        scene.tilt([1.0, 0.0, 0.0], 0.0);
        scene.state.velocities.fill(0.0);
        scene.touches[0] = Touch { world: true, vehicle: false, is_now: true, impact: 0.0 };
    };
    let standing = |scene: &mut Scene| {
        scene.command(1);
        scene.told("landing/standing")
    };
    stand(&mut scene);
    // 30 ms are three actions.
    for (action, landed) in [(1, false), (2, false), (3, true), (4, true)] {
        scene.command(action);
        close(&[scene.told("landing/standing")], &[0.01 * f64::from(action)]);
        assert_eq!((scene.reward() > 0.0, scene.has_ended()), (landed, landed), "{action}");
    }
    let spoil: [fn(&mut Scene); 6] = [
        |scene| scene.touches[0].is_now = false,
        |scene| scene.touches[0].world = false,
        |scene| scene.state.velocities[2] = -0.2,
        |scene| scene.state.velocities[5] = 0.3,
        |scene| scene.tilt([1.0, 0.0, 0.0], 0.3),
        |scene| scene.place([1.6, 2.0, 3.0]),
    ];
    for (index, spoil) in spoil.into_iter().enumerate() {
        stand(&mut scene);
        assert!(standing(&mut scene) > 0.0, "{index}");
        spoil(&mut scene);
        assert_eq!(standing(&mut scene), 0.0, "{index}");
        assert!(!scene.has_ended());
    }
}

/// Wrong settings name themselves and what is possible.
#[test]
fn wrong_settings_are_explained() {
    for (task, part) in [
        ("observation = ['targets_ahead']", "add [[command]] with term = 'trajectory'"),
        ("observation = ['others']", "there is only one vehicle"),
        ("observation = [{ term = 'sensor', sensor = 'gyra' }]", "did you mean 'gyro'?"),
        ("observation = [{ term = 'velocity', history = 0 }]", "'history'"),
        ("observation = [{ term = 'touching', what = 'word' }]", "'world'"),
        ("[[reward]]\nterm = 'landed'", "term = 'landing'"),
        ("[[command]]\nterm = 'gates'\ngates = []", "[x, y, z, heading in degrees]"),
        ("[[command]]\nterm = 'gates'\ngates = [[1, 2, 3]]", "[x, y, z, heading in degrees]"),
        ("[[command]]\nterm = 'trajectory'\nradius = 0", "'radius'"),
        ("[[end]]\nterm = 'outside'\nlow = [0, 0, 9]", "'low' must be below 'high'"),
        ("[[random]]\nterm = 'mass'\nfactor = [1.2, 0.8]", "'factor'"),
        ("[[random]]\nterm = 'mass'\nfactor = -1", "'factor'"),
        ("[[random]]\nterm = 'mass'\nfactor = { mean = 1, deviaton = 1 }", "'deviaton'"),
        ("[[random]]\nterm = 'mass'\nfactor = { mean = 1, deviation = 1 }", "'factor'"),
        ("[[random]]\nterm = 'rotor_failure'\nrotor = 4", "from 0 to 3"),
        ("[[random]]\nterm = 'sensor_delay'", "no sensor of the model has a delay"),
        ("action = { term = 'rates', most_thrust = 1 }", "above 1"),
        ("action = { term = 'rates', controller_rate = 0 }", "'controller_rate'"),
        ("action = { term = 'rates', most_tilt = 1 }", "'most_tilt'"),
        ("action = { term = 'position', most_speed = [1, 1, -1] }", "'most_speed'"),
    ] {
        let Err(error) = compiled("quadrotor.xml", task) else { panic!("{task} is accepted") };
        assert!(error.to_string().contains(part), "{task}: {error}");
    }
}
