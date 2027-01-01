//! Both forms of a rope: a tendon with a greatest length, which is only a limit between two
//! points, and a chain of small bodies, which bends and can touch things.

use std::f64::consts::TAU;
use std::fmt::Write;

use rustaerial_dynamics::{Workspace, motion, step};
use rustaerial_format::Loader;
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{Model, Stages, State};

const GRAVITY: f64 = 9.81;
const LENGTH: f64 = 1.0;
const LOAD: f64 = 0.2;
const LINKS: usize = 10;

#[derive(Clone, Copy, Debug)]
enum Form {
    /// A tendon from the ceiling to a ring, and one from there to the load.
    Tendon,
    Chain,
}

/// A load of 0.2 kg that hangs 1 m below the ceiling. Something on the way to it is `ratio` times
/// lighter: a ring in the middle between two tendons, or each link of the chain. `limit` is about
/// the tendons.
fn rope(form: Form, ratio: Option<f64>, limit: &str, options: &str) -> Model<f64> {
    let mut text = format!("<mujoco><option gravity='0 0 -{GRAVITY}' {options}/><worldbody>");
    match (form, ratio) {
        (Form::Tendon, ratio) => {
            text += "<site name='ceiling'/>";
            let mut path = "<site site='ceiling'/><site site='load'/>".to_owned();
            if let Some(ratio) = ratio {
                let light = LOAD / ratio;
                write!(
                    text,
                    "<body name='ring' pos='0 0 -{}'><freejoint/>
                       <geom size='0.01' mass='{light}' contype='0' conaffinity='0'/>
                       <site name='ring'/></body>",
                    LENGTH / 2.0
                )
                .unwrap();
                path = format!(
                    "<site site='ceiling'/><site site='ring'/></spatial>
                     <spatial range='0 0.5' {limit}><site site='ring'/><site site='load'/>"
                );
            }
            let first = if ratio.is_some() { LENGTH / 2.0 } else { LENGTH };
            write!(
                text,
                "<body name='load' pos='0 0 -{LENGTH}'><freejoint/>
                   <geom size='0.04' mass='{LOAD}'/><site name='load'/></body></worldbody>
                 <tendon><spatial range='0 {first}' {limit}>{path}</spatial></tendon></mujoco>"
            )
            .unwrap();
        }
        (Form::Chain, ratio) => {
            // Without a ratio the whole rope has 2 % of the mass of the load, which makes the
            // period 0.2 % shorter.
            #[allow(clippy::cast_precision_loss, reason = "a small number")]
            let count = LINKS as f64;
            let (own, mass) = (LENGTH / count, LOAD / ratio.unwrap_or(500.0));
            // So little that a link comes to rest in some hundredths of a second. Without any,
            // links that are jerked swing forever.
            let damping = 0.03 * mass;
            for link in 0..LINKS {
                let down = if link == 0 { 0.0 } else { own };
                write!(
                    text,
                    "<body pos='0 0 -{down}'><joint type='ball' damping='{damping}'/>
                     <geom type='capsule' fromto='0 0 0 0 0 -{own}' size='0.002' mass='{mass}'
                       contype='0' conaffinity='0'/>"
                )
                .unwrap();
            }
            write!(
                text,
                "<body name='load' pos='0 0 -{own}'><geom size='0.001' mass='{LOAD}'/></body>"
            )
            .unwrap();
            text += &"</body>".repeat(LINKS);
            text += "</worldbody></mujoco>";
        }
    }
    let loaded = Loader::new().load_text(&text, "rope.xml");
    loaded.unwrap_or_else(|error| panic!("{error}\n{text}")).model
}

/// The whole rope straight, at this angle from the vertical.
fn raised(form: Form, model: &Model<f64>, angle: f64) -> State<f64> {
    let mut state = State::new(model);
    let turn = Quat::from_rotation_vector(Vec3::new(0.0, angle, 0.0)).normalized();
    match form {
        Form::Tendon => {
            for position in state.positions.chunks_mut(7) {
                let place = turn.rotate(Vec3::new(position[0], position[1], position[2]));
                position[..3].copy_from_slice(&place.to_array());
            }
        }
        Form::Chain => {
            state.positions[..4].copy_from_slice(&[turn.w, turn.x, turn.y, turn.z]);
        }
    }
    state
}

struct Flight {
    model: Model<f64>,
    state: State<f64>,
    workspace: Workspace<f64>,
}

impl Flight {
    fn new(model: Model<f64>, state: State<f64>) -> Self {
        let workspace = Workspace::new(&model);
        Self { model, state, workspace }
    }

    /// Where the load is. `None` after numbers that are not finite.
    fn step(&mut self) -> Option<Vec3<f64>> {
        let Self { model, state, workspace } = self;
        step(model, &Stages::new(), state, workspace).ok()?;
        self.load()
    }

    fn load(&mut self) -> Option<Vec3<f64>> {
        motion(&self.model, &self.state, &mut self.workspace).ok()?;
        self.workspace.bodies().last().map(|body| body.pose.position)
    }
}

/// The time of one swing, and how far the load came from the ceiling at most. `None` if the
/// motion did not last for ten swings.
fn swing(form: Form, model: Model<f64>, angle: f64) -> Option<(f64, f64)> {
    let timestep = model.options().timestep;
    let state = raised(form, &model, angle);
    let mut flight = Flight::new(model, state);
    let mut last = flight.load()?;
    let (mut farthest, mut passed) = (0.0_f64, Vec::new());
    let mut number = 0.0;
    while number * timestep < 25.0 {
        let now = flight.step()?;
        farthest = farthest.max(now.norm());
        if last.x > 0.0 && now.x <= 0.0 {
            passed.push((number + last.x / (last.x - now.x)) * timestep);
        }
        last = now;
        number += 1.0;
        if passed.len() == 11 {
            return Some(((passed[10] - passed[0]) / 10.0, farthest));
        }
    }
    None
}

/// Of a small heavy load, for a small angle, with the first two terms for a larger one.
fn closed_form(angle: f64) -> f64 {
    let wider = 1.0 + angle.powi(2) / 16.0 + 11.0 * angle.powi(4) / 3072.0;
    TAU * (LENGTH / GRAVITY).sqrt() * wider
}

/// The requirement: within 0.5 percent, for both forms and all integrators.
#[test]
fn a_load_swings_as_long_as_the_closed_form_says() {
    for form in [Form::Tendon, Form::Chain] {
        for integrator in ["Euler", "RK4", "implicit", "implicitfast"] {
            for angle in [0.1, 0.5] {
                let model = rope(form, None, "", &format!("integrator='{integrator}'"));
                let (period, farthest) = swing(form, model, angle).unwrap();
                let error = period / closed_form(angle) - 1.0;
                println!("{form:?} {integrator} {angle}: {:.3} %, {farthest:.5} m", 100.0 * error);
                assert!(error.abs() < 0.005, "{form:?} {integrator} {angle}: {error}");
                // The limit is a stiff spring that gives way by 0.4 mm under the load, and up to
                // twice as much when the load drops into it at the start.
                assert!(farthest < 1.002 * LENGTH, "{form:?} {integrator} {angle}: {farthest}");
            }
        }
    }
}

/// The load half a metre below the ceiling, with a rope that is slack.
fn lifted(form: Form, options: &str) -> Flight {
    let model = rope(form, None, "", options);
    let mut state = State::new(&model);
    match form {
        Form::Tendon => state.positions[2] = -LENGTH / 2.0,
        Form::Chain => {
            // A zigzag: each link is 60 degrees from the vertical, to the other side than the one
            // before.
            for (link, turn) in state.positions.chunks_mut(4).enumerate() {
                let angle = match link {
                    0 => TAU / 6.0,
                    _ if link % 2 == 1 => -TAU / 3.0,
                    _ => TAU / 3.0,
                };
                turn.copy_from_slice(&[(angle / 2.0).cos(), 0.0, (angle / 2.0).sin(), 0.0]);
            }
        }
    }
    let mut flight = Flight::new(model, state);
    let begin = flight.load().unwrap();
    assert!((begin.z + LENGTH / 2.0).abs() < 1e-9 && begin.x.abs() < 1e-9, "{begin:?}");
    flight
}

/// A rope only pulls, so the load falls as if nothing held it.
#[test]
fn a_slack_rope_does_nothing() {
    // The links of a chain have mass, turn fast and hang on the load. With an integrator of first
    // order and steps of 0.2 ms, the load is 2 percent behind.
    for (form, options, most) in
        [(Form::Tendon, "", 1e-12), (Form::Chain, "timestep='0.0002'", 1e-4)]
    {
        let mut flight = lifted(form, &format!("integrator='RK4' {options}"));
        let timestep = flight.model.options().timestep;
        let (mut worst, mut time) = (0.0_f64, 0.0);
        loop {
            time += timestep;
            let fallen = GRAVITY * time * time / 2.0;
            // The last tenth is for the jerk.
            if fallen > 0.9 * LENGTH / 2.0 {
                break;
            }
            let now = flight.step().unwrap();
            worst = worst.max((-LENGTH / 2.0 - now.z - fallen).abs() / fallen);
        }
        println!("{form:?}: {worst:e} beside the free fall");
        assert!(worst < most, "{form:?}: {worst:e}");
    }
}

/// The rope holds the load when it is straight, and gives it no energy.
#[test]
fn a_rope_that_gets_straight_catches_the_load() {
    // The jerk pulls the links of a chain more than ten times as hard as the load alone, so they
    // need shorter steps than a chain that only carries.
    for (form, options) in [(Form::Tendon, ""), (Form::Chain, "timestep='0.0002'")] {
        let mut flight = lifted(form, &format!("integrator='implicitfast' {options}"));
        let steps = 4.0 / flight.model.options().timestep;
        let (mut lowest, mut highest, mut number) = (0.0_f64, -LENGTH, 0.0);
        while number < steps {
            let now = flight.step().unwrap();
            number += 1.0;
            lowest = lowest.min(now.z);
            highest = highest.max(now.z);
        }
        let end = flight.load().unwrap();
        println!("{form:?}: between {lowest:.4} m and {highest:.4} m, in the end at {end:?}");
        // The limit of the tendon is a spring, which gives way to the falling load by 2 cm.
        assert!(lowest > -1.03 * LENGTH, "{form:?}: {lowest}");
        assert!(highest < -0.999 * LENGTH / 2.0, "{form:?}: {highest}");
        assert!(end.norm() < 1.001 * LENGTH && end.z < -0.9 * LENGTH, "{form:?}: {end:?}");
    }
}

/// How much lighter than the load something in the rope can be, so that the load still swings ten
/// times and the rope gets at most 1 percent longer. The next of these ratios is too much.
///
/// A limit is a stiff spring whose force follows from the lightest thing that it moves, as in
/// MuJoCo, so a tendon gets longer in proportion to the ratio, and `solreflimit` makes it harder.
/// A chain keeps its length, but light links between heavy things swing fast, and a step has to be
/// shorter than that.
#[test]
fn heavy_loads_hang_on_light_ropes() {
    let hard = "solreflimit='0.004 1'";
    for (form, timestep, limit, [works, fails]) in [
        (Form::Tendon, 0.002, "", [20.0, 50.0]),
        (Form::Tendon, 0.002, hard, [200.0, 1000.0]),
        (Form::Chain, 0.002, "", [500.0, 5000.0]),
        (Form::Chain, 0.0005, "", [5000.0, 50_000.0]),
    ] {
        for integrator in ["Euler", "RK4", "implicit", "implicitfast"] {
            let options = format!("integrator='{integrator}' timestep='{timestep}'");
            let lasts = |ratio| {
                let model = rope(form, Some(ratio), limit, &options);
                let found = swing(form, model, 0.3);
                println!("{form:?} {options} {limit} {ratio}: {found:?}");
                found.is_some_and(|(_, farthest)| farthest < 1.01 * LENGTH)
            };
            assert!(lasts(works), "{form:?} {options} {limit}");
            assert!(!lasts(fails), "{form:?} {options} {limit}");
        }
    }
}
