//! A drone that takes a box and puts it down elsewhere, with a simple controller: a list of
//! places to go to, one after the other, and a speed in proportion to the way that is left.

use std::path::Path;
use std::sync::Arc;

use rustaerial_dynamics::{Workspace, motion};
use rustaerial_env::{Pilot, TermSpec, Value};
use rustaerial_format::load_file;
use rustaerial_math::Vec3;
use rustaerial_model::{Model, State};
use rustaerial_sim::Simulation;

/// What makes one drone different from another one.
#[derive(Clone, Copy, Debug)]
pub struct Carrier {
    /// The file with the model, in the folder `examples`.
    pub file: &'static str,
    /// The body that takes the box.
    pub tool: &'static str,
    /// Where on that body it does so.
    pub tip: Vec3<f64>,
    /// How high the tip is above the middle of the box when it takes it.
    pub above: f64,
    /// The last numbers of the action, which move the arm and the tool.
    pub tools: fn(bend: f64, holds: bool) -> Vec<f64>,
}

/// Three joints and two fingers.
pub const ARM: Carrier = Carrier {
    file: "arm_drone.xml",
    tool: "hand",
    tip: Vec3 { x: 0.0, y: 0.0, z: -0.05 },
    above: 0.0,
    tools: |bend, holds| {
        // The elbow bends twice as much to the other side, so the hand stays below the drone and
        // points down. An angle of 2.6 is the end of the range, which is 1 in an action.
        let arm = [bend, -2.0 * bend, bend].map(|angle| angle / 2.6);
        arm.into_iter().chain([if holds { -1.0 } else { 1.0 }]).collect()
    },
};

/// A suction cup on a spring. The drone aims 3 mm into the box, which is 8 cm high, so the cup
/// certainly touches it.
pub const SUCTION: Carrier = Carrier {
    file: "suction_drone.xml",
    tool: "cup",
    tip: Vec3 { x: 0.0, y: 0.0, z: -0.005 },
    above: 0.037,
    tools: |_, holds| vec![if holds { 1.0 } else { -1.0 }],
};

/// Times and places of a flight, in seconds and metres.
#[derive(Clone, Debug)]
pub struct Report {
    /// How far the box is from where it should be in the end.
    pub miss: f64,
    /// How fast the box still moves then.
    pub speed: f64,
    /// The greatest height of its middle.
    pub highest: f64,
    /// When the drone had put it down.
    pub seconds: f64,
}

/// One thing after the other.
#[derive(Clone, Copy, Debug)]
struct Stage {
    /// Where to bring the tip, or the box if it is held.
    to: Vec3<f64>,
    /// How far the arm is bent: 1.2 to fly and 0.5 to reach for something.
    bend: f64,
    holds: bool,
    /// How near is near enough, and for how long it has to be so.
    near: f64,
    wait: f64,
}

const FLY: f64 = 1.2;
const REACH: f64 = 0.5;
/// The speed in 1/s for each metre that is left, and the greatest one in m/s.
const GAIN: f64 = 1.5;
const FASTEST: f64 = 0.6;
/// How fast the arm bends, in rad/s.
const BENDING: f64 = 1.0;
/// Nothing takes longer than this.
const LIMIT: f64 = 60.0;

/// Takes the box of the model from where it is and puts it on the ground at `place`, given by x
/// and y. `watch` gets the time and the state before each step.
///
/// # Errors
///
/// Says why if the model cannot be used, or the drone is not done after a minute.
pub fn pick_and_place(
    examples: &Path,
    carrier: &Carrier,
    place: [f64; 2],
    mut watch: impl FnMut(f64, &State<f64>),
) -> Result<Report, Box<dyn std::error::Error>> {
    let model: Arc<Model<f64>> = Arc::new(load_file(examples.join(carrier.file))?.model);
    let body = |name: &str| {
        let found = (0..model.bodies().len()).find(|&body| model.body_name(body) == name);
        found.ok_or_else(|| format!("{} has no body '{name}'", carrier.file))
    };
    let (tool, load) = (body(carrier.tool)?, body("box")?);

    // The controller of the engine keeps a velocity. The heading stays as it is.
    let mut level = TermSpec::new("velocity");
    level.settings.insert("most_speed".into(), Value::List(vec![1.0.into(); 3]));
    level.settings.insert("tools".into(), true.into());
    let mut pilot = Pilot::new(Arc::clone(&model), &level, Some("chassis"))?;

    let mut simulation = Simulation::new(Arc::clone(&model), 1)?;
    let mut state = State::new(&model);
    let mut workspace = Workspace::new(&model);
    pilot.control(&mut state);
    simulation.states_mut().store(0, &state)?;
    simulation.settle_rotors()?;

    motion(&model, &state, &mut workspace)?;
    let start = workspace.bodies()[load].pose.position;
    let end = Vec3::new(place[0], place[1], start.z);
    let up = |height: f64| Vec3::new(0.0, 0.0, height);
    let stage = |to, bend, holds, near, wait| Stage { to, bend, holds, near, wait };
    let take = start + up(carrier.above);
    let stages = [
        stage(take + up(0.25), FLY, false, 0.01, 0.2),
        stage(take + up(0.10), REACH, false, 0.005, 0.5),
        stage(take, REACH, false, 0.005, 1.0),
        stage(start, REACH, true, 0.02, 0.4),
        stage(start + up(0.3), FLY, true, 0.02, 0.2),
        stage(end + up(0.3), FLY, true, 0.01, 0.2),
        stage(end + up(0.05), REACH, true, 0.005, 0.5),
        // It falls the last 2 mm, so the drone never pushes it into the ground.
        stage(end + up(0.002), REACH, true, 0.003, 0.3),
        stage(take + (end - start) + up(0.25), REACH, false, 0.02, 1.0),
    ];

    let timestep = model.options().timestep;
    let (mut now, mut waited, mut number, mut bend) = (0.0, 0.0, 0, 0.0_f64);
    let mut highest = start.z;
    while let Some(stage) = stages.get(number) {
        if now > LIMIT {
            return Err(format!("the drone is still busy with step {number}: {stage:?}").into());
        }
        simulation.states().load(0, &mut state)?;
        watch(now, &state);
        motion(&model, &state, &mut workspace)?;
        let bodies = workspace.bodies();
        let held = bodies[load].pose.position;
        highest = highest.max(held.z);
        let guided =
            if stage.holds { held } else { bodies[tool].pose.point_to_parent(carrier.tip) };

        let way = stage.to - guided;
        let speed = way * GAIN.min(FASTEST / way.norm().max(1e-9));
        bend += (stage.bend - bend).clamp(-BENDING * timestep, BENDING * timestep);
        let mut action = vec![speed.x, speed.y, speed.z, 0.0];
        action.extend((carrier.tools)(bend, stage.holds));
        pilot.set_action(&action)?;
        pilot.control(&mut state);
        simulation.states_mut().store(0, &state)?;
        simulation.step(1)?;

        now += timestep;
        waited = if way.norm() < stage.near { waited + timestep } else { 0.0 };
        if waited >= stage.wait {
            (number, waited) = (number + 1, 0.0);
        }
    }
    simulation.states().load(0, &mut state)?;
    motion(&model, &state, &mut workspace)?;
    let last = &workspace.bodies()[load];
    let miss = (last.pose.position - end).norm();
    Ok(Report { miss, speed: last.velocity.linear.norm(), highest, seconds: now })
}
