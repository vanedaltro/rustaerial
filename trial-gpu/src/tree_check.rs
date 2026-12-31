//! Differences between the tree on the GPU and on the CPU in 32 and 64 bit, and its speed.

use std::sync::Arc;

use rustaerial::Simulation;
use rustaerial::dynamics::{Workspace, motion};
use rustaerial::math::{Quat, Random, Real, SpatialForce, Vec3};
use rustaerial::model::{
    BatchState, BodyHandle, BodySpec, Integrator, JointKind, JointSpec, MassProperties, Model,
    ModelBuilder, State, Target,
};
use serde_json::{Map, Value, json};

use crate::Fault;
use crate::batch::{Compiled, GpuBatch, Rhythm, Tuning};
use crate::compare::{LIMIT, give_controls, nudge, rearranged, summary, widen};
use crate::gpu::Gpu;
use crate::machine;
use crate::speed::{self, Times};
use crate::tree::{self, Solver, Way};

/// How different the starts of copies are, in both directions for each number.
#[derive(Clone, Copy, Debug)]
pub struct Spread {
    /// Of the free body, in m/s and rad/s for each axis.
    pub speed: f64,
    pub rate: f64,
    /// Of each hinge, in rad and rad/s.
    pub angle: f64,
    pub hinge_rate: f64,
    /// Thrusts are the weight times 1 plus or minus this.
    pub thrust: f64,
    /// Where servos are sent, in rad.
    pub target: f64,
    /// Forces of the user in N, on each body and, a tenth of it, along each velocity.
    pub force: f64,
}

/// Flight while the arms work.
pub const FLIGHT: Spread = Spread {
    speed: 3.0,
    rate: 1.0,
    angle: 0.5,
    hinge_rate: 1.0,
    thrust: 0.15,
    target: 0.7,
    force: 0.0,
};
/// Tumbling, with arms in any position and pushes on every body.
pub const WILD: Spread = Spread {
    speed: 10.0,
    rate: 10.0,
    angle: std::f64::consts::PI,
    hinge_rate: 10.0,
    thrust: 1.0,
    target: 1.5,
    force: 0.5,
};

fn between(random: &mut Random, size: f64) -> f64 {
    (random.uniform::<f64>() * 2.0 - 1.0) * size
}

/// The start of a copy, drawn in 64 bit and then rounded.
pub fn start<T: Real>(model: &Model<T>, copy: u32, spread: Spread) -> State<T> {
    let mut state = State::new(model);
    let mut random = Random::new(2026, copy, 0, 3);
    let n = T::from_f64;
    for at in 0..3 {
        state.positions[at] = n(between(&mut random, 2.0));
        state.velocities[at] = n(between(&mut random, spread.speed));
        state.velocities[at + 3] = n(between(&mut random, spread.rate));
    }
    let mut turn = || between(&mut random, 0.4);
    let attitude = Quat::from_rotation_vector(Vec3::new(turn(), turn(), turn()));
    for (to, value) in state.positions[3..7].iter_mut().zip(attitude.to_array()) {
        *to = n(value);
    }
    for angle in &mut state.positions[7..] {
        *angle = n(between(&mut random, spread.angle));
    }
    for rate in &mut state.velocities[6..] {
        *rate = n(between(&mut random, spread.hinge_rate));
    }
    for mass in &mut state.masses[1..] {
        let scale = n(1.0 + between(&mut random, 0.2));
        mass.mass *= scale;
        mass.principal = mass.principal * scale;
    }
    if spread.force > 0.0 {
        let mut vector = |size| {
            let mut one = || n(between(&mut random, size));
            Vec3::new(one(), one(), one())
        };
        for force in &mut state.body_forces[1..] {
            *force = SpatialForce::new(vector(spread.force * 0.02), vector(spread.force));
        }
        for force in &mut state.joint_forces {
            *force = n(between(&mut random, spread.force * 0.1));
        }
    }
    set_controls(model, &mut state, copy, 0, spread);
    state
}

/// New control values, as a policy would give them for decision number `decision`.
fn set_controls<T: Real>(
    model: &Model<T>,
    state: &mut State<T>,
    copy: u32,
    decision: u32,
    spread: Spread,
) {
    let mut random = Random::new(2026, copy, u64::from(decision), 4);
    let is_thrust = |target: &Target<T>| matches!(target, Target::Site(_));
    let thrusts = model.actuators().iter().filter(|actuator| is_thrust(&actuator.target)).count();
    let mass: f64 = state.masses[1..].iter().map(|mass| mass.mass.to_f64()).sum();
    let share = mass * 9.81 / thrusts.max(1) as f64;
    for (control, actuator) in state.controls.iter_mut().zip(model.actuators()) {
        *control = T::from_f64(if is_thrust(&actuator.target) {
            share * (1.0 + between(&mut random, spread.thrust))
        } else {
            between(&mut random, spread.target)
        });
    }
}

/// All copies on the CPU.
pub fn simulation<T: Real>(
    model: &Arc<Model<T>>,
    copies: usize,
    threads: usize,
    spread: Spread,
) -> Result<Simulation<T>, Fault> {
    let mut simulation = Simulation::new(Arc::clone(model), copies)?.with_threads(threads)?;
    for copy in 0..copies {
        simulation.states_mut().store(copy, &start(model, copy as u32, spread))?;
    }
    Ok(simulation)
}

/// Quantities that are compared, with their units. The first two must stay within the limit.
const NAMES: [&str; 7] = [
    "position of the free body m",
    "farthest origin of any body m",
    "attitude rad",
    "largest hinge angle rad",
    "velocity m/s",
    "rate rad/s",
    "largest hinge rate rad/s",
];

/// The differences in [`NAMES`] between two states, both in 64 bit.
fn differences(
    model: &Model<f64>,
    workspace: &mut Workspace<f64>,
    a: &State<f64>,
    b: &State<f64>,
) -> Result<[f64; 7], Fault> {
    let far =
        |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt();
    let most =
        |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    // q and -q are the same attitude. For small angles the distance is half of the angle.
    let (p, q) = (&a.positions, &b.positions);
    let minus: Vec<f64> = p[3..7].iter().map(|value| -value).collect();
    let turn = 2.0 * far(&p[3..7], &q[3..7]).min(far(&minus, &q[3..7]));
    let mut places = |state: &State<f64>| -> Result<Vec<Vec3<f64>>, Fault> {
        motion(model, state, workspace)?;
        Ok(workspace.bodies().iter().map(|body| body.pose.position).collect())
    };
    let (here, there) = (places(a)?, places(b)?);
    let farthest = here.iter().zip(&there).map(|(a, b)| (*a - *b).norm()).fold(0.0, f64::max);
    let (v, w) = (&a.velocities, &b.velocities);
    Ok([
        far(&p[..3], &q[..3]),
        farthest,
        turn,
        most(&p[7..], &q[7..]),
        far(&v[..3], &w[..3]),
        far(&v[3..6], &w[3..6]),
        most(&v[6..], &w[6..]),
    ])
}

/// What to fly, and how often all copies get new controls.
#[derive(Clone, Copy, Debug)]
pub struct Flight {
    pub copies: usize,
    pub steps: u32,
    pub steps_per_decision: u32,
    pub spread: Spread,
}

/// Flies the same starts on the GPU and on the CPU in both number types.
pub fn flights(
    gpu: &Gpu,
    builder: &ModelBuilder,
    tuning: Tuning,
    way: Way,
    flight: Flight,
) -> Result<Value, Fault> {
    let Flight { copies, steps, steps_per_decision, spread } = flight;
    let (small, large) = (Arc::new(builder.build::<f32>()?), Arc::new(builder.build::<f64>()?));
    let threads = std::thread::available_parallelism()?.get();
    let mut cpu = simulation(&small, copies, threads, spread)?;
    let mut exact = simulation(&large, copies, threads, spread)?;
    // All start from the same numbers, those in 32 bit: the start is not what is compared.
    let (mut state, mut wide) = (State::new(&small), State::new(&large));
    for copy in 0..copies {
        cpu.states().load(copy, &mut state)?;
        exact.states().load(copy, &mut wide)?;
        widen_all(&state, &mut wide);
        exact.states_mut().store(copy, &wide)?;
    }
    let mut nudged = simulation(&small, copies, threads, spread)?;
    nudge(&small, nudged.states_mut())?;
    let compiled = Compiled::new(gpu, tree::kernel_in(&small, tuning, way)?)?;
    let batch = GpuBatch::new(gpu, &compiled, copies)?;
    let width = compiled.kernel.layout.batch_width(copies);
    let mut states = rearranged(&small, cpu.states(), width)?;
    let (mut decision, mut left, mut failures) = (0, steps, 0);
    while left > 0 {
        let now = left.min(steps_per_decision);
        batch.upload(&states)?;
        batch.step(now, Rhythm::default())?;
        let (_, failed) = batch.download(&mut states, small.options().timestep.to_f64())?;
        failures = failures.max(failed.len());
        cpu.step(now as usize)?;
        nudged.step(now as usize)?;
        exact.step(now as usize)?;
        left -= now;
        decision += 1;
        if left == 0 {
            break;
        }
        for copy in 0..copies {
            // Only the masses of the state count for the controls, and they never change.
            states.load(copy, &mut state)?;
            set_controls(&small, &mut state, copy as u32, decision, spread);
            states.store(copy, &state)?;
            give_controls(cpu.states_mut(), copy, &state.controls)?;
            give_controls(nudged.states_mut(), copy, &state.controls)?;
            give_controls(exact.states_mut(), copy, &state.controls)?;
        }
    }
    let mut result = table(&large, &states, cpu.states(), nudged.states(), exact.states())?;
    let own = json!({
        "copies": copies,
        "steps": steps,
        "failures_gpu": failures,
        "failures_cpu32": cpu.failures().count(),
        "failures_cpu64": exact.failures().count(),
    });
    if let (Value::Object(result), Value::Object(own)) = (&mut result, own) {
        result.extend(own);
    }
    Ok(result)
}

/// All numbers of a state in 32 bit, in one of 64 bit that has the forces of the user too.
fn widen_all(from: &State<f32>, to: &mut State<f64>) {
    widen(from, to);
    for (to, from) in to.joint_forces.iter_mut().zip(&from.joint_forces) {
        *to = f64::from(*from);
    }
    for (to, from) in to.body_forces.iter_mut().zip(&from.body_forces) {
        *to = SpatialForce::new(from.angular.cast(), from.linear.cast());
    }
}

/// Differences between the results, over all copies.
fn table(
    model: &Model<f64>,
    gpu: &BatchState<f32>,
    cpu: &BatchState<f32>,
    nudged: &BatchState<f32>,
    exact: &BatchState<f64>,
) -> Result<Value, Fault> {
    let mut workspace = Workspace::new(model);
    let mut kinds: [[Vec<f64>; 4]; 7] = Default::default();
    let widened = |states: &BatchState<f32>, copy: usize| -> Result<State<f64>, Fault> {
        let mut wide = State::new(model);
        let view = states.copy(copy).ok_or("no such copy")?;
        for (to, from) in wide.positions.iter_mut().zip(view.positions().iter()) {
            *to = f64::from(from);
        }
        for (to, from) in wide.velocities.iter_mut().zip(view.velocities().iter()) {
            *to = f64::from(from);
        }
        Ok(wide)
    };
    for copy in 0..gpu.copies() {
        let (small, other) = (widened(gpu, copy)?, widened(cpu, copy)?);
        if gpu.steps()[copy] != cpu.steps()[copy] {
            return Err(format!("copy {copy} made another number of steps").into());
        }
        let mut wide = State::new(model);
        exact.load(copy, &mut wide)?;
        let third = widened(nudged, copy)?;
        let pairs = [(&small, &other), (&small, &wide), (&other, &wide), (&other, &third)];
        for (pair, (a, b)) in pairs.into_iter().enumerate() {
            for (kind, value) in differences(model, &mut workspace, a, b)?.into_iter().enumerate() {
                kinds[kind][pair].push(value);
            }
        }
    }
    let most = |values: &[f64]| values.iter().copied().fold(0.0, f64::max);
    let (base, any) = (most(&kinds[0][0]), most(&kinds[1][0]));
    let within = kinds[1][0].iter().filter(|value| **value <= LIMIT).count();
    let mut rows = Map::new();
    for (name, [to_32, to_64, between, itself]) in NAMES.into_iter().zip(kinds) {
        rows.insert(
            name.into(),
            json!({
                "gpu_to_cpu32": summary(to_32),
                "gpu_to_cpu64": summary(to_64),
                "cpu32_to_cpu64": summary(between),
                "cpu32_to_itself_nudged": summary(itself),
            }),
        );
    }
    Ok(json!({
        "max_position_difference_m": base,
        "max_difference_of_any_body_m": any,
        "within_1e-4_m": base <= LIMIT,
        "all_bodies_within_1e-4_m": any <= LIMIT,
        "copies_with_all_bodies_within_1e-4_m": within,
        "differences": rows,
    }))
}

/// Models that each have one part more, for finding out which part of the shader is wrong.
pub fn parts(integrator: Integrator) -> Result<Vec<(&'static str, ModelBuilder)>, Fault> {
    let hinge = |axis: [f64; 3], anchor: [f64; 3]| JointSpec {
        axis: Vec3::from_array(axis),
        anchor: Vec3::from_array(anchor),
        ..JointSpec::default()
    };
    // Centres, axes and attitudes that are all different, so that a mistake shows.
    let part = |at: f64, joints: Vec<JointSpec>| BodySpec {
        position: Vec3::new(0.1 + 0.02 * at, -0.03 * at, 0.05),
        attitude: Quat::from_rotation_vector(Vec3::new(0.3 * at, 0.2, -0.4)),
        mass: MassProperties {
            mass: 0.1 + 0.05 * at,
            center: Vec3::new(0.03, -0.01 * at, 0.02),
            principal: Vec3::new(2e-4, 3e-4, 4e-4),
            attitude: Quat::from_rotation_vector(Vec3::new(0.1, 0.5 * at, -0.2)),
        },
        joints,
        ..BodySpec::default()
    };
    let new = || {
        let mut builder = ModelBuilder::new();
        builder.options.integrator = integrator;
        let free = JointSpec { kind: JointKind::Free, ..JointSpec::default() };
        let mut base = part(1.0, vec![free]);
        base.mass.mass = 1.5;
        base.mass.principal = Vec3::new(0.01, 0.013, 0.02);
        let base = builder.add_body(BodyHandle::WORLD, base);
        (builder, base)
    };
    let (mut one, base) = new();
    one.add_body(base, part(1.0, vec![hinge([0.0, 0.0, 1.0], [0.0; 3])]));
    let (mut chain, mut last) = new();
    for (at, axis) in [[0.0, 1.0, 0.2], [1.0, 0.0, 0.0], [0.3, -0.5, 0.8]].into_iter().enumerate() {
        last = chain.add_body(last, part(at as f64, vec![hinge(axis, [-0.02, 0.01, 0.03])]));
    }
    let mut branches = chain.clone();
    let mut fixed = chain.clone();
    let handles: Vec<_> = chain.bodies().map(|(handle, _)| handle).collect();
    for (at, parent) in [handles[1], handles[1], handles[0], handles[2]].into_iter().enumerate() {
        let hinge = hinge([0.1 * at as f64, 1.0, 0.0], [0.01, 0.0, -0.02]);
        branches.add_body(parent, part(at as f64, vec![hinge]));
    }
    let plate = fixed.add_body(handles[1], part(2.0, vec![]));
    let rod = fixed.add_body(plate, part(1.0, vec![hinge([1.0, 1.0, 0.0], [0.0; 3])]));
    fixed.add_body(rod, part(0.0, vec![]));
    let mut springs = branches.clone();
    for handle in springs.bodies().map(|(handle, _)| handle).skip(1).collect::<Vec<_>>() {
        for joint in &mut springs.body_mut(handle).ok_or("it was added")?.joints {
            joint.stiffness = 0.3;
            joint.spring_reference = 0.4;
            joint.reference = 0.2;
            joint.damping = 0.02;
            joint.armature = 1e-3;
        }
    }
    Ok(vec![
        ("one hinge", one),
        ("chain of three", chain),
        ("branches", branches),
        ("fixed bodies between", fixed),
        ("springs, damping, armature", springs),
        ("tree of 10 of the benchmarks", tree::chains(integrator, 3, 3)),
        ("drone with arms", tree::drone_with_arms(integrator)?),
    ])
}

/// Every part of the tree for one step, then motions of 1 s, with both integrators and solvers.
pub fn verify(gpu: &Gpu, copies: usize) -> Result<Value, Fault> {
    let mut results = Map::new();
    let tuning = Tuning::default();
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        for solver in [Solver::Articulated, Solver::Composite] {
            let way = Way { solver, ..Way::USUAL };
            let mut rows = Map::new();
            for (name, builder) in parts(integrator)? {
                let fly = |steps, spread| {
                    let flight = Flight { copies, steps, steps_per_decision: 10, spread };
                    flights(gpu, &builder, tuning, way, flight)
                };
                rows.insert(
                    name.into(),
                    json!({
                        "one step": fly(1, WILD)?,
                        "flight of 1 s": fly(500, FLIGHT)?,
                        "wild flight of 1 s": fly(500, WILD)?,
                    }),
                );
            }
            results.insert(format!("{integrator:?}, {solver:?}"), rows.into());
        }
    }
    Ok(results.into())
}

/// How the differences grow with the speed of the hinges and with the mass of the arms.
pub fn accuracy(gpu: &Gpu, copies: usize) -> Result<Value, Fault> {
    let drone = tree::drone_with_arms(Integrator::Euler)?;
    let mut rows = Vec::new();
    let mut fly = |what: &str, factor: f64, builder: &ModelBuilder, spread| -> Result<(), Fault> {
        for solver in [Solver::Articulated, Solver::Composite] {
            let way = Way { solver, ..Way::USUAL };
            for steps in [1, 50, 500] {
                let flight = Flight { copies, steps, steps_per_decision: 10, spread };
                let result = flights(gpu, builder, Tuning::default(), way, flight)?;
                rows.push(json!({
                    what: factor, "solver": format!("{solver:?}"), "steps": steps,
                    "result": result,
                }));
            }
        }
        Ok(())
    };
    for rate in [0.0, 1.0, 3.0, 10.0, 30.0] {
        let spread = Spread { rate, hinge_rate: rate, ..FLIGHT };
        fly("rad/s of body and hinges", rate, &drone, spread)?;
    }
    for factor in [0.01, 0.1, 1.0, 10.0, 100.0] {
        let mut builder = drone.clone();
        scale_arms(&mut builder, factor);
        fly("mass of all but the chassis, times", factor, &builder, FLIGHT)?;
    }
    Ok(rows.into())
}

/// Multiplies the mass of all bodies but the first with a factor.
pub fn scale_arms(builder: &mut ModelBuilder, factor: f64) {
    for handle in builder.bodies().map(|(handle, _)| handle).skip(1).collect::<Vec<_>>() {
        if let Some(body) = builder.body_mut(handle) {
            body.mass.mass *= factor;
            body.mass.principal = body.mass.principal * factor;
        }
    }
}

/// Tries layouts, solvers and rhythms with one number of copies.
pub fn settings(gpu: &Gpu, copies: usize, rounds: usize) -> Result<Value, Fault> {
    let model = Arc::new(tree::drone_with_arms(Integrator::Euler)?.build::<f32>()?);
    let starts = simulation(&model, copies, 1, FLIGHT)?;
    let (usual, rhythm) = (Tuning::default(), Rhythm::default());
    let mut tried: Vec<(String, Tuning, Way, Rhythm)> = Vec::new();
    for way in Way::ALL {
        tried.push((format!("{way:?}"), usual, way, rhythm));
    }
    for width in [Some(1), Some(8), Some(64)] {
        for steps in [1, 50] {
            let rhythm = Rhythm { steps_per_dispatch: steps, ..rhythm };
            let tuning = Tuning { width, ..usual };
            tried.push((
                format!("{width:?} in a block, {steps} steps"),
                tuning,
                Way::USUAL,
                rhythm,
            ));
        }
    }
    for steps in [1, 10] {
        let rhythm = Rhythm { steps_per_dispatch: steps, ..rhythm };
        tried.push((format!("all in a block, {steps} steps"), usual, Way::USUAL, rhythm));
    }
    for group in [16, 32, 128, 256] {
        tried.push((format!("work group {group}"), Tuning { group, ..usual }, Way::USUAL, rhythm));
    }
    let guarded = Tuning { guards: crate::batch::Guards::ALL, ..usual };
    tried.push(("all guards of wgpu".into(), guarded, Way::USUAL, rhythm));
    let mut kernels = Vec::new();
    for (_, tuning, way, _) in &tried {
        kernels.push(Compiled::new(gpu, tree::kernel_in(&model, *tuning, *way)?)?);
    }
    let mut batches = Vec::new();
    for kernel in &kernels {
        let width = kernel.kernel.layout.batch_width(copies);
        let start = rearranged(&model, starts.states(), width)?;
        batches.push((GpuBatch::new(gpu, kernel, copies)?, start, Times::default()));
    }
    let steps = 100;
    for round in 0..=rounds {
        for ((batch, start, times), (.., rhythm)) in batches.iter_mut().zip(&tried) {
            batch.upload(start)?;
            let time = batch.step(steps, *rhythm)?;
            if round > 0 {
                times.add(time.wall.as_secs_f64() * 1e9 / (f64::from(steps) * copies as f64));
            }
        }
    }
    let rows: Vec<Value> = tried
        .iter()
        .zip(&batches)
        .zip(&kernels)
        .map(|(((name, ..), (.., times)), kernel)| {
            let compiled = kernel.time.as_secs_f64() * 1e3;
            json!({ "setting": name, "ns_per_step": times.json(), "compiled_ms": compiled })
        })
        .collect();
    Ok(json!({ "copies": copies, "steps": steps, "rows": rows, "load_at_end": machine::load() }))
}

/// How the time of a step grows with the number of bodies, for both solvers.
pub fn sizes(gpu: &Gpu, copies: usize, rounds: usize) -> Result<Value, Fault> {
    let mut rows = Vec::new();
    for chains in 1..=6 {
        let model = Arc::new(tree::chains(Integrator::Euler, chains, 3).build::<f32>()?);
        let starts = simulation(&model, copies, 1, FLIGHT)?;
        for solver in [Solver::Articulated, Solver::Composite] {
            let way = Way { solver, ..Way::USUAL };
            let tuning = Tuning { group: 128, ..Tuning::default() };
            let kernel = Compiled::new(gpu, tree::kernel_in(&model, tuning, way)?)?;
            let batch = GpuBatch::new(gpu, &kernel, copies)?;
            let start = rearranged(&model, starts.states(), copies)?;
            let mut times = Times::default();
            for round in 0..=rounds {
                batch.upload(&start)?;
                let time = batch.step(100, Rhythm::default())?;
                if round > 0 {
                    times.add(time.wall.as_secs_f64() * 1e9 / (100.0 * copies as f64));
                }
            }
            let bodies = model.bodies().len() - 1;
            rows.push(json!({
                "bodies": bodies,
                "solver": format!("{solver:?}"),
                "private_bytes": tree::private_bytes(bodies, 0, solver),
                "ns_per_step": times.json(),
            }));
        }
    }
    Ok(json!({ "copies": copies, "rows": rows, "load_at_end": machine::load() }))
}

/// The tree against all CPU cores. `copies` are for the drone with Euler, and those of them from
/// 1,024 to 16,384 for the others, which are only there to compare.
pub fn speed(gpu: &Gpu, copies: &[usize], rounds: usize) -> Result<Value, Fault> {
    let few: Vec<usize> =
        copies.iter().copied().filter(|copies| (1024..=16384).contains(copies)).collect();
    // Among the best sizes of work groups, with 32 and 64 (`settings`).
    let tuning = Tuning { group: 128, ..Tuning::default() };
    let rhythm = Rhythm::default();
    let mut results = Map::new();
    for (name, builder, copies) in [
        ("drone with arms, euler", tree::drone_with_arms(Integrator::Euler)?, copies),
        ("drone with arms, implicit", tree::drone_with_arms(Integrator::ImplicitFast)?, &few),
        ("tree of 10 of the benchmarks", tree::chains(Integrator::Euler, 3, 3), &few),
    ] {
        let compile = speed::compilation(gpu, &builder.build()?, tree::kernel)?;
        let steps =
            speed::against_cpu(gpu, &builder, tree::kernel, tuning, rhythm, copies, rounds)?;
        results.insert(name.into(), json!({ "compilation": compile, "against_cpu": steps }));
    }
    Ok(results.into())
}
