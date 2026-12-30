//! Runs our engine and reads signals from its results.

use std::sync::Arc;

use rustaerial_dynamics::{Workspace, forward};
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{BodyMotion, JointKind, Model, Stages, State};
use rustaerial_sim::Simulation;

use crate::attitude;

/// One moment of a run.
#[derive(Clone, Debug)]
pub struct Moment {
    pub state: State<f64>,
    /// The motion of every body that follows from the state, by body number.
    pub bodies: Vec<BodyMotion<f64>>,
    /// The force of every actuator, before its gear.
    pub forces: Vec<f64>,
}

/// The signature of [`run`], so that tests can use something simpler.
pub type Engine = fn(&Arc<Model<f64>>, &State<f64>, &[u64]) -> Result<Vec<Moment>, String>;

/// Steps one copy of `model` from `start` with all its options, and returns the
/// moments after so many steps. The numbers of `steps` increase, and the first
/// can be 0.
pub fn run(
    model: &Arc<Model<f64>>,
    start: &State<f64>,
    steps: &[u64],
) -> Result<Vec<Moment>, String> {
    let mut simulation = Simulation::new(Arc::clone(model), 1).map_err(|e| e.to_string())?;
    simulation.states_mut().store(0, start).map_err(|e| e.to_string())?;
    let mut workspace = Workspace::new(model);
    let mut done = 0;
    let mut moments = Vec::new();
    for &count in steps {
        let more = count.checked_sub(done).ok_or("the steps must increase")?;
        let more = usize::try_from(more).map_err(|e| e.to_string())?;
        simulation.step(more).map_err(|e| e.to_string())?;
        if let Some(failure) = simulation.failures().next() {
            return Err(failure.to_string());
        }
        done = count;
        let mut state = start.clone();
        simulation.states().load(0, &mut state).map_err(|e| e.to_string())?;
        // The simulation gives no motion of bodies, only the state.
        forward(model, &Stages::new(), &state, &mut workspace).map_err(|e| e.to_string())?;
        let forces = (0..model.actuators().len())
            .map(|number| workspace.actuator(number).map_or(0.0, |motion| motion.force))
            .collect();
        moments.push(Moment { state, bodies: workspace.bodies().to_vec(), forces });
    }
    Ok(moments)
}

/// The number of steps up to each of the times.
pub fn step_counts(times: &[f64], timestep: f64) -> Result<Vec<u64>, String> {
    times
        .iter()
        .map(|&time| {
            let steps = (time / timestep).round();
            // MuJoCo adds up the time, which rounds. This is far below a step.
            if steps < 0.0 || steps > 1e12 || (steps * timestep - time).abs() > 1e-6 * timestep {
                return Err(format!("t = {time} s is not a whole number of {timestep} s steps"));
            }
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "a whole number from 0 to 1e12"
            )]
            let steps = steps as u64;
            Ok(steps)
        })
        .collect()
}

/// Something that can be read from a moment. `conformance/README.md` lists them.
#[derive(Clone, Copy, Debug)]
pub enum Reading {
    /// Kinetic and potential energy, with that of the springs.
    Energy,
    /// Position of a body's origin along a world axis.
    Position(usize, usize),
    /// Attitude of a body in the world.
    Attitude(usize),
    /// Velocity of a body's origin along a world axis.
    Velocity(usize, usize),
    /// Angular velocity of a body about one of its own axes.
    AngularVelocity(usize, usize),
    /// Position number of a hinge or slide joint.
    JointPosition(usize),
    /// Velocity number of a hinge or slide joint.
    JointVelocity(usize),
    /// Force of an actuator, before its gear.
    Force(usize),
    /// Activation number of an actuator.
    Activation(usize),
    /// How fast a rotor turns.
    RotorSpeed(usize),
    /// The charge that was taken from a battery.
    Charge(usize),
}

impl Reading {
    /// Finds what `signal` names in the model.
    pub fn parse(signal: &str, model: &Model<f64>) -> Result<Self, String> {
        if signal == "energy" {
            return Ok(Self::Energy);
        }
        let (name, quantity) = signal.rsplit_once('.').unwrap_or(("", signal));
        if matches!(quantity, "position" | "velocity") {
            let joint = model
                .joint_named(name)
                .map(|number| &model.joints()[number])
                .ok_or_else(|| format!("signal `{signal}`: the model has no joint `{name}`"))?;
            if !matches!(joint.kind, JointKind::Hinge | JointKind::Slide) {
                return Err(format!("signal `{signal}` needs a hinge or slide joint"));
            }
            return Ok(match quantity {
                "position" => Self::JointPosition(joint.position),
                _ => Self::JointVelocity(joint.velocity),
            });
        }
        if matches!(quantity, "force" | "activation") {
            let number = model
                .actuator_named(name)
                .ok_or_else(|| format!("signal `{signal}`: the model has no actuator `{name}`"))?;
            if quantity == "force" {
                return Ok(Self::Force(number));
            }
            let activation = model.actuators()[number].activation;
            return activation
                .map(Self::Activation)
                .ok_or_else(|| format!("signal `{signal}`: this actuator has no activation"));
        }
        if quantity == "speed" {
            return model
                .rotor_named(name)
                .map(Self::RotorSpeed)
                .ok_or_else(|| format!("signal `{signal}`: the model has no rotor `{name}`"));
        }
        if quantity == "charge" {
            return model
                .battery_named(name)
                .map(Self::Charge)
                .ok_or_else(|| format!("signal `{signal}`: the model has no battery `{name}`"));
        }
        let body = model
            .body_named(name)
            .ok_or_else(|| format!("signal `{signal}`: the model has no body `{name}`"))?;
        Ok(match quantity {
            "x" => Self::Position(body, 0),
            "y" => Self::Position(body, 1),
            "z" => Self::Position(body, 2),
            "attitude" => Self::Attitude(body),
            "vx" => Self::Velocity(body, 0),
            "vy" => Self::Velocity(body, 1),
            "vz" => Self::Velocity(body, 2),
            "wx" => Self::AngularVelocity(body, 0),
            "wy" => Self::AngularVelocity(body, 1),
            "wz" => Self::AngularVelocity(body, 2),
            _ => return Err(format!("signal `{signal}`: nothing is called `{quantity}`")),
        })
    }

    /// One value for each of [`attitude::columns`].
    pub fn read(self, model: &Model<f64>, moment: &Moment) -> Vec<f64> {
        let state = &moment.state;
        let motion = |body: usize| &moment.bodies[body];
        let value = match self {
            Self::Energy => energy(model, moment),
            Self::Position(body, axis) => motion(body).pose.position.to_array()[axis],
            Self::Attitude(body) => {
                return Quat::from_matrix(motion(body).pose.rotation).to_array().to_vec();
            }
            Self::Velocity(body, axis) => {
                let motion = motion(body);
                (motion.pose.rotation * motion.velocity.linear).to_array()[axis]
            }
            Self::AngularVelocity(body, axis) => motion(body).velocity.angular.to_array()[axis],
            Self::JointPosition(number) => state.positions[number],
            Self::JointVelocity(number) => state.velocities[number],
            Self::Force(number) => moment.forces[number],
            Self::Activation(number) => state.activations[number],
            Self::RotorSpeed(number) => state.rotors[number].speed,
            Self::Charge(number) => state.batteries[number].charge_used,
        };
        vec![value]
    }
}

/// The columns of `signals`, with a value for each moment.
pub fn read(
    model: &Model<f64>,
    signals: &[(String, Reading)],
    moments: &[Moment],
) -> Vec<(String, Vec<f64>)> {
    let mut result = Vec::new();
    for (signal, reading) in signals {
        let rows: Vec<Vec<f64>> =
            moments.iter().map(|moment| reading.read(model, moment)).collect();
        for (index, column) in attitude::columns(signal).into_iter().enumerate() {
            result.push((column, rows.iter().map(|row| row[index]).collect()));
        }
    }
    result
}

/// The energy as `MuJoCo` defines it: motion with armature, gravity, springs.
fn energy(model: &Model<f64>, moment: &Moment) -> f64 {
    let Moment { state, bodies, .. } = moment;
    let gravity = model.options().gravity;
    let mut sum = 0.0;
    for (motion, mass) in bodies.iter().zip(&state.masses).skip(1) {
        sum += 0.5 * motion.velocity.dot(mass.rigid_inertia() * motion.velocity);
        sum -= mass.mass * gravity.dot(motion.pose.point_to_parent(mass.center));
    }
    for joint in model.joints() {
        let velocities = &state.velocities[joint.velocity..][..joint.kind.velocities()];
        sum += 0.5 * joint.armature * velocities.iter().map(|v| v * v).sum::<f64>();
        let now = &state.positions[joint.position..];
        let rest = &model.spring_positions()[joint.position..];
        let stretch = match joint.kind {
            JointKind::Free => {
                let moved = vector(now) - vector(rest);
                moved.dot(moved) + turned(&rest[3..], &now[3..])
            }
            JointKind::Ball => turned(rest, now),
            JointKind::Hinge | JointKind::Slide => (now[0] - rest[0]).powi(2),
        };
        sum += 0.5 * joint.stiffness * stretch;
    }
    sum
}

fn vector(values: &[f64]) -> Vec3<f64> {
    Vec3::new(values[0], values[1], values[2])
}

/// The square of the angle between two attitudes.
fn turned(rest: &[f64], now: &[f64]) -> f64 {
    let quaternion = |q: &[f64]| Quat::new(q[0], q[1], q[2], q[3]);
    let turn = (quaternion(rest).conjugate() * quaternion(now)).rotation_vector();
    turn.dot(turn)
}

#[cfg(test)]
mod tests {
    use rustaerial_math::{Frame, SpatialMotion};
    use rustaerial_model::{
        ActuatorSpec, BodyHandle, BodySpec, Dynamics, JointSpec, MassProperties, ModelBuilder,
    };

    use super::*;

    #[test]
    fn times_must_be_whole_steps() {
        assert_eq!(step_counts(&[0.0, 0.002, 0.3], 0.002).unwrap(), [0, 1, 150]);
        // As added up by MuJoCo.
        let sum = (0..1000).fold(0.0, |sum, _| sum + 0.001);
        assert_ne!(sum, 1.0);
        assert_eq!(step_counts(&[sum], 0.001).unwrap(), [1000]);
        for time in [0.003, -0.002, 1e300] {
            assert!(step_counts(&[time], 0.002).unwrap_err().contains("whole number"), "{time}");
        }
    }

    /// Two bodies in the world: one on a free joint with a spring, one on a ball,
    /// a slide and with armature.
    fn example() -> (Model<f64>, Moment) {
        let mass = MassProperties {
            mass: 2.0,
            center: Vec3::new(0.5, 0.0, 0.0),
            principal: Vec3::new(1.0, 1.0, 1.0),
            attitude: Quat::IDENTITY,
        };
        let joint = |name: &str, kind, stiffness, armature| JointSpec {
            name: name.into(),
            kind,
            stiffness,
            armature,
            ..Default::default()
        };
        let mut builder = ModelBuilder::new();
        builder.options.gravity = Vec3::new(0.0, 0.0, -10.0);
        for (name, joints) in [
            ("a", vec![joint("float", JointKind::Free, 3.0, 0.0)]),
            (
                "b",
                vec![
                    JointSpec {
                        spring_reference: 0.5,
                        ..joint("rail", JointKind::Slide, 8.0, 0.25)
                    },
                    joint("socket", JointKind::Ball, 5.0, 0.0),
                ],
            ),
        ] {
            let body = BodySpec { name: name.into(), mass, joints, ..Default::default() };
            builder.add_body(BodyHandle::WORLD, body);
        }
        for (name, dynamics) in [("pull", Dynamics::None), ("push", Dynamics::Integrator)] {
            let name = name.into();
            builder.add_actuator(ActuatorSpec { name, dynamics, ..Default::default() });
        }
        let model = builder.build().unwrap();
        let mut state = State::new(&model);
        state.activations[0] = 0.5;
        // `a` is turned by 90 degrees about z and stands at (0, 2, 1).
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let quarter = [half, 0.0, 0.0, half];
        state.positions[..3].copy_from_slice(&[0.0, 2.0, 1.0]);
        state.positions[3..7].copy_from_slice(&quarter);
        state.positions[7] = 1.5;
        // The other sign is the same attitude.
        state.positions[8..].copy_from_slice(&quarter.map(|v| -v));
        state.velocities[6] = 4.0;
        let turn = Quat::from_array(quarter);
        let moving = SpatialMotion::new(Vec3::new(0.0, 0.0, 3.0), Vec3::new(1.0, 0.0, 0.0));
        let bodies = vec![
            BodyMotion::default(),
            BodyMotion { pose: Frame::new(turn, Vec3::new(0.0, 2.0, 1.0)), velocity: moving },
            BodyMotion { pose: Frame::new(turn, Vec3::ZERO), velocity: SpatialMotion::ZERO },
        ];
        (model, Moment { state, bodies, forces: vec![0.0, -6.0] })
    }

    #[test]
    fn signals_are_read_in_the_documented_axes() {
        let (model, moment) = example();
        let half = std::f64::consts::FRAC_1_SQRT_2;
        for (signal, expected) in [
            ("a.x", vec![0.0]),
            ("a.y", vec![2.0]),
            ("a.z", vec![1.0]),
            ("a.attitude", vec![half, 0.0, 0.0, half]),
            // Forward in body axes is y in the world.
            ("a.vx", vec![0.0]),
            ("a.vy", vec![1.0]),
            ("a.wz", vec![3.0]),
            ("rail.position", vec![1.5]),
            ("rail.velocity", vec![4.0]),
            ("push.force", vec![-6.0]),
            ("push.activation", vec![0.5]),
        ] {
            let found = Reading::parse(signal, &model).unwrap().read(&model, &moment);
            assert_eq!(found.len(), expected.len(), "{signal}");
            for (found, expected) in found.iter().zip(&expected) {
                assert!((found - expected).abs() < 1e-15, "{signal}: {found}");
            }
        }
        for (signal, message) in [
            ("c.x", "no body `c`"),
            ("x", "no body ``"),
            ("a.position", "no joint `a`"),
            ("float.position", "needs a hinge or slide joint"),
            ("a.weight", "nothing is called `weight`"),
            ("a.speed", "no rotor `a`"),
            ("a.charge", "no battery `a`"),
            ("rail.force", "no actuator `rail`"),
            ("pull.activation", "this actuator has no activation"),
        ] {
            let error = Reading::parse(signal, &model).unwrap_err();
            assert!(error.contains(message), "{error}");
        }
    }

    #[test]
    fn energy_counts_motion_gravity_springs_and_armature() {
        let (model, moment) = example();
        let quarter = std::f64::consts::FRAC_PI_2.powi(2);
        // The centre of `a` moves with 1 along its x and 3 * 0.5 along its y.
        let motion = 0.5 * 2.0 * (1.0 + 1.5 * 1.5) + 0.5 * 1.0 * 9.0;
        let gravity = 2.0 * 10.0 * 1.0;
        let springs = 0.5 * 3.0 * (4.0 + 1.0 + quarter) + 0.5 * 8.0 * 1.0 + 0.5 * 5.0 * quarter;
        let armature = 0.5 * 0.25 * 16.0;
        let expected = motion + gravity + springs + armature;
        assert!((energy(&model, &moment) - expected).abs() < 1e-13);
    }
}
