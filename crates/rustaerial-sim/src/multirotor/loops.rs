//! The controllers that fly a vehicle.
//!
//! Each level uses the one below it:
//!
//! ```text
//! position -> velocity -> attitude and thrust -> turn rates and thrust -> rotors
//! ```
//!
//! Every loop answers an error in proportion, with a gain in 1/s: how much of the error is
//! gone per second. Mass and inertia turn that into forces and torques, so the gains mean the
//! same for a small and a large vehicle. The innermost gain follows from how fast the rotors
//! react, and each loop outside is a fixed factor slower than the one inside it.
//!
//! The loops for turn rates and velocity also learn what the model does not know, such as a
//! weak motor or wind. An observer (D. G. Luenberger, "Observing the State of a Linear
//! System", *IEEE Transactions on Military Electronics* 8(2), 1964) calculates how the vehicle
//! would move by the thrusts that its rotors give at their present speeds, which speed
//! controllers of motors tell a real vehicle too. It takes a lasting difference for an
//! acceleration from outside. Unlike an integral of the error, it learns nothing wrong while
//! the rotors are at their limits or a command has just changed.
//!
//! What the controllers use of the state is true: position, attitude, velocity and turn rate.
//! They know the vehicle as the model has it, not what differs in a copy.

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{Controller, State};

use super::{Airframe, Lifter, Vehicle};

/// More rotors than this need no controller of ours.
pub(super) const MOST_ROTORS: usize = 32;

/// How much slower each loop is than the one inside it. Below about 3 they disturb each
/// other.
const ATTITUDE_PER_RATE: f64 = 1.0 / 4.0;
const VELOCITY_PER_ATTITUDE: f64 = 1.0 / 3.0;
const POSITION_PER_VELOCITY: f64 = 1.0 / 3.0;
/// The observers are this much slower than the loop that they help.
const OBSERVER_PER_LOOP: f64 = 0.5;
/// Rotors are told to do this much more than the change that is wanted, until they have done
/// it. That divides their delay by one more than this.
const LEAD: f64 = 1.0;
/// The gain about z, in parts of one over the time by which rotors work against it. At 1 no loop
/// can hold it.
const AGAINST: f64 = 0.3;
/// The same for a gain that somebody gives.
const MOST_AGAINST: f64 = 0.5;

/// What a vehicle should do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Goal<T> {
    /// A thrust along its z axis in N, and a torque about its axes in N m.
    Forces {
        /// The thrust.
        thrust: T,
        /// The torque.
        torque: Vec3<T>,
    },
    /// Turn about its own axes.
    Rates {
        /// The thrust in weights: 1 carries the vehicle.
        thrust: T,
        /// How fast, in rad/s.
        rates: Vec3<T>,
    },
    /// Lean over.
    Attitude {
        /// The thrust in weights.
        thrust: T,
        /// About its x axis, in rad.
        roll: T,
        /// About its y axis, in rad.
        pitch: T,
        /// How fast its heading changes, in rad/s.
        heading_rate: T,
    },
    /// Move.
    Velocity {
        /// In world axes, in m/s.
        velocity: Vec3<T>,
        /// How fast its heading changes, in rad/s.
        heading_rate: T,
    },
    /// Go to a place.
    Position {
        /// The place in the world, in m.
        position: Vec3<T>,
        /// The heading there, in rad.
        heading: T,
    },
}

/// The settings of all loops. Gains are in 1/s.
#[derive(Clone, Debug)]
pub struct Loops<T> {
    /// The gravity, in m/s².
    pub gravity: T,
    /// The controllers work once in this many engine steps.
    pub every: u64,
    /// The time between, in s.
    pub period: T,
    /// The gain of the turn rates about x and y.
    pub rate_gain: T,
    /// The gain of the turn rate about z.
    pub yaw_gain: T,
    /// The gain of the attitude.
    pub attitude_gain: T,
    /// The gain of the velocity.
    pub velocity_gain: T,
    /// The gain of the position.
    pub position_gain: T,
    /// The fastest turn about each axis that outer loops ask for, in rad/s.
    pub most_rate: Vec3<T>,
    /// The tangent of the largest tilt that the velocity loop asks for.
    pub most_slope: T,
    /// The highest speed along each axis that the position loop asks for, in m/s.
    pub most_speed: Vec3<T>,
}

/// The period of a controller that should work at this rate, in engine steps.
#[must_use]
pub fn steps_of(rate: f64, timestep: f64) -> u64 {
    // A rate that a person wrote as a whole number of steps stays one after rounding.
    let every = (1.0 / (rate * timestep) * (1.0 + 1e-9)).floor().max(1.0);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
    {
        every as u64
    }
}

/// The gain for the turn rates that fits all of these vehicles, of which the slowest decides.
#[must_use]
pub fn default_rate_gain<T: Real>(frames: &[Airframe<T>], period: f64) -> f64 {
    // With a first-order delay `d` the loop overshoots by 4 % at a gain of 1 / (2 d).
    let lag = |frame: &Airframe<T>| frame.lag.to_f64() / (1.0 + LEAD) + period;
    let gains = frames.iter().map(|frame| 1.0 / (2.0 * lag(frame)));
    round(gains.fold(f64::INFINITY, f64::min).min(30.0))
}

/// The gain for the turn rate about z, when that of the others is this. The torque about z is
/// small, and the loop asks for all of it at an error of 0.5 rad/s.
#[must_use]
pub fn default_yaw_gain<T: Real>(frames: &[Airframe<T>], rate_gain: f64) -> f64 {
    let gains = frames.iter().map(|frame| {
        let strong = frame.most_yaw_torque.to_f64() / frame.inertia.to_mat3().z.z.to_f64() / 0.5;
        let lead = frame.yaw_lead.to_f64();
        // What turns the wrong way first must be small beside the turn that follows.
        if lead < 0.0 { strong.min(AGAINST / -lead) } else { strong }
    });
    round(gains.fold(f64::INFINITY, f64::min).min(rate_gain))
}

/// The highest gain for the turn rate about z with which the vehicle does not begin to swing. It is
/// infinite unless its rotors are tilted so that they work against the turn at first.
#[must_use]
pub fn most_yaw_gain<T: Real>(frame: &Airframe<T>) -> f64 {
    let lead = frame.yaw_lead.to_f64();
    if lead < 0.0 { MOST_AGAINST / -lead } else { f64::INFINITY }
}

/// The gain for the attitude above a loop for the turn rates with this gain.
#[must_use]
pub fn default_attitude_gain(rate_gain: f64) -> f64 {
    round(rate_gain * ATTITUDE_PER_RATE)
}

/// The gain for the velocity above a loop for the attitude with this gain.
#[must_use]
pub fn default_velocity_gain(attitude_gain: f64) -> f64 {
    round(attitude_gain * VELOCITY_PER_ATTITUDE)
}

/// The gain for the position above a loop for the velocity with this gain.
#[must_use]
pub fn default_position_gain(velocity_gain: f64) -> f64 {
    round(velocity_gain * POSITION_PER_VELOCITY)
}

/// Three digits, because nobody wants to read more of a default. It stays above zero.
fn round(value: f64) -> f64 {
    let value = value.max(1e-3);
    let scale = 10.0_f64.powf(value.log10().floor() - 2.0);
    let rounded = (value / scale).round() * scale;
    // Without the digits that the last multiplication leaves.
    (rounded * 1e6).round() / 1e6
}

/// How many numbers the controllers remember of a vehicle. They are zero at the start.
pub const MEMORY: usize = Controller::MEMORY;

/// What the controllers remember of a vehicle.
#[derive(Clone, Copy)]
struct Memory<T> {
    turn: Observer<T>,
    motion: Observer<T>,
    /// The turning momentum of all rotors about z.
    momentum: T,
    /// The turning acceleration about z that the rotors give now.
    turning: T,
    /// The torque about z that the air has to give to the rotors.
    drag: T,
    /// The part of the last torque about z that the rotors could give.
    yaw: T,
    /// Zero at the start.
    has_begun: T,
}

/// Learns the part of an acceleration that nobody ordered.
#[derive(Clone, Copy)]
struct Observer<T> {
    /// The velocity that it expects.
    velocity: Vec3<T>,
    extra: Vec3<T>,
}

impl<T: Real> Observer<T> {
    /// Compares the measured velocity with the expected one, which comes from what was given
    /// in the period before. Both of its poles are at `-speed`.
    fn update(&mut self, measured: Vec3<T>, given: Vec3<T>, speed: Vec3<T>, period: T) {
        self.velocity += (given + self.extra) * period;
        let error = measured - self.velocity;
        self.velocity += error.component_mul(speed) * (T::TWO * period);
        self.extra += error.component_mul(speed.component_mul(speed)) * period;
    }
}

impl<T: Real> Memory<T> {
    fn read(numbers: &[T]) -> Self {
        let vector = |at: usize| Vec3::new(numbers[at], numbers[at + 1], numbers[at + 2]);
        Self {
            turn: Observer { velocity: vector(0), extra: vector(3) },
            motion: Observer { velocity: vector(6), extra: vector(9) },
            momentum: numbers[12],
            turning: numbers[13],
            drag: numbers[14],
            yaw: numbers[15],
            has_begun: numbers[16],
        }
    }

    fn write(&self, numbers: &mut [T]) {
        let Self { turn, motion, .. } = self;
        let vectors = [turn.velocity, turn.extra, motion.velocity, motion.extra];
        for (at, vector) in vectors.iter().enumerate() {
            numbers[3 * at..][..3].copy_from_slice(&vector.to_array());
        }
        numbers[12..].copy_from_slice(&[
            self.momentum,
            self.turning,
            self.drag,
            self.yaw,
            self.has_begun,
        ]);
    }
}

/// A vehicle at one moment.
struct Now<'a, T> {
    frame: &'a Airframe<T>,
    vehicle: &'a Vehicle,
    state: &'a State<T>,
}

impl<T: Real> Now<'_, T> {
    fn attitude(&self) -> Quat<T> {
        self.vehicle.attitude(self.state)
    }

    fn velocity(&self) -> Vec3<T> {
        self.vehicle.velocity(self.state)
    }

    fn turn_rate(&self) -> Vec3<T> {
        self.vehicle.turn_rate(self.state)
    }

    /// Its z axis, in world axes.
    fn up(&self) -> Vec3<T> {
        self.attitude().rotate(Vec3::new(T::ZERO, T::ZERO, T::ONE))
    }
}

impl<T: Real> Loops<T> {
    /// Whether the controllers work at the start of this step.
    #[must_use]
    pub fn is_due(&self, steps: u64) -> bool {
        // An episode begins with a multiple of 2^32 steps.
        (steps & 0xffff_ffff).is_multiple_of(self.every)
    }

    /// Gives the control values of the rotors that bring a vehicle nearer to its goal: calls
    /// `give` once for each rotor, with its place among the actuators of the vehicle. `memory`
    /// has [`MEMORY`] numbers.
    pub fn fly(
        &self,
        frame: &Airframe<T>,
        vehicle: &Vehicle,
        state: &State<T>,
        goal: &Goal<T>,
        memory: &mut [T],
        mut give: impl FnMut(usize, T),
    ) {
        if let Goal::Forces { thrust, torque } = *goal {
            let mut thrusts = [T::ZERO; MOST_ROTORS];
            let thrusts = &mut thrusts[..frame.rotors.len()];
            frame.mix(thrust, torque, thrusts);
            for (rotor, thrust) in frame.rotors.iter().zip(thrusts) {
                give(rotor.slot, rotor.control(*thrust));
            }
            return;
        }
        let now = Now { frame, vehicle, state };
        let mut remembered = Memory::read(memory);
        if remembered.has_begun == T::ZERO {
            remembered.has_begun = T::ONE;
            remembered.yaw = T::ONE;
            remembered.turn.velocity = now.turn_rate();
            remembered.motion.velocity = now.velocity();
            let add = |sum, rotor: &Lifter<T>| {
                sum + rotor.momentum * rotor.thrust(now.state, now.vehicle).sqrt()
            };
            remembered.momentum = frame.rotors.iter().fold(T::ZERO, add);
        }
        let (rates, thrust) = self.wanted(&now, goal, &mut remembered);
        self.turn_with(&now, rates, thrust, &mut remembered, give);
        remembered.write(memory);
    }

    /// The turn rates and the thrust along z, in weights, that lead to a goal.
    fn wanted(&self, now: &Now<'_, T>, goal: &Goal<T>, memory: &mut Memory<T>) -> (Vec3<T>, T) {
        match *goal {
            // This needs no turn rates: see `fly`.
            Goal::Forces { thrust, .. } => (Vec3::ZERO, thrust),
            Goal::Rates { thrust, rates } => (rates, thrust),
            Goal::Attitude { thrust, roll, pitch, heading_rate } => {
                let turn = |x, y, z, angle| Quat::from_axis_angle(Vec3::new(x, y, z), angle);
                let (zero, one) = (T::ZERO, T::ONE);
                let level = turn(zero, zero, one, heading(now.attitude()));
                let tilted = level * turn(zero, one, zero, pitch) * turn(one, zero, zero, roll);
                let up = tilted.rotate(Vec3::new(zero, zero, one));
                (self.turn_to(now, up, heading_rate), thrust)
            }
            Goal::Velocity { velocity, heading_rate } => {
                self.move_with(now, velocity, heading_rate, memory)
            }
            Goal::Position { position, heading: wanted } => {
                let velocity = (position - now.vehicle.position(now.state)) * self.position_gain;
                let velocity = Vec3::new(
                    within(velocity.x, self.most_speed.x),
                    within(velocity.y, self.most_speed.y),
                    within(velocity.z, self.most_speed.z),
                );
                let mut turn = wanted - heading(now.attitude());
                // The short way round.
                turn = turn - T::TWO * T::PI * (turn / (T::TWO * T::PI) + T::HALF).floor();
                let mut gain = self.velocity_gain;
                if now.frame.yaw_lead < T::ZERO {
                    // The loop inside this one is slower than usual.
                    let slow = self.yaw_gain * T::from_f64(ATTITUDE_PER_RATE);
                    gain = gain.select_less(slow, gain, slow);
                }
                let rate = within(turn * gain, self.most_rate.z);
                self.move_with(now, velocity, rate, memory)
            }
        }
    }

    /// The velocity loop.
    fn move_with(
        &self,
        now: &Now<'_, T>,
        wanted: Vec3<T>,
        heading_rate: T,
        memory: &mut Memory<T>,
    ) -> (Vec3<T>, T) {
        let (velocity, vertical) = (now.velocity(), Vec3::new(T::ZERO, T::ZERO, T::ONE));
        let frame = now.frame;
        let lift = |sum, rotor: &Lifter<T>| sum + rotor.up * rotor.thrust(now.state, now.vehicle);
        let acceleration = frame.rotors.iter().fold(T::ZERO, lift) / frame.mass;
        let given = now.up() * acceleration - vertical * self.gravity;
        let speed = Vec3::splat(self.velocity_gain * T::from_f64(OBSERVER_PER_LOOP));
        memory.motion.update(velocity, given, speed, self.period);
        let pull = (wanted - velocity) * self.velocity_gain - memory.motion.extra;
        // In weights, with what carries the vehicle.
        let mut force = pull * (T::ONE / self.gravity) + vertical;
        // Some thrust is needed to turn at all.
        let least = T::from_f64(0.3);
        force.z = force.z.select_less(least, least, force.z);
        let side = (force.x * force.x + force.y * force.y).sqrt();
        let most = force.z * self.most_slope;
        if side > most {
            (force.x, force.y) = (force.x * most / side, force.y * most / side);
        }
        let up = now.up();
        let thrust = force.dot(up);
        (self.turn_to(now, force, heading_rate), thrust.select_less(T::ZERO, T::ZERO, thrust))
    }

    /// The attitude loop: turns the z axis of the vehicle to `up` the shortest way, whatever
    /// the heading is, and changes the heading at this rate.
    fn turn_to(&self, now: &Now<'_, T>, up: Vec3<T>, heading_rate: T) -> Vec3<T> {
        let attitude = now.attitude();
        let up = attitude.inverse_rotate(up);
        // z cross up, which has no part along z.
        let side = (up.x * up.x + up.y * up.y).sqrt();
        let angle = side.atan2(up.z);
        let (x, y) = if side > T::ZERO {
            (-up.y / side, up.x / side)
        } else {
            // Straight up needs no turn, and straight down one about any axis.
            (T::ONE, T::ZERO)
        };
        let vertical = attitude.inverse_rotate(Vec3::new(T::ZERO, T::ZERO, heading_rate));
        let rate = angle * self.attitude_gain;
        Vec3::new(
            within(x * rate + vertical.x, self.most_rate.x),
            within(y * rate + vertical.y, self.most_rate.y),
            within(vertical.z, self.most_rate.z),
        )
    }

    /// The loop for the turn rates, and the rotors.
    fn turn_with(
        &self,
        now: &Now<'_, T>,
        wanted: Vec3<T>,
        thrust: T,
        memory: &mut Memory<T>,
        mut give: impl FnMut(usize, T),
    ) {
        let frame = now.frame;
        let rate = now.turn_rate();
        let gains = Vec3::new(self.rate_gain, self.rate_gain, self.yaw_gain);
        let speeds = gains * T::from_f64(OBSERVER_PER_LOOP);
        let gyroscopic = rate.cross(frame.inertia * rate);
        // Until the rotors have done what they are told now, they can lose only so much thrust.
        let time = frame.lag + self.period;
        let mut least = [T::ZERO; MOST_ROTORS];
        let (mut turned, mut momentum) = (Vec3::ZERO, T::ZERO);
        for (rotor, least) in frame.rotors.iter().zip(&mut least) {
            let thrust = rotor.thrust(now.state, now.vehicle);
            turned += rotor.acceleration * thrust;
            momentum += rotor.momentum * thrust.sqrt();
            *least = rotor.least(thrust, time);
        }
        // About z the inertia of the rotors matters more than the air, so what they were told is
        // the best guess. Only at their limits what they do counts: the air, and the change of
        // their own speeds. So it is where both are against each other, and the loop is slow enough
        // to wait for the rotors.
        let is_against = frame.yaw_lead < T::ZERO;
        if is_against || memory.yaw < T::ONE {
            let change = (momentum - memory.momentum) / self.period;
            memory.turning = turned.z - frame.inverse.zz * change;
        }
        memory.momentum = momentum;
        let given = turned - frame.inverse * gyroscopic;
        let given = Vec3::new(given.x, given.y, memory.turning);
        memory.turn.update(rate, given, speeds, self.period);
        let mut wanted = gains.component_mul(wanted - rate);
        wanted.z = within(wanted.z, frame.most_yaw_torque * frame.inverse.zz);
        let wanted = wanted - memory.turn.extra;
        // The part of a change that the rotors make in one period. If that is most of it, more
        // than the change would only shake them.
        let part = T::ONE - (-self.period / (frame.lag + T::from_f64(1e-6))).exp();
        let (lead, room) = (T::from_f64(LEAD), T::ONE / part - T::ONE);
        let mut change = wanted + (wanted - given) * lead.select_less(room, lead, room);
        if is_against {
            // To hurry would turn it further the wrong way first.
            change.z = wanted.z;
        }
        let mut torque = frame.inertia * change + gyroscopic;
        // Rotors that gain speed for a torque about z give the rest of it at once.
        let yaw_lead = frame.yaw_lead.select_less(T::ZERO, T::ZERO, frame.yaw_lead);
        memory.drag += (torque.z - memory.drag) * (self.period / (yaw_lead + self.period));
        torque.z = memory.drag;
        let mut thrusts = [T::ZERO; MOST_ROTORS];
        let thrusts = &mut thrusts[..frame.rotors.len()];
        let weight = frame.mass * self.gravity;
        let given = frame.mix(thrust * weight, torque, thrusts);
        frame.balance(&least, thrusts);
        // The rotors follow with their delay. What they cannot give is not remembered.
        memory.turning += (wanted.z * given.yaw - memory.turning) * part;
        memory.drag *= given.yaw;
        memory.yaw = given.yaw;
        for (rotor, thrust) in frame.rotors.iter().zip(thrusts) {
            give(rotor.slot, rotor.control(*thrust));
        }
    }
}

/// Turns world axes into those that point where the vehicle does, but level: only the
/// heading is left. A vehicle that points straight up or down has the heading zero.
#[must_use]
pub fn heading<T: Real>(attitude: Quat<T>) -> T {
    let forward = attitude.rotate(Vec3::new(T::ONE, T::ZERO, T::ZERO));
    forward.y.atan2(forward.x)
}

/// The number that is nearest to `value` from `-most` to `most`.
fn within<T: Real>(value: T, most: T) -> T {
    let value = value.select_less(-most, -most, value);
    most.select_less(value, most, value)
}
