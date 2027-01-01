//! The action levels above single motors, with the controllers that carry them out.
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
//! They know the vehicle as the model has it, not what differs in an episode.

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{Range, Stages};

use crate::airframe::{Airframe, Lifter, heading};
use crate::registry::Action;
use crate::{EnvError, Field, Settings, Setup, View};

/// What an action is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Level {
    Rates,
    Attitude,
    Velocity,
    Position,
}

/// How many numbers of an action are about flying.
const FLYING: usize = 4;

/// More rotors than this need no controller of ours.
const MOST_ROTORS: usize = 32;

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

/// An actuator that lifts nothing, such as that of a gripper, which the action sets itself.
struct Tool<T> {
    /// Its place among the actuators of the vehicle.
    slot: usize,
    name: String,
    range: Range<T>,
}

pub(super) struct Flight<T> {
    level: Level,
    /// For each vehicle, if the action has numbers for them.
    tools: Vec<Vec<Tool<T>>>,
    frames: Vec<Airframe<T>>,
    gravity: T,
    /// Work once in this many engine steps, and the time between.
    every: u64,
    period: T,
    /// Of the turn rates: about x and y, and about z.
    rate_gain: T,
    yaw_gain: T,
    attitude_gain: T,
    velocity_gain: T,
    position_gain: T,
    /// What 1 means.
    most_thrust: T,
    most_rate: Vec3<T>,
    most_tilt: T,
    /// The tangent of the same.
    most_slope: T,
    most_speed: Vec3<T>,
    center: Vec3<T>,
    reach: Vec3<T>,
}

/// What the controllers remember of a vehicle, as the memory of the action term.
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
    /// Zero at the start of an episode.
    has_begun: T,
}

const MEMORY: usize = 17;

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

impl<T: Real> Flight<T> {
    pub fn new(settings: &mut Settings, setup: &Setup<T>, level: Level) -> Result<Self, EnvError> {
        let model = &setup.model;
        let stages = rustaerial_sim::with_model_stages(model, Stages::new());
        let gravity = model.options().gravity.norm().to_f64();
        if gravity == 0.0 {
            return Err(settings.error("needs gravity; use the action 'motor' without it"));
        }
        let mut frames = Vec::new();
        for vehicle in &setup.vehicles {
            let wrong = |problem| settings.error(format!("vehicle '{}': {problem}", vehicle.name));
            let frame = Airframe::new(model, &stages, vehicle, None).map_err(wrong)?;
            let weight = frame.mass.to_f64() * gravity;
            let lift = frame.most_thrust.to_f64();
            if lift <= weight {
                let problem = format!("its rotors lift {lift:.4} N, but it weighs {weight:.4} N");
                return Err(wrong(problem));
            }
            if frame.rotors.len() > MOST_ROTORS {
                return Err(wrong(format!("it has more than {MOST_ROTORS} rotors")));
            }
            frames.push(frame);
        }
        // One number holds for all vehicles, so the slowest decides.
        let least =
            |of: &dyn Fn(&Airframe<T>) -> f64| frames.iter().map(of).fold(f64::INFINITY, f64::min);

        let timestep = model.options().timestep.to_f64();
        let rate = settings.within("controller_rate", 500.0, [10.0, 1e6])?;
        // A rate that a person wrote as a whole number of steps stays one after rounding.
        let every = (1.0 / (rate * timestep) * (1.0 + 1e-9)).floor().max(1.0);
        let period = every * timestep;
        // With a first-order delay `d` the loop overshoots by 4 % at a gain of 1 / (2 d).
        let lag = |frame: &Airframe<T>| frame.lag.to_f64() / (1.0 + LEAD) + period;
        let gain = least(&|frame| 1.0 / (2.0 * lag(frame))).min(30.0);
        let rate_gain = round(gain);
        let rate_gain = settings.positive("rate_gain", rate_gain)?;
        // The torque about z is small. Its loop asks for all of it at an error of 0.5 rad/s.
        let yaw = least(&|frame| {
            frame.most_yaw_torque.to_f64() / frame.inertia.to_mat3().z.z.to_f64() / 0.5
        });
        let yaw_gain = settings.positive("yaw_gain", round(yaw.min(rate_gain)))?;
        let has_tools = settings.has("tools") && settings.flag("tools", false)?;
        let tools = if has_tools { tools(settings, setup, &frames)? } else { Vec::new() };
        let mut flight = Self {
            level,
            tools,
            gravity: T::from_f64(gravity),
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "it saturates"
            )]
            every: every as u64,
            period: T::from_f64(period),
            rate_gain: T::from_f64(rate_gain),
            yaw_gain: T::from_f64(yaw_gain),
            attitude_gain: T::ONE,
            velocity_gain: T::ONE,
            position_gain: T::ONE,
            most_thrust: T::ONE,
            most_rate: Vec3::ZERO,
            most_tilt: T::ONE,
            most_slope: T::ONE,
            most_speed: Vec3::ZERO,
            center: Vec3::ZERO,
            reach: Vec3::ZERO,
            frames: Vec::new(),
        };
        let fast = level == Level::Rates;
        let most_rate = if fast { [10.0, 10.0, 3.0] } else { [5.0, 5.0, 2.0] };
        flight.most_rate = sizes(settings, "most_rate", most_rate)?;
        if level <= Level::Attitude {
            let ratio =
                least(&|frame| frame.most_thrust.to_f64() / (frame.mass.to_f64() * gravity));
            let default = (ratio * 100.0).floor() / 100.0;
            let thrust = settings.number("most_thrust", default.max(1.0))?;
            if thrust <= 1.0 {
                return Err(settings.error("'most_thrust' is in weights and must be above 1"));
            }
            flight.most_thrust = T::from_f64(thrust);
        }
        if level >= Level::Attitude {
            let default = round(rate_gain * ATTITUDE_PER_RATE);
            let attitude_gain = settings.positive("attitude_gain", default)?;
            flight.attitude_gain = T::from_f64(attitude_gain);
            let most = if level == Level::Attitude { 1.5 } else { 1.4 };
            let tilt = settings.within("most_tilt", 0.6, [0.01, most])?;
            (flight.most_tilt, flight.most_slope) = (T::from_f64(tilt), T::from_f64(tilt.tan()));
            if level >= Level::Velocity {
                let default = round(attitude_gain * VELOCITY_PER_ATTITUDE);
                let velocity_gain = settings.positive("velocity_gain", default)?;
                flight.velocity_gain = T::from_f64(velocity_gain);
                flight.most_speed = sizes(settings, "most_speed", [3.0, 3.0, 2.0])?;
                if level == Level::Position {
                    let default = round(velocity_gain * POSITION_PER_VELOCITY);
                    flight.position_gain =
                        T::from_f64(settings.positive("position_gain", default)?);
                    let center = settings.numbers("center", [0.0, 0.0, 1.0])?;
                    flight.center = Vec3::from_array(center.map(T::from_f64));
                    flight.reach = sizes(settings, "reach", [2.0, 2.0, 1.0])?;
                }
            }
        }
        flight.frames = frames;
        Ok(flight)
    }

    /// The turn rates and the thrust along z, in weights, that the action asks for.
    fn wanted(&self, view: &View<'_, T>, memory: &mut Memory<T>) -> (Vec3<T>, T) {
        let action = view.action();
        let [a, b, c, d] = [action[0], action[1], action[2], action[3]];
        match self.level {
            Level::Rates => (Vec3::new(b, c, d).component_mul(self.most_rate), self.thrust(a)),
            Level::Attitude => {
                let (roll, pitch) = (b * self.most_tilt, c * self.most_tilt);
                let turn = |x, y, z, angle| Quat::from_axis_angle(Vec3::new(x, y, z), angle);
                let (zero, one) = (T::ZERO, T::ONE);
                let level = turn(zero, zero, one, heading(view.attitude()));
                let tilted = level * turn(zero, one, zero, pitch) * turn(one, zero, zero, roll);
                let up = tilted.rotate(Vec3::new(zero, zero, one));
                (self.turn_to(view, up, d * self.most_rate.z), self.thrust(a))
            }
            Level::Velocity => {
                let velocity = Vec3::new(a, b, c).component_mul(self.most_speed);
                self.move_with(view, velocity, d * self.most_rate.z, memory)
            }
            Level::Position => {
                let target = self.center + Vec3::new(a, b, c).component_mul(self.reach);
                let velocity = (target - view.position()) * self.position_gain;
                let limit = |value, most| within(value, most);
                let velocity = Vec3::new(
                    limit(velocity.x, self.most_speed.x),
                    limit(velocity.y, self.most_speed.y),
                    limit(velocity.z, self.most_speed.z),
                );
                let mut turn = d * T::PI - heading(view.attitude());
                // The short way round.
                turn = turn - T::TWO * T::PI * (turn / (T::TWO * T::PI) + T::HALF).floor();
                let rate = within(turn * self.velocity_gain, self.most_rate.z);
                self.move_with(view, velocity, rate, memory)
            }
        }
    }

    /// Zero carries the vehicle, 1 is the most, and -1 is none.
    fn thrust(&self, action: T) -> T {
        T::ONE + action * action.select_less(T::ZERO, T::ONE, self.most_thrust - T::ONE)
    }

    /// The velocity loop.
    fn move_with(
        &self,
        view: &View<'_, T>,
        wanted: Vec3<T>,
        heading_rate: T,
        memory: &mut Memory<T>,
    ) -> (Vec3<T>, T) {
        let (velocity, vertical) = (view.velocity(), Vec3::new(T::ZERO, T::ZERO, T::ONE));
        let frame = &self.frames[view.agent];
        let lift =
            |sum, rotor: &Lifter<T>| sum + rotor.up * rotor.thrust(view.state, view.vehicle());
        let acceleration = frame.rotors.iter().fold(T::ZERO, lift) / frame.mass;
        let given = view.up() * acceleration - vertical * self.gravity;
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
        let up = view.up();
        let thrust = force.dot(up);
        (self.turn_to(view, force, heading_rate), thrust.select_less(T::ZERO, T::ZERO, thrust))
    }

    /// The attitude loop: turns the z axis of the vehicle to `up` the shortest way, whatever
    /// the heading is, and changes the heading at this rate.
    fn turn_to(&self, view: &View<'_, T>, up: Vec3<T>, heading_rate: T) -> Vec3<T> {
        let attitude = view.attitude();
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
        view: &View<'_, T>,
        wanted: Vec3<T>,
        thrust: T,
        memory: &mut Memory<T>,
        controls: &mut [T],
    ) {
        let frame = &self.frames[view.agent];
        let rate = view.turn_rate();
        let gains = Vec3::new(self.rate_gain, self.rate_gain, self.yaw_gain);
        let speeds = gains * T::from_f64(OBSERVER_PER_LOOP);
        let gyroscopic = rate.cross(frame.inertia * rate);
        // Until the rotors have done what they are told now, they can lose only so much thrust.
        let time = frame.lag + self.period;
        let mut least = [T::ZERO; MOST_ROTORS];
        let (mut turned, mut momentum) = (Vec3::ZERO, T::ZERO);
        for (rotor, least) in frame.rotors.iter().zip(&mut least) {
            let thrust = rotor.thrust(view.state, view.vehicle());
            turned += rotor.acceleration * thrust;
            momentum += rotor.momentum * thrust.sqrt();
            *least = rotor.least(thrust, time);
        }
        // About z the inertia of the rotors matters more than the air, so what they were told is
        // the best guess. Only at their limits what they do counts: the air, and the change of
        // their own speeds.
        if memory.yaw < T::ONE {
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
        let change = wanted + (wanted - given) * lead.select_less(room, lead, room);
        let mut torque = frame.inertia * change + gyroscopic;
        // Rotors that gain speed for a torque about z give the rest of it at once.
        memory.drag += (torque.z - memory.drag) * (self.period / (frame.yaw_lead + self.period));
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
            controls[rotor.slot] = rotor.control(*thrust);
        }
    }
}

/// The actuators of each vehicle that lift nothing.
fn tools<T: Real>(
    settings: &Settings,
    setup: &Setup<T>,
    frames: &[Airframe<T>],
) -> Result<Vec<Vec<Tool<T>>>, EnvError> {
    let model = &setup.model;
    let mut all: Vec<Vec<Tool<T>>> = Vec::new();
    for (vehicle, frame) in setup.vehicles.iter().zip(frames) {
        let mut own = Vec::new();
        for (slot, &actuator) in vehicle.actuators.iter().enumerate() {
            if frame.rotors.iter().any(|rotor| rotor.slot == slot) {
                continue;
            }
            let name = match model.actuator_name(actuator) {
                "" => format!("@{actuator}"),
                name => name.to_owned(),
            };
            let range = model.actuators()[actuator].control_range.ok_or_else(|| {
                let problem = "has no limits, so nothing says what 1 means; give it a ctrlrange";
                settings.error(format!("actuator '{name}' {problem}"))
            })?;
            own.push(Tool { slot, name, range });
        }
        let wanted = all.first().map_or(own.len(), Vec::len);
        if own.is_empty() || own.len() != wanted {
            let problem = if own.is_empty() {
                "has no actuator besides its rotors".to_owned()
            } else {
                format!("has {} actuators besides its rotors, and the first {wanted}", own.len())
            };
            let name = &vehicle.name;
            return Err(settings.error(format!("'tools': vehicle '{name}' {problem}")));
        }
        all.push(own);
    }
    Ok(all)
}

fn within<T: Real>(value: T, most: T) -> T {
    let value = value.select_less(-most, -most, value);
    most.select_less(value, most, value)
}

/// Three digits, because nobody wants to read more of a default. It stays above zero.
fn round(value: f64) -> f64 {
    let value = value.max(1e-3);
    let scale = 10.0_f64.powf(value.log10().floor() - 2.0);
    let rounded = (value / scale).round() * scale;
    // Without the digits that the last multiplication leaves.
    (rounded * 1e6).round() / 1e6
}

/// Three numbers of which none is negative.
fn sizes<T: Real>(
    settings: &mut Settings,
    name: &str,
    default: [f64; 3],
) -> Result<Vec3<T>, EnvError> {
    let sizes = settings.numbers(name, default)?;
    if sizes.iter().any(|size| *size < 0.0) {
        return Err(settings.error(format!("'{name}' must not be negative")));
    }
    Ok(Vec3::from_array(sizes.map(T::from_f64)))
}

impl<T: Real> Action<T> for Flight<T> {
    fn fields(&self) -> Vec<Field> {
        let names = match self.level {
            Level::Rates => ["thrust", "roll_rate", "pitch_rate", "yaw_rate"],
            Level::Attitude => ["thrust", "roll", "pitch", "heading_rate"],
            Level::Velocity => ["velocity_x", "velocity_y", "velocity_z", "heading_rate"],
            Level::Position => ["x", "y", "z", "heading"],
        };
        let tools = self.tools.first().into_iter().flatten().map(|tool| &tool.name[..]);
        let names = names.into_iter().chain(tools);
        names.map(|name| Field::new(name, "1").within([-1.0, 1.0])).collect()
    }

    fn memory(&self) -> usize {
        MEMORY
    }

    /// To hover, or to be in the middle of the box, with tools as near to zero as they can be.
    fn start(&self, action: &mut [T]) {
        action.fill(T::ZERO);
        let tools = self.tools.first().into_iter().flatten();
        for (action, Tool { range, .. }) in action[FLYING..].iter_mut().zip(tools) {
            let half = (range.upper - range.lower) * T::HALF;
            if half > T::ZERO {
                *action = within(-(range.lower + half) / half, T::ONE);
            }
        }
    }

    fn control(&self, view: &View<'_, T>, memory: &mut [T], controls: &mut [T]) {
        for (control, &place) in controls.iter_mut().zip(&view.vehicle().controls) {
            // Those of the last time stay until the controller works again, and those of
            // actuators that lift nothing for ever.
            *control = view.state.controls[place];
        }
        if let Some(tools) = self.tools.get(view.agent) {
            for (Tool { slot, range, .. }, action) in tools.iter().zip(&view.action()[FLYING..]) {
                let share = (*action + T::ONE) * T::HALF;
                controls[*slot] = range.lower + (range.upper - range.lower) * share;
            }
        }
        // An episode begins with a multiple of 2^32 steps.
        let steps = view.state.steps & 0xffff_ffff;
        if !steps.is_multiple_of(self.every) {
            return;
        }
        let mut remembered = Memory::read(memory);
        if remembered.has_begun == T::ZERO {
            remembered.has_begun = T::ONE;
            remembered.yaw = T::ONE;
            remembered.turn.velocity = view.turn_rate();
            remembered.motion.velocity = view.velocity();
            let add = |sum, rotor: &Lifter<T>| {
                sum + rotor.momentum * rotor.thrust(view.state, view.vehicle()).sqrt()
            };
            let rotors = &self.frames[view.agent].rotors;
            remembered.momentum = rotors.iter().fold(T::ZERO, add);
        }
        let (rates, thrust) = self.wanted(view, &mut remembered);
        self.turn_with(view, rates, thrust, &mut remembered, controls);
        remembered.write(memory);
    }
}
