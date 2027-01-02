//! The action levels above single motors. The controllers of
//! [`multirotor`](rustaerial_sim::multirotor) carry them out.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Range, Stages, State};
use rustaerial_sim::multirotor::{
    Airframe, Goal, Loops, MEMORY, default_attitude_gain, default_position_gain, default_rate_gain,
    default_velocity_gain, default_yaw_gain, heading, most_yaw_gain, steps_of,
};

use super::{share, within};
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
    loops: Loops<T>,
    /// What 1 means.
    most_thrust: T,
    most_tilt: T,
    center: Vec3<T>,
    reach: Vec3<T>,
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
            let frame = Airframe::flyable(model, &stages, vehicle).map_err(wrong)?;
            frames.push(frame);
        }
        // One number holds for all vehicles, so the slowest decides.
        let least =
            |of: &dyn Fn(&Airframe<T>) -> f64| frames.iter().map(of).fold(f64::INFINITY, f64::min);

        let timestep = model.options().timestep.to_f64();
        let rate = settings.within("controller_rate", 500.0, [10.0, 1e6])?;
        let every = steps_of(rate, timestep);
        #[allow(clippy::cast_precision_loss, reason = "a rate is no such number of steps")]
        let period = every as f64 * timestep;
        let rate_gain = settings.positive("rate_gain", default_rate_gain(&frames, period))?;
        let yaw_gain = settings.positive("yaw_gain", default_yaw_gain(&frames, rate_gain))?;
        let most_yaw = frames.iter().map(most_yaw_gain).fold(f64::INFINITY, f64::min);
        if yaw_gain > most_yaw {
            return Err(settings.error(format!(
                "'yaw_gain' can be {most_yaw:.3} at most, because the tilted rotors turn the \
                 vehicle the wrong way at first"
            )));
        }
        let has_tools = settings.has("tools") && settings.flag("tools", false)?;
        let tools = if has_tools { tools(settings, setup, &frames)? } else { Vec::new() };
        let mut flight = Self {
            level,
            tools,
            loops: Loops {
                gravity: T::from_f64(gravity),
                every,
                period: T::from_f64(period),
                rate_gain: T::from_f64(rate_gain),
                yaw_gain: T::from_f64(yaw_gain),
                attitude_gain: T::ONE,
                velocity_gain: T::ONE,
                position_gain: T::ONE,
                most_rate: Vec3::ZERO,
                most_slope: T::ONE,
                most_speed: Vec3::ZERO,
            },
            most_thrust: T::ONE,
            most_tilt: T::ONE,
            center: Vec3::ZERO,
            reach: Vec3::ZERO,
            frames: Vec::new(),
        };
        let loops = &mut flight.loops;
        let fast = level == Level::Rates;
        let most_rate = if fast { [10.0, 10.0, 3.0] } else { [5.0, 5.0, 2.0] };
        loops.most_rate = sizes(settings, "most_rate", most_rate)?;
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
            let default = default_attitude_gain(rate_gain);
            let attitude_gain = settings.positive("attitude_gain", default)?;
            loops.attitude_gain = T::from_f64(attitude_gain);
            let most = if level == Level::Attitude { 1.5 } else { 1.4 };
            let tilt = settings.within("most_tilt", 0.6, [0.01, most])?;
            (flight.most_tilt, loops.most_slope) = (T::from_f64(tilt), T::from_f64(tilt.tan()));
            if level >= Level::Velocity {
                let default = default_velocity_gain(attitude_gain);
                let velocity_gain = settings.positive("velocity_gain", default)?;
                loops.velocity_gain = T::from_f64(velocity_gain);
                loops.most_speed = sizes(settings, "most_speed", [3.0, 3.0, 2.0])?;
                if level == Level::Position {
                    let default = default_position_gain(velocity_gain);
                    loops.position_gain = T::from_f64(settings.positive("position_gain", default)?);
                    let center = settings.numbers("center", [0.0, 0.0, 1.0])?;
                    flight.center = Vec3::from_array(center.map(T::from_f64));
                    flight.reach = sizes(settings, "reach", [2.0, 2.0, 1.0])?;
                }
            }
        }
        flight.frames = frames;
        Ok(flight)
    }

    /// What the action asks for.
    fn goal(&self, action: &[T]) -> Goal<T> {
        let [a, b, c, d] = [action[0], action[1], action[2], action[3]];
        let most_rate = self.loops.most_rate;
        match self.level {
            Level::Rates => Goal::Rates {
                thrust: self.thrust(a),
                rates: Vec3::new(b, c, d).component_mul(most_rate),
            },
            Level::Attitude => Goal::Attitude {
                thrust: self.thrust(a),
                roll: b * self.most_tilt,
                pitch: c * self.most_tilt,
                heading_rate: d * most_rate.z,
            },
            Level::Velocity => Goal::Velocity {
                velocity: Vec3::new(a, b, c).component_mul(self.loops.most_speed),
                heading_rate: d * most_rate.z,
            },
            Level::Position => Goal::Position {
                position: self.center + Vec3::new(a, b, c).component_mul(self.reach),
                heading: d * T::PI,
            },
        }
    }

    /// Zero carries the vehicle, 1 is the most, and -1 is none.
    fn thrust(&self, action: T) -> T {
        T::ONE + action * action.select_less(T::ZERO, T::ONE, self.most_thrust - T::ONE)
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

    /// For what it does, and for the thrust that its rotors give. In a fast flight, the controllers
    /// still have to find out how much the air turns it.
    fn start_from(&self, setup: &Setup<T>, agent: usize, state: &State<T>, action: &mut [T]) {
        let (vehicle, frame) = (&setup.vehicles[agent], &self.frames[agent]);
        let q = vehicle.attitude(state);
        let (rates, velocity) = (vehicle.turn_rate(state), vehicle.velocity(state));
        let part = |value: T, most: T| {
            if most > T::ZERO { within(value / most, T::ONE) } else { T::ZERO }
        };
        let thrusts = frame.rotors.iter().map(|rotor| rotor.thrust(state, vehicle) * rotor.up);
        let more = thrusts.fold(T::ZERO, |sum, thrust| sum + thrust)
            / (frame.mass * self.loops.gravity)
            - T::ONE;
        let thrust = part(more, more.select_less(T::ZERO, T::ONE, self.most_thrust - T::ONE));
        let most_rate = self.loops.most_rate;
        let heading_rate = part(q.rotate(rates).z, most_rate.z);
        let flying = match self.level {
            Level::Rates => [
                thrust,
                part(rates.x, most_rate.x),
                part(rates.y, most_rate.y),
                part(rates.z, most_rate.z),
            ],
            Level::Attitude => {
                let roll = (T::TWO * (q.w * q.x + q.y * q.z))
                    .atan2(T::ONE - T::TWO * (q.x * q.x + q.y * q.y));
                let sine = within(T::TWO * (q.w * q.y - q.z * q.x), T::ONE);
                let pitch = sine.atan2((T::ONE - sine * sine).sqrt());
                [thrust, part(roll, self.most_tilt), part(pitch, self.most_tilt), heading_rate]
            }
            Level::Velocity => {
                let most = self.loops.most_speed;
                [
                    part(velocity.x, most.x),
                    part(velocity.y, most.y),
                    part(velocity.z, most.z),
                    heading_rate,
                ]
            }
            Level::Position => {
                let away = vehicle.position(state) - self.center;
                [
                    part(away.x, self.reach.x),
                    part(away.y, self.reach.y),
                    part(away.z, self.reach.z),
                    heading(q) / T::PI,
                ]
            }
        };
        action[..FLYING].copy_from_slice(&flying);
        let tools = self.tools.get(agent).into_iter().flatten();
        for (action, Tool { slot, range, .. }) in action[FLYING..].iter_mut().zip(tools) {
            *action = share(range, state.controls[vehicle.controls[*slot]]);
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
        if self.loops.is_due(view.state.steps) {
            let (frame, goal) = (&self.frames[view.agent], self.goal(view.action()));
            self.loops.fly(frame, view.vehicle(), view.state, &goal, memory, |slot, control| {
                controls[slot] = control;
            });
        }
    }
}
