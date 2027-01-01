//! Random wind by the spectra of MIL-F-8785C, and the model of Culp.
//!
//! Turbulence hardly changes while an aircraft flies through it, so what it feels is the
//! pattern in the air along its path. A filter makes this pattern from random numbers, and the
//! [distance](super::filter) through the air in a step says how far it goes on.
//!
//! What hovers in the air does not move through it, and its turbulence would never change. But the
//! wind carries the pattern over the ground, so the speed of the wind near the ground is the
//! least speed at which it passes. Without such a wind it is the strength of the turbulence,
//! because a gust lasts about as long as its air needs to turn over once.
//!
//! The parts of the filters are vectors in world axes. In every step they are taken apart
//! along and across the path, and put together again. So the gust does not jump when a vehicle
//! turns around, or when a drone that hovers moves a little this way and that.

use rustaerial_math::{Random, Real, Vec3};
use rustaerial_model::StageInput;
use rustaerial_model::air::{
    AIR_STREAM, Turbulence, TurbulenceKind, TurbulenceMemory as Memory, TurbulenceSettings,
    TurbulenceSpec, TurbulenceValue,
};

use super::Spot;
use super::filter::{FAR, Filter, Shape, lost};
use super::strength::Strength;

/// How many blocks of random numbers each vehicle has. Ten normal numbers need three.
const BLOCKS: u32 = 4;

/// Culp's model is written for feet.
const FOOT: f64 = 0.3048;

/// The velocity that it adds at a place, in world axes, with the part of its turning there.
pub(super) fn velocity<T: Real>(turbulence: &Turbulence<T>, spot: &Spot<'_, T>) -> Vec3<T> {
    let Spot { input, body, position } = *spot;
    let Some(vehicle) = input.model.air().vehicle(body) else { return Vec3::ZERO };
    let numbers = &input.state.air[turbulence.vehicle(vehicle)];
    let arm = position - middle(input, input.model.air().vehicles[vehicle]);
    vector(numbers, Memory::VELOCITY) + vector(numbers, Memory::TURNING).cross(arm)
}

/// How fast it turns the air around the vehicle of a body, in the axes of the body.
pub(super) fn turning<T: Real>(
    turbulence: &Turbulence<T>,
    input: &StageInput<'_, T>,
    body: usize,
) -> Vec3<T> {
    let Some(vehicle) = input.model.air().vehicle(body) else { return Vec3::ZERO };
    let numbers = &input.state.air[turbulence.vehicle(vehicle)];
    input.bodies[body].pose.rotation.transpose_mul(vector(numbers, Memory::TURNING))
}

/// The centre of mass of the first body of a vehicle, in the world. The turbulence is the one at
/// this place.
fn middle<T: Real>(input: &StageInput<'_, T>, body: usize) -> Vec3<T> {
    input.bodies[body].pose.point_to_parent(input.state.masses[body].center)
}

fn vector<T: Real>(numbers: &[T], first: usize) -> Vec3<T> {
    Vec3::new(numbers[first], numbers[first + 1], numbers[first + 2])
}

fn store<T: Real>(numbers: &mut [T], first: usize, vector: Vec3<T>) {
    numbers[first..first + 3].copy_from_slice(&vector.to_array());
}

/// Lets it go on by a step.
pub(super) fn advance<T: Real>(
    turbulence: &Turbulence<T>,
    input: &StageInput<'_, T>,
    step: T,
    next: &mut [T],
) {
    let settings = turbulence.settings(&input.state.air);
    let random = input.state.random(AIR_STREAM);
    for (number, (block, body)) in
        (0..).step_by(BLOCKS as usize).zip(&input.model.air().vehicles).enumerate()
    {
        let numbers = &mut next[turbulence.vehicle(number)];
        let random = random.clone().at_block(block);
        let position = middle(input, *body);
        let motion = &input.bodies[*body];
        let velocity = motion.velocity.at_point(input.state.masses[*body].center);
        // Without the turbulence itself, which would change its own filters otherwise.
        let wind = super::without_turbulence(input, *body, position);
        let flight = Flight {
            settings,
            step,
            time: input.state.time,
            height: position.z,
            through_air: motion.pose.rotation * velocity - wind,
            forward: motion.pose.rotation * Vec3::new(T::ONE, T::ZERO, T::ZERO),
            compass: turbulence.compass,
        };
        match settings.kind {
            TurbulenceKind::Calm => numbers[Memory::VELOCITY..].fill(T::ZERO),
            TurbulenceKind::Culp => flight.culp(random, numbers),
            _ if settings.severity <= T::ZERO => numbers[Memory::VELOCITY..].fill(T::ZERO),
            _ => flight.spectrum(random, numbers),
        }
    }
}

/// What the turbulence of a vehicle depends on.
struct Flight<T> {
    settings: TurbulenceSettings<T>,
    step: T,
    time: T,
    height: T,
    /// Its velocity through the air, in world axes.
    through_air: Vec3<T>,
    /// Its forward axis in the world.
    forward: Vec3<T>,
    compass: [Vec3<T>; 2],
}

impl<T: Real> Flight<T> {
    /// A step of the filters for the spectra of Dryden and von Kármán.
    fn spectrum(&self, mut random: Random, numbers: &mut [T]) {
        let n = T::from_f64;
        let TurbulenceSettings { kind, wind_speed, severity, .. } = self.settings;
        let strength = Strength::new(kind, self.height, wind_speed, severity);
        let (along, across) = match kind {
            TurbulenceKind::VonKarman => (Shape::VonKarmanAlong, Shape::VonKarmanAcross),
            _ => (Shape::DrydenAlong, Shape::DrydenAcross),
        };
        let larger = |a: T, b: T| a.select_less(b, b, a);
        let least = larger(wind_speed, larger(strength.level, strength.vertical));
        let speed = larger(self.through_air.norm(), least);
        let way = speed * self.step;
        // Its first step is so long that it is as if it had always been there.
        let is_new = numbers[Memory::KIND] != n(kind.number());
        let share = |length: T| if is_new { n(FAR) } else { way / length };

        // The path is level, also for what climbs: the specification has the vertical gusts apart.
        let path = Vec3::new(self.through_air.x, self.through_air.y, T::ZERO);
        let length = path.norm();
        let ahead = if length > T::ZERO { path * (T::ONE / length) } else { self.compass[0] };
        let aside = Vec3::new(-ahead.y, ahead.x, T::ZERO);
        let filters = [
            Filter::new(along, share(strength.level_length)),
            Filter::new(across, share(strength.level_length)),
            Filter::new(across, share(strength.vertical_length)),
        ];
        let up = Vec3::new(T::ZERO, T::ZERO, T::ONE);
        let old: [Vec3<T>; 3] =
            std::array::from_fn(|part| vector(numbers, Memory::PARTS + 3 * part));
        let mut parts = [Vec3::ZERO; 3];
        let normals: [[T; 2]; 5] = std::array::from_fn(|_| random.normals());
        let normals = normals.as_flattened();
        for ((axis, filter), noise) in
            [ahead, aside, up].into_iter().zip(&filters).zip(normals.as_chunks::<3>().0)
        {
            let moved = filter.step(old.map(|part| part.dot(axis)), *noise);
            for (part, moved) in parts.iter_mut().zip(moved) {
                *part += axis * moved;
            }
        }
        let gust = parts[0] + parts[1] + parts[2];
        let was = old[0] + old[1] + old[2];
        let sized = |gust: Vec3<T>| {
            Vec3::new(gust.x * strength.level, gust.y * strength.level, gust.z * strength.vertical)
        };
        for (number, part) in parts.into_iter().enumerate() {
            store(numbers, Memory::PARTS + 3 * number, part);
        }
        store(numbers, Memory::VELOCITY, sized(gust));
        numbers[Memory::KIND] = n(kind.number());

        let span = numbers[Memory::SPAN];
        if span <= T::ZERO {
            store(numbers, Memory::TURNING, Vec3::ZERO);
            return;
        }
        // How the gust differs between two places tells how it turns. The pattern some way
        // behind is enough for that: a filter of first order, for a gust that changes in a
        // straight line during the step.
        let quarter = T::PI / (n(4.0) * span);
        let third = T::PI / (n(3.0) * span);
        let behind = vector(numbers, Memory::BEHIND);
        let follow = |behind: T, was: T, gust: T, rate: T| {
            let way = way * rate;
            let way = way.select_less(n(FAR), way, n(FAR));
            if is_new || way <= T::ZERO {
                return if is_new { gust } else { behind };
            }
            let mean = lost(way) / way;
            let left = T::ONE - lost(way);
            behind * left + was * (mean - left) + gust * (T::ONE - mean)
        };
        let behind = Vec3::new(
            follow(behind.x, was.x, gust.x, third),
            follow(behind.y, was.y, gust.y, third),
            follow(behind.z, was.z, gust.z, quarter),
        );
        store(numbers, Memory::BEHIND, behind);
        let slope = sized(gust - behind);
        let slope = Vec3::new(slope.x * third, slope.y * third, slope.z * quarter);

        // The part of the roll has a spectrum of its own, of first order.
        let way = if is_new { n(FAR) } else { way * quarter };
        let way = way.select_less(n(FAR), way, n(FAR));
        let roll = numbers[Memory::ROLL] * (-way).exp() + lost(T::TWO * way).sqrt() * normals[9];
        numbers[Memory::ROLL] = roll;
        let length = strength.vertical_length;
        let roll = roll
            * strength.vertical
            * (n(0.8) * (length * quarter).powf(n(1.0 / 3.0)) * T::HALF * T::PI * quarter / length)
                .sqrt();
        // Shorter than one for what hardly moves through the air, so that nothing jumps when
        // it turns around.
        let path = path * (T::ONE / larger(speed, n(f64::from(f32::MIN_POSITIVE))));
        // Air whose velocity changes by this slope along the path turns like this.
        store(numbers, Memory::TURNING, path * roll + path.cross(slope));
    }

    /// Culp's model: a sine, and spikes up and down that decay. The next one comes after 0.21 s to
    /// 1.21 s.
    fn culp(&self, mut random: Random, numbers: &mut [T]) {
        // The numbers of the parts have another meaning here.
        const STRENGTH: usize = Memory::PARTS;
        const SPIKE: usize = Memory::PARTS + 1;
        const WAIT: usize = Memory::PARTS + 2;
        let n = T::from_f64;
        let TurbulenceSettings { kind, gain, rate, rhythm, .. } = self.settings;
        // From -1 to 1.
        let [chance, other]: [T; 2] =
            [random.uniform(), random.uniform()].map(|number: T| T::TWO * number - T::ONE);
        let pause = |chance: T| n(0.71) + T::HALF * chance;
        if numbers[Memory::KIND] != n(kind.number()) {
            numbers[Memory::KIND..].fill(T::ZERO);
            numbers[Memory::KIND] = n(kind.number());
            numbers[WAIT] = pause(other);
        }
        // JSBSim takes a tenth away in each of its usual steps of 1/120 s.
        numbers[SPIKE] *= (n(120.0 * 0.9_f64.ln()) * self.step).exp();
        numbers[WAIT] -= self.step;
        if numbers[WAIT] <= T::ZERO {
            (numbers[STRENGTH], numbers[SPIKE]) = (chance, T::ONE);
            numbers[WAIT] = pause(other);
        }
        let most = n(40.0) * gain;
        let spike = most * (T::ONE - rhythm) * numbers[STRENGTH] * numbers[SPIKE];
        // Whole turns make no difference, and the sine of a small angle is exact.
        let turns = (self.time + self.step) * rate;
        let wave = (T::TWO * T::PI * (turns - turns.floor())).sin_cos().0;
        let mut down = most * rhythm * wave + spike;
        // The ground leaves no room for vertical gusts.
        let free = n(3.0) * numbers[Memory::SPAN];
        if self.height < free {
            down *= self.height.select_less(T::ZERO, T::ZERO, self.height) / free;
        }
        let (north, east) =
            if gain > T::ZERO { (n(3.0) * spike).sin_cos() } else { (T::ZERO, T::ZERO) };
        let [to_north, to_east] = self.compass;
        let velocity = to_north * north + to_east * east - Vec3::new(T::ZERO, T::ZERO, down);
        store(numbers, Memory::VELOCITY, velocity * n(FOOT));
        store(numbers, Memory::TURNING, self.forward * (n(0.04) * spike));
    }
}

pub(super) fn value<T: Real>(input: &StageInput<'_, T>, body: usize, value: TurbulenceValue) -> T {
    use TurbulenceValue as V;
    let air = input.model.air();
    let Some(turbulence) = &air.turbulence else {
        // As in JSBSim, where the same model is there and has no severity.
        let usual = TurbulenceSpec::default();
        return T::from_f64(match value {
            V::Kind => usual.kind.number(),
            V::Gain => usual.gain,
            V::Rate => usual.rate,
            V::Rhythm => usual.rhythm,
            _ => 0.0,
        });
    };
    let settings = || turbulence.settings(&input.state.air);
    let turning = || turning(turbulence, input, body);
    let velocity = || match air.vehicle(body) {
        Some(vehicle) => vector(&input.state.air[turbulence.vehicle(vehicle)], Memory::VELOCITY),
        None => Vec3::ZERO,
    };
    match value {
        V::TurningX => turning().x,
        V::TurningY => turning().y,
        V::TurningZ => turning().z,
        V::North => velocity().dot(turbulence.compass[0]),
        V::East => velocity().dot(turbulence.compass[1]),
        V::Up => velocity().z,
        V::Kind => T::from_f64(settings().kind.number()),
        V::WindSpeed => settings().wind_speed,
        V::Severity => settings().severity,
        V::Gain => settings().gain,
        V::Rate => settings().rate,
        V::Rhythm => settings().rhythm,
    }
}

#[cfg(test)]
mod tests;
