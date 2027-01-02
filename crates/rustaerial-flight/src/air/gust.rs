//! Wind that begins and ends.
//!
//! What a gust keeps belongs to the moment at the start of a step. It is the same in all
//! parts of a step, as in JSBSim, and at the start of each step both programs agree.
//!
//! JSBSim has no gust in a step that reaches beyond its end. A gust that somebody starts is like
//! that too. One that starts at a time has its closed form to the end: it can begin within a step,
//! and would lose a part of its push at both ends otherwise.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::StageInput;
use rustaerial_model::air::{Gust, GustAxes, GustMemory as Memory, GustValue};

use super::Spot;

/// The velocity that it adds at a place, in world axes.
pub(super) fn velocity<T: Real>(gust: &Gust<T>, spot: &Spot<'_, T>) -> Vec3<T> {
    let Spot { input, body, .. } = *spot;
    let numbers = &input.state.air[gust.place()..][..Memory::COUNT];
    let constant = from_compass(gust, vector(numbers, Memory::CONSTANT));
    let share = share(numbers);
    if share <= T::ZERO {
        return constant;
    }
    let vehicle = input.model.air().vehicle(body);
    constant + kept_or_new(gust, input, vehicle) * share
}

fn vector<T: Real>(numbers: &[T], first: usize) -> Vec3<T> {
    Vec3::new(numbers[first], numbers[first + 1], numbers[first + 2])
}

/// Turns north, west and up into the axes of the world.
fn from_compass<T: Real>(gust: &Gust<T>, vector: Vec3<T>) -> Vec3<T> {
    let Vec3 { x: north, y: west, z: up } = vector;
    let to_north = gust.north;
    let to_west = Vec3::new(-to_north.y, to_north.x, T::ZERO);
    to_north * north + to_west * west + Vec3::new(T::ZERO, T::ZERO, up)
}

/// How much of the gust blows now, from 0 to 1.
fn share<T: Real>(numbers: &[T]) -> T {
    let time = numbers[Memory::TIME];
    if numbers[Memory::RUNS] <= T::ZERO || time < T::ZERO {
        return T::ZERO;
    }
    let (rise, hold, fall) = (numbers[Memory::RISE], numbers[Memory::HOLD], numbers[Memory::FALL]);
    let wave = |share: T| T::HALF * (T::ONE - (T::PI * share).sin_cos().1);
    let left = rise + hold + fall - time;
    if time < rise {
        wave(time / rise)
    } else if time <= rise + hold {
        T::ONE
    } else if left > T::ZERO {
        wave(left / fall)
    } else {
        T::ZERO
    }
}

/// The largest velocity of the gust for a vehicle, which stays what it was when the gust started.
fn kept_or_new<T: Real>(
    gust: &Gust<T>,
    input: &StageInput<'_, T>,
    vehicle: Option<usize>,
) -> Vec3<T> {
    let kept =
        vehicle.map_or(Vec3::ZERO, |vehicle| vector(&input.state.air, gust.vehicle(vehicle)));
    if kept == Vec3::ZERO { new_velocity(gust, input, vehicle) } else { kept }
}

fn new_velocity<T: Real>(
    gust: &Gust<T>,
    input: &StageInput<'_, T>,
    vehicle: Option<usize>,
) -> Vec3<T> {
    let numbers = &input.state.air[gust.place()..][..Memory::COUNT];
    let direction = vector(numbers, Memory::DIRECTION);
    let length = direction.norm();
    if !(length > T::ZERO && length.is_finite()) {
        return Vec3::ZERO;
    }
    let velocity = direction * (numbers[Memory::SPEED] / length);
    match GustAxes::from_number(numbers[Memory::AXES]) {
        Some(GustAxes::World) => velocity,
        Some(GustAxes::Compass) => from_compass(gust, velocity),
        Some(axes) => {
            // What cannot move has no gust in axes of its own.
            let Some(vehicle) = vehicle else { return Vec3::ZERO };
            let body = input.model.air().vehicles[vehicle];
            let motion = &input.bodies[body];
            let in_body = if axes == GustAxes::Flow {
                in_flow(gust, input, body, velocity)
            } else {
                velocity
            };
            motion.pose.rotation * in_body
        }
        None => Vec3::ZERO,
    }
}

/// Turns the axes of the flow into those of a body: forward along its velocity through the air,
/// up in the plane of its forward and upward axes. Without a velocity they are the same.
fn in_flow<T: Real>(
    gust: &Gust<T>,
    input: &StageInput<'_, T>,
    body: usize,
    wanted: Vec3<T>,
) -> Vec3<T> {
    let motion = &input.bodies[body];
    let center = input.state.masses[body].center;
    let wind = super::without_gusts(input, body, motion.pose.point_to_parent(center));
    let numbers = &input.state.air[gust.place()..][..Memory::COUNT];
    let constant = from_compass(gust, vector(numbers, Memory::CONSTANT));
    let air = motion.air_velocity(center, wind + constant);
    let speed = air.norm();
    let in_plane = (air.x * air.x + air.z * air.z).sqrt();
    if speed <= T::ZERO {
        return wanted;
    }
    let forward = air * (T::ONE / speed);
    let up = if in_plane > T::ZERO {
        Vec3::new(-air.z, T::ZERO, air.x) * (T::ONE / in_plane)
    } else {
        Vec3::new(T::ZERO, T::ZERO, T::ONE)
    };
    forward * wanted.x + up.cross(forward) * wanted.y + up * wanted.z
}

/// Lets it go on by a step.
pub(super) fn advance<T: Real>(gust: &Gust<T>, input: &StageInput<'_, T>, step: T, next: &mut [T]) {
    let place = gust.place();
    let now = &input.state.air[place..][..Memory::COUNT];
    let (time, start) = (input.state.time, now[Memory::START]);
    let is_running = now[Memory::RUNS] > T::ZERO;
    let duration = now[Memory::RISE] + now[Memory::HOLD] + now[Memory::FALL];
    if is_running && now[Memory::TIME] >= T::ZERO {
        let blown = now[Memory::TIME] + step;
        next[place + Memory::TIME] = blown;
        let needed = if now[Memory::CALLED] > T::ZERO { blown + step } else { blown };
        if needed > duration {
            stop(gust, input, next);
        } else {
            for vehicle in 0..input.model.air().vehicles.len() {
                let velocity = kept_or_new(gust, input, Some(vehicle)).to_array();
                next[gust.vehicle(vehicle)..][..3].copy_from_slice(&velocity);
            }
        }
    } else if start >= T::ZERO && start <= time + step {
        // It can start within the step. Then it blows already for the rest of it.
        let since = start.select_less(time, time, start);
        next[place + Memory::TIME] = time + step - since;
        next[place + Memory::RUNS] = T::ONE;
        next[place + Memory::START] = -T::ONE;
        next[place + Memory::CALLED] = T::ZERO;
    } else if is_running && step <= duration {
        // Somebody started it.
        next[place + Memory::TIME] = T::ZERO;
        next[place + Memory::CALLED] = T::ONE;
    } else if is_running {
        stop(gust, input, next);
    } else if now[Memory::TIME] >= T::ZERO {
        // Somebody stopped it.
        stop(gust, input, next);
    }
}

fn stop<T: Real>(gust: &Gust<T>, input: &StageInput<'_, T>, next: &mut [T]) {
    next[gust.place() + Memory::TIME] = -T::ONE;
    next[gust.place() + Memory::RUNS] = T::ZERO;
    let vehicles = gust.vehicle(0)..gust.vehicle(input.model.air().vehicles.len());
    next[vehicles].fill(T::ZERO);
}

pub(super) fn value<T: Real>(input: &StageInput<'_, T>, _: usize, value: GustValue) -> T {
    use GustValue as V;
    let Some(gust) = input.model.air().gusts.first() else { return T::ZERO };
    let number = |place: usize| input.state.air[gust.place() + place];
    match value {
        V::North => number(Memory::CONSTANT),
        V::East => -number(Memory::CONSTANT + 1),
        V::Up => number(Memory::CONSTANT + 2),
        V::Rise => number(Memory::RISE),
        V::Hold => number(Memory::HOLD),
        V::Fall => number(Memory::FALL),
        V::Speed => number(Memory::SPEED),
        V::DirectionX => number(Memory::DIRECTION),
        V::DirectionY => number(Memory::DIRECTION + 1),
        V::DirectionZ => number(Memory::DIRECTION + 2),
        V::Axes => number(Memory::AXES),
        V::Runs => number(Memory::RUNS),
    }
}

#[cfg(test)]
mod tests;
