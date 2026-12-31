//! From the measurement to what is shown: the delay, and faults of the connection.
//!
//! A delay needs a ring of the last measurements, each with the step in which it was made.
//! The rules, the start and the formulas between two measurements are those of
//! `mj_readSensor`, `mju_historyRead` and `mju_historyInsert` of MuJoCo 4.2.0 (Apache-2.0,
//! see THIRD-PARTY.md). Written anew here, with
//! steps instead of seconds, and with a count of what arrived.

use rustaerial_math::Real;
use rustaerial_model::{
    Interpolation, SENSOR_CLOCK, Sensor, SensorFault, SensorMemory, SensorPeriod,
};

/// How many numbers at the end of its memory are the ring.
pub(super) fn ring_size<T: Real>(sensor: &Sensor<T>) -> usize {
    sensor.chain.slots * (1 + sensor.values.len())
}

/// Prepares the ring at the first step of a copy: as if zeros had been measured in all the
/// time before.
pub(super) fn start<T: Real>(sensor: &Sensor<T>, step: u64, memory: &mut [T]) {
    if sensor.chain.slots == 0 {
        return;
    }
    let SensorPeriod { whole, part, parts } = sensor.chain.period;
    let (mut wait, mut early) = (memory[SensorMemory::WAIT], memory[SensorMemory::EARLY]);
    let (ring, _) = split(sensor, step, memory);
    for place in 0..ring.stamps.len() {
        // One period back.
        wait -= whole;
        early += part;
        if early >= parts {
            wait -= T::ONE;
            early -= parts;
        }
        let mut stamp = ring.now + wait;
        if stamp < T::ZERO {
            stamp += T::from_f64(f64::from(SENSOR_CLOCK));
        }
        let slot = ring.slot(place);
        ring.stamps[slot] = stamp;
    }
}

/// Sets when the next measurement is due, one period after the present one.
pub(super) fn wait_for_next<T: Real>(sensor: &Sensor<T>, memory: &mut [T]) {
    let SensorPeriod { whole, part, parts } = sensor.chain.period;
    memory[SensorMemory::WAIT] += whole;
    let later = part - memory[SensorMemory::EARLY];
    memory[SensorMemory::EARLY] = if later > T::ZERO {
        // It is due within a step, and the next one measures.
        memory[SensorMemory::WAIT] += T::ONE;
        parts - later
    } else {
        -later
    };
}

/// The ring of a sensor that has one, and the numbers before it.
fn split<'m, T: Real>(
    sensor: &Sensor<T>,
    step: u64,
    memory: &'m mut [T],
) -> (Ring<'m, T>, &'m mut [T]) {
    let slots = sensor.chain.slots;
    let (head, ring) = memory.split_at_mut(sensor.memory.len() - ring_size(sensor));
    let (stamps, values) = ring.split_at_mut(slots);
    let newest = index(head[SensorMemory::NEWEST], slots);
    (Ring { stamps, values, newest, now: clock(step) }, head)
}

/// How the readings of a sensor of one copy travel.
#[derive(Clone, Copy)]
pub(super) struct Link<T> {
    /// In steps.
    pub delay: T,
    pub fault: SensorFault<T>,
}

/// Takes a measurement, if this step made one, and shows what has arrived by its start.
pub(super) fn pass_on<T: Real>(
    sensor: &Sensor<T>,
    Link { delay, fault }: Link<T>,
    step: u64,
    memory: &mut [T],
    measured: Option<&mut [T]>,
    shown: &mut [T],
) {
    let slots = sensor.chain.slots;
    if slots == 0 {
        let Some(measured) = measured else { return };
        match fault {
            SensorFault::Dropped => return,
            SensorFault::Frozen => {}
            SensorFault::None | SensorFault::Biased(_) => shown.copy_from_slice(measured),
        }
        memory[SensorMemory::STAMP] = clock(step);
        count(memory, T::ONE);
        return;
    }
    let (mut ring, head) = split(sensor, step, memory);
    if fault == SensorFault::Dropped {
        // What is shown now is all there is until new measurements arrive.
        head[SensorMemory::PENDING] = T::ZERO;
        for slot in ring.values.chunks_exact_mut(shown.len()) {
            slot.copy_from_slice(shown);
        }
        if measured.is_some() {
            ring.insert(shown);
        }
    } else {
        let pending = index(head[SensorMemory::PENDING], slots + 1);
        let (arrived, rest) = ring.arrived(delay, pending);
        if rest < pending {
            head[SensorMemory::STAMP] = ring.stamps[ring.slot(rest)];
            count(head, whole(pending - rest));
        }
        ring.read(arrived, delay, sensor.chain.interpolation, shown);
        let mut waiting = rest;
        if let Some(measured) = measured {
            if fault == SensorFault::Frozen {
                measured.copy_from_slice(ring.values(0));
            }
            ring.insert(measured);
            waiting = (waiting + 1).min(slots);
        }
        head[SensorMemory::PENDING] = whole(waiting);
    }
    head[SensorMemory::NEWEST] = whole(ring.newest);
}

/// Counts readings that arrived.
fn count<T: Real>(head: &mut [T], arrived: T) {
    let samples = &mut head[SensorMemory::SAMPLES];
    *samples += arrived;
    let limit = T::from_f64(f64::from(SENSOR_CLOCK));
    if *samples >= limit {
        // Not zero, because that means that nothing has arrived.
        *samples = *samples - limit + T::ONE;
    }
}

fn clock<T: Real>(step: u64) -> T {
    whole(usize::try_from(step % u64::from(SENSOR_CLOCK)).unwrap_or(0))
}

/// A small whole number.
#[allow(clippy::cast_precision_loss, reason = "the numbers are below 2^24")]
fn whole<T: Real>(number: usize) -> T {
    T::from_f64(number as f64)
}

/// A stored number as an index below `count`, whatever a user may have written.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
fn index<T: Real>(number: T, count: usize) -> usize {
    (number.to_f64() as usize).min(count - 1)
}

/// The last measurements. Places are counted back from the newest, which is at 0.
struct Ring<'a, T> {
    /// The step of each measurement, on the clock of `now`.
    stamps: &'a mut [T],
    values: &'a mut [T],
    newest: usize,
    now: T,
}

impl<T: Real> Ring<'_, T> {
    fn slot(&self, place: usize) -> usize {
        let slots = self.stamps.len();
        (self.newest + slots - place) % slots
    }

    fn values(&self, place: usize) -> &[T] {
        let size = self.values.len() / self.stamps.len();
        &self.values[self.slot(place) * size..][..size]
    }

    /// How many steps ago a measurement was made.
    fn age(&self, place: usize) -> T {
        let age = self.now - self.stamps[self.slot(place)];
        if age < T::ZERO { age + T::from_f64(f64::from(SENSOR_CLOCK)) } else { age }
    }

    fn insert(&mut self, measured: &[T]) {
        self.newest = (self.newest + 1) % self.stamps.len();
        self.stamps[self.newest] = self.now;
        let size = measured.len();
        self.values[self.newest * size..][..size].copy_from_slice(measured);
    }

    /// The newest measurement that is at least `delay` old, or the oldest of all, and how
    /// many of the `pending` ones are still on their way.
    fn arrived(&self, delay: T, pending: usize) -> (usize, usize) {
        let oldest = self.stamps.len() - 1;
        let mut place = pending.min(oldest);
        while place > 0 && self.age(place - 1) >= delay {
            place -= 1;
        }
        let rest = place.min(pending);
        // Before the first measurement arrives, those of the start may be too young.
        while place < oldest && self.age(place) < delay {
            place += 1;
        }
        (place, rest)
    }

    /// Writes what the sensor shows, if the measurement at `place` arrived last.
    fn read(&self, place: usize, delay: T, interpolation: Interpolation, shown: &mut [T]) {
        let last = self.values(place);
        let (age, slots) = (self.age(place), self.stamps.len());
        if interpolation == Interpolation::Hold || place == 0 || age <= delay {
            shown.copy_from_slice(last);
            return;
        }
        let next = self.values(place - 1);
        let gap = age - self.age(place - 1);
        let part = (age - delay) / gap;
        if interpolation == Interpolation::Linear {
            for ((shown, last), next) in shown.iter_mut().zip(last).zip(next) {
                *shown = *last + (*next - *last) * part;
            }
            return;
        }
        // The slope at each end is that between its neighbours, and zero if one is missing
        // (E. Catmull, R. Rom, "A class of local interpolating splines", 1974).
        let slope = |older: usize, newer: usize, index: usize| {
            let change = self.values(newer)[index] - self.values(older)[index];
            change / (self.age(older) - self.age(newer)) * gap
        };
        let square = part * part;
        let cube = square * part;
        let (two, three) = (T::TWO, T::from_f64(3.0));
        let weight = three * square - two * cube;
        for (index, shown) in shown.iter_mut().enumerate() {
            let start =
                if place + 1 < slots { slope(place + 1, place - 1, index) } else { T::ZERO };
            let end = if place >= 2 { slope(place, place - 2, index) } else { T::ZERO };
            *shown = last[index]
                + (next[index] - last[index]) * weight
                + start * (cube - two * square + part)
                + end * (cube - square);
        }
    }
}
