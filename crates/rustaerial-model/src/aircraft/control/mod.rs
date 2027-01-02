//! Control systems of aircraft: what runs once before each calculation of the forces, and
//! changes the numbers that a copy keeps.
//!
//! All components of all [channels](Channel) become one [`Program`] on the registers of the
//! aircraft. What has to last from one run to the next is in [slots](Slot): registers that get
//! their number from the state before a run and give it back afterwards. So a component can read
//! what an earlier one wrote in the same run, several can write the same number, and a channel
//! that does not run leaves everything as it was. Nothing else lasts, because many copies share
//! the registers.
//!
//! A run comes at the end of a step, with the motion that the step reached. The forces of the next
//! step then use what it wrote. This is the order of JSBSim, and
//! `docs/notes/jsbsim-controls.md` says what follows from it.

mod logic;
mod timed;

use std::collections::HashMap;
use std::ops::Range;

use rustaerial_math::Real;

pub use logic::Logic;
pub use timed::Timed;

use super::program::{Operation, Program};
use super::registers::{Content, Key, Registers};
use super::view::{Register, Source, View};

/// How old a value of the engine is when a control system reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Age {
    /// That of the motion that the step reached.
    Now,
    /// That of one step before. Zero in the first run.
    Before,
    /// That of two steps before. Zero in the first two runs.
    Earlier,
}

/// Names of JSBSim whose values are there when its control systems run: how they begin. It
/// computes all others later, so control systems see them one step late.
const PRESENT: &[&str] = &[
    "position/",
    "attitude/",
    "atmosphere/",
    "metrics/",
    "simulation/",
    "velocities/u-fps",
    "velocities/v-fps",
    "velocities/w-fps",
    "velocities/p-rad_sec",
    "velocities/q-rad_sec",
    "velocities/r-rad_sec",
    "velocities/pi-rad_sec",
    "velocities/qi-rad_sec",
    "velocities/ri-rad_sec",
    "velocities/v-north-fps",
    "velocities/v-east-fps",
    "velocities/v-down-fps",
    "velocities/h-dot-fps",
    "velocities/ned-velocity-mag-fps",
];
/// Exceptions to that.
const LATE: &[&str] = &["position/distance-from-start", "position/from-start-neu"];
/// These follow from accelerations and forces that are late themselves.
const TWICE_LATE: &[&str] =
    &["accelerations/N", "accelerations/n-pilot", "accelerations/a-pilot", "forces/load-factor"];

impl Age {
    /// How old the value with this name of JSBSim is in a control system.
    #[must_use]
    pub fn of(name: &str) -> Self {
        let begins = |list: &[&str]| list.iter().any(|start| name.starts_with(start));
        if begins(TWICE_LATE) {
            Self::Earlier
        } else if begins(PRESENT) && !begins(LATE) {
            Self::Now
        } else {
            Self::Before
        }
    }
}

/// What a [slot](Slot) keeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Keeps {
    /// The number with this place among the [stored](super::Properties::stored) ones. Everybody
    /// can read and change it by its name.
    Stored(usize),
    /// The number with this place in [`ControlSpec::memory`]. It has no name.
    Memory(usize),
}

/// A register that keeps its number from one run to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    /// The register.
    pub register: Register,
    /// What it keeps.
    pub kept: Keeps,
    /// Whether an operation writes it.
    pub is_written: bool,
}

/// A register that gets a value of the engine before a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seen {
    /// The register.
    pub register: Register,
    /// The value.
    pub view: View,
    /// Whether it is that of the step before.
    pub is_before: bool,
}

/// Components that run together.
#[derive(Clone, Debug, PartialEq)]
pub struct Channel {
    /// It runs in every step that is a multiple of this, and at the start. At least 1.
    pub rate: u32,
    /// It only runs, and counts steps, while this register is not zero.
    pub switch: Option<Register>,
    /// The slot that counts the steps.
    pub counter: Option<Register>,
    /// Its operations in [`ControlSpec::program`].
    pub instructions: Range<usize>,
}

/// The description of the control system of an aircraft.
///
/// To build one, call [`open`](Self::open) for each channel, then add operations to it with
/// [`compute`](Self::compute), [`read`](Self::read) and [`write`](Self::write).
#[derive(Clone, Debug, PartialEq)]
pub struct ControlSpec {
    /// The operations of all channels.
    pub program: Program,
    /// The channels, in the order in which they run.
    pub channels: Vec<Channel>,
    /// The slots.
    pub slots: Vec<Slot>,
    /// What the slots without a name have at the start.
    pub memory: Vec<f64>,
    /// What comes from the engine.
    pub seen: Vec<Seen>,
    /// The time between two runs, which is zero in the runs at the start of a flight. `None` if
    /// nothing uses it.
    pub elapsed: Option<Register>,
    /// The slots that integrate something.
    integrals: Vec<Register>,
    /// The delays in seconds, whose memories have a length that depends on the timestep.
    waits: Vec<Wait>,
    /// How many numbers all delays have, also those in steps.
    delayed: f64,
    /// Where each thing is that is kept or seen.
    places: HashMap<Keeps, usize>,
    sights: HashMap<(Key, bool), Register>,
    /// Values of two steps before, by their register of one step before.
    earlier: HashMap<Register, Register>,
}

/// A delay in seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Wait {
    /// The place of its [`Timed::Delay`] in the program.
    instruction: usize,
    seconds: f64,
    /// The steps between two runs of its channel.
    rate: f64,
    /// The timestep that it was counted for.
    timestep: f64,
}

impl Wait {
    /// How many runs it lasts. Like JSBSim, what is after the point does not count.
    fn runs(&self, timestep: f64) -> f64 {
        (self.seconds / (timestep * self.rate)).floor()
    }
}

/// How many numbers all delays of an aircraft can have.
const MOST_DELAYED: f64 = 1e6;

impl Default for ControlSpec {
    fn default() -> Self {
        Self {
            program: Program::changing(),
            channels: Vec::new(),
            slots: Vec::new(),
            memory: Vec::new(),
            seen: Vec::new(),
            elapsed: None,
            integrals: Vec::new(),
            waits: Vec::new(),
            delayed: 0.0,
            places: HashMap::new(),
            sights: HashMap::new(),
            earlier: HashMap::new(),
        }
    }
}

impl ControlSpec {
    /// Whether there is nothing to run.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.channels.is_empty()
    }

    /// Begins a channel. All operations from here on belong to it, until the next one begins.
    /// `rate` is at least 1.
    pub fn open(&mut self, registers: &mut Registers, rate: u32, switch: Option<Register>) {
        let rate = rate.max(1);
        // It is due at the start.
        let counter = (rate > 1).then(|| self.remember(registers, f64::from(rate)));
        if let Some(counter) = counter {
            self.mark(counter);
        }
        let end = self.program.instructions.len();
        self.channels.push(Channel { rate, switch, counter, instructions: end..end });
    }

    /// Ends the last channel. Call this once everything is in it.
    pub fn close(&mut self) {
        let end = self.program.instructions.len();
        if let Some(channel) = self.channels.last_mut() {
            channel.instructions.end = end;
        }
    }

    /// Adds what has to run after everything else. Call this once, when all channels are closed.
    pub fn finish(&mut self, registers: &mut Registers) {
        if self.earlier.is_empty() {
            return;
        }
        let mut both: Vec<_> = self.earlier.drain().collect();
        both.sort_unstable();
        self.open(registers, 1, None);
        for (before, earlier) in both {
            self.write_slot(earlier, before);
        }
        self.close();
    }

    /// The register with the result of an operation.
    pub fn compute(
        &mut self,
        registers: &mut Registers,
        operation: Operation,
        inputs: &[Register],
    ) -> Register {
        self.program.compute(registers, operation, inputs)
    }

    /// A new slot without a name that begins with this number.
    pub fn remember(&mut self, registers: &mut Registers, start: f64) -> Register {
        self.memory.push(start);
        self.slot(registers, Keeps::Memory(self.memory.len() - 1))
    }

    /// New slots in a row that begin with these numbers. Returns the first one.
    ///
    /// They count as written, because the operations that need them write them.
    pub fn remember_row(&mut self, registers: &mut Registers, starts: &[f64]) -> Option<Register> {
        let all: Vec<_> = starts.iter().map(|start| self.remember(registers, *start)).collect();
        for register in &all {
            self.mark(*register);
        }
        all.first().copied()
    }

    /// The register that keeps a number.
    pub fn slot(&mut self, registers: &mut Registers, kept: Keeps) -> Register {
        if let Some(place) = self.places.get(&kept) {
            return self.slots[*place].register;
        }
        let register = registers.result();
        self.places.insert(kept, self.slots.len());
        self.slots.push(Slot { register, kept, is_written: false });
        register
    }

    /// Puts a number into a slot.
    pub fn write_slot(&mut self, slot: Register, value: Register) {
        self.mark(slot);
        self.program.push(Operation::Copy, [value; 3], slot);
    }

    fn mark(&mut self, register: Register) {
        if let Some(place) = self.place_of(register) {
            self.slots[place].is_written = true;
        }
    }

    fn place_of(&self, register: Register) -> Option<usize> {
        // Registers only grow, and so do those of the slots.
        self.slots.binary_search_by_key(&register, |slot| slot.register).ok()
    }

    /// The register with the value under a name, as it is at this point of the program.
    pub fn read(&mut self, registers: &mut Registers, view: View, age: Age) -> Register {
        match view.source {
            Source::Constant(value) => registers.constant(view.of(value)),
            Source::Stored(place) => {
                let mut value = self.slot(registers, Keeps::Stored(place));
                if view.factor != 1.0 {
                    let factor = registers.constant(view.factor);
                    value = self.compute(registers, Operation::Multiply, &[value, factor]);
                }
                if view.takes_size {
                    value = self.compute(registers, Operation::Absolute, &[value]);
                }
                value
            }
            _ if age == Age::Earlier => {
                let before = self.see(registers, view, true);
                if let Some(earlier) = self.earlier.get(&before) {
                    return *earlier;
                }
                let earlier = self.remember(registers, 0.0);
                self.earlier.insert(before, earlier);
                earlier
            }
            _ => self.see(registers, view, age == Age::Before),
        }
    }

    /// The register of a value of the engine.
    fn see(&mut self, registers: &mut Registers, view: View, is_before: bool) -> Register {
        let key = (Key::of(view), is_before);
        if let Some(register) = self.sights.get(&key) {
            return *register;
        }
        let register = registers.result();
        self.sights.insert(key, register);
        self.seen.push(Seen { register, view, is_before });
        register
    }

    /// Counts a delay of this many runs, before memory is taken for it.
    ///
    /// # Errors
    ///
    /// When all delays together would have too many numbers.
    pub fn add_delay(&mut self, runs: f64) -> Result<(), String> {
        let delayed = self.delayed + runs;
        if !(0.0..=MOST_DELAYED).contains(&delayed) {
            return Err(format!(
                "with this, all delays of the aircraft would need {delayed:.0} numbers, and at \
                 most {MOST_DELAYED} are possible"
            ));
        }
        self.delayed = delayed;
        Ok(())
    }

    /// Whether this register keeps its number from one run to the next, so that a later operation
    /// can change it.
    #[must_use]
    pub fn is_slot(&self, register: Register) -> bool {
        self.place_of(register).is_some()
    }

    /// Notes that the last operation is a [`Timed::Delay`] of this many seconds, which was counted
    /// for this timestep, in a channel with this rate. Models with another timestep then get a
    /// memory of another length.
    pub fn note_delay(&mut self, seconds: f64, timestep: f64, rate: u32) {
        if let Some(instruction) = self.program.instructions.len().checked_sub(1) {
            self.waits.push(Wait { instruction, seconds, rate: f64::from(rate), timestep });
        }
    }

    /// Whether a delay was counted for another timestep.
    pub(super) fn needs_recount(&self, timestep: f64) -> bool {
        self.waits.iter().any(|wait| wait.timestep != timestep)
    }

    /// Gives each delay in seconds a memory that fits the timestep.
    pub(super) fn recount(
        &mut self,
        registers: &mut Registers,
        timestep: f64,
    ) -> Result<(), String> {
        let change = |wait: &Wait| wait.runs(timestep) - wait.runs(wait.timestep);
        let count = self.delayed + self.waits.iter().map(change).sum::<f64>();
        if !(0.0..=MOST_DELAYED).contains(&count) {
            return Err(format!(
                "with a timestep of {timestep} s, the delays of its control system would need \
                 {count:.0} numbers, and at most {MOST_DELAYED} are possible"
            ));
        }
        self.delayed = count;
        // The registers of the old memories.
        let mut old = Vec::with_capacity(self.waits.len());
        for number in 0..self.waits.len() {
            let Wait { instruction, .. } = self.waits[number];
            self.waits[number].timestep = timestep;
            #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "above")]
            let length = self.waits[number].runs(timestep) as u32;
            let starts = vec![0.0; length as usize + 1];
            let row = self.remember_row(registers, &starts);
            let operation = self.program.instructions.get_mut(instruction);
            if let (Some(row), Some(operation)) = (row, operation)
                && let Operation::Timed(Timed::Delay(before)) = operation.operation
            {
                let (input, count) = Timed::Delay(before).row();
                let start = operation.inputs[input].index();
                old.push(start..start + count);
                operation.operation = Operation::Timed(Timed::Delay(length));
                operation.inputs[input] = row;
            }
        }
        // The old memories stay in the state, but nobody moves them any more. Both lists grow, so
        // one pass is enough.
        old.sort_unstable_by_key(|range| range.start);
        let mut old = old.into_iter().peekable();
        self.slots.retain(|slot| {
            let register = slot.register.index();
            while old.next_if(|range| range.end <= register).is_some() {}
            old.peek().is_none_or(|range| register < range.start)
        });
        Ok(())
    }

    /// A register for a value of the step before that is not known yet.
    /// [`settle`](Self::settle) says later which one it is, or else it stays zero.
    pub fn promise(&mut self, registers: &mut Registers) -> Register {
        let register = registers.result();
        let view = View::plain(Source::Constant(0.0));
        self.seen.push(Seen { register, view, is_before: false });
        register
    }

    /// Says which value a [promised](Self::promise) register has.
    pub fn settle(&mut self, promised: Register, view: View) {
        // Registers only grow, and so do these.
        if let Ok(place) = self.seen.binary_search_by_key(&promised, |seen| seen.register) {
            (self.seen[place].view, self.seen[place].is_before) = (view, true);
        }
    }

    /// Changes the number under a name, from this point of the program on. Returns `false`, and
    /// does nothing, if it is not one that can be changed.
    pub fn write(&mut self, registers: &mut Registers, view: View, value: Register) -> bool {
        let Source::Stored(place) = view.source else { return false };
        if view.takes_size {
            return false;
        }
        let mut value = value;
        if view.factor != 1.0 {
            let size = registers.constant(1.0 / view.factor);
            value = self.compute(registers, Operation::Multiply, &[value, size]);
        }
        let slot = self.slot(registers, Keeps::Stored(place));
        self.write_slot(slot, value);
        true
    }

    /// The time in seconds from one run of a channel with this rate to the next. It never
    /// changes, also not at the start.
    pub fn step(registers: &mut Registers, rate: u32) -> Register {
        registers.timestep(f64::from(rate.max(1)))
    }

    /// The same for an operation that adds up something over time without end.
    pub fn growth_step(registers: &mut Registers, rate: u32) -> Register {
        registers.growth(f64::from(rate.max(1)))
    }

    /// Notes that a slot has an integral, which only rests while what goes into it is zero.
    pub fn note_integral(&mut self, slot: Register) {
        self.integrals.push(slot);
    }

    /// The time that passed since the last step: the timestep, or zero at the start.
    pub fn elapsed(&mut self, registers: &mut Registers) -> Register {
        *self.elapsed.get_or_insert_with(|| registers.result())
    }

    pub(super) fn check<T: Real>(
        &self,
        registers: usize,
        stored: usize,
        contacts: usize,
        engines: usize,
    ) -> Result<(), String> {
        let is_known = |register: Register| register.index() < registers;
        let slots = self.slots.iter().all(|slot| {
            is_known(slot.register)
                && match slot.kept {
                    Keeps::Stored(place) => place < stored,
                    Keeps::Memory(place) => place < self.memory.len(),
                }
        });
        let seen = self.seen.iter().all(|seen| {
            is_known(seen.register)
                && T::from_f64(seen.view.factor).is_finite()
                && match seen.view.source {
                    Source::Constant(value) => T::from_f64(value).is_finite(),
                    Source::Stored(place) => place < stored,
                    Source::Register(register) => is_known(register),
                    Source::Ground(contact, _) => contact < contacts,
                    Source::Engine(engine, _) => engine < engines,
                    Source::Signal(_) | Source::Air(_) | Source::Random { .. } => true,
                    Source::Magnetic(axis) => axis < 3,
                }
        });
        let count = self.program.instructions.len();
        let channels = self.channels.iter().all(|channel| {
            let Range { start, end } = channel.instructions;
            start <= end
                && end <= count
                && channel.rate > 0
                && channel.switch.is_none_or(is_known)
                && channel.counter.is_none_or(is_known)
        });
        let is_right = slots
            && seen
            && channels
            && self.elapsed.is_none_or(is_known)
            && self.program.is_within(registers);
        if !is_right {
            return Err("its control system uses a number that does not exist".into());
        }
        if !self.memory.iter().all(|start| T::from_f64(*start).is_finite()) {
            return Err("its control system remembers a number that is not finite".into());
        }
        Ok(())
    }

    /// `stored` is where the stored numbers are in the state, and `end` where those of the
    /// aircraft end so far. What is remembered is added there. `registers` are all of the
    /// aircraft.
    pub(super) fn compile<T: Real>(
        &self,
        stored: usize,
        end: &mut Vec<T>,
        registers: &[Content],
    ) -> Control {
        let seen = self.seen.iter().map(|seen| {
            let place = end.len();
            if seen.is_before {
                end.push(T::ZERO);
            }
            SeenAt {
                register: seen.register,
                view: seen.view,
                before: seen.is_before.then_some(place),
            }
        });
        let seen = seen.collect();
        let memory = end.len();
        end.extend(self.memory.iter().map(|start| T::from_f64(*start)));
        let place_at = |slot: &Slot| match slot.kept {
            Keeps::Stored(place) => stored + place,
            Keeps::Memory(place) => memory + place,
        };
        let integral = |register| self.place_of(register).map(|at| place_at(&self.slots[at]));
        let integrals = self.integrals.iter().filter_map(|register| integral(*register)).collect();
        let step = |(number, content): (u32, &Content)| {
            let (count, grows) = match *content {
                Content::Timestep(count) => (count, false),
                Content::Growth(count) => (count, true),
                _ => return None,
            };
            Some(StepAt { register: Register(number), count, grows })
        };
        let slots = self.slots.iter().map(|slot| SlotAt {
            register: slot.register,
            place: place_at(slot),
            is_written: slot.is_written,
        });
        Control {
            program: self.program.finished(),
            channels: self.channels.clone(),
            slots: slots.collect(),
            seen,
            elapsed: self.elapsed,
            timesteps: (0..).zip(registers).filter_map(step).collect(),
            integrals,
        }
    }
}

/// A [`Slot`] with the place of its number in [`State::properties`](crate::State::properties).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlotAt {
    /// The register.
    pub register: Register,
    /// The place in the state.
    pub place: usize,
    /// Whether an operation writes it.
    pub is_written: bool,
}

/// A register with the time from one run of a channel to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepAt {
    /// The register.
    pub register: Register,
    /// How many timesteps of the model that is.
    pub count: f64,
    /// Whether something adds up with it without end.
    pub grows: bool,
}

/// What the engine gives to a control system.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeenAt {
    /// The register.
    pub register: Register,
    /// The value.
    pub view: View,
    /// For a value of the step before: where the state keeps it, in SI units.
    pub before: Option<usize>,
}

/// A compiled control system.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Control {
    /// The operations of all channels.
    pub program: Program,
    /// The channels, in the order in which they run.
    pub channels: Vec<Channel>,
    /// What lasts from one run to the next.
    pub slots: Vec<SlotAt>,
    /// What comes from the engine.
    pub seen: Vec<SeenAt>,
    /// The register for the time since the last run, if something uses it.
    pub elapsed: Option<Register>,
    /// The registers with the time from one run to the next. A run that stands for a longer time
    /// changes them.
    pub timesteps: Vec<StepAt>,
    /// The places of its integrals in the state.
    pub integrals: Vec<usize>,
}

impl Control {
    /// Whether there is nothing to run.
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.channels.is_empty()
    }
}
