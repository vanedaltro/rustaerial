//! Runs the control systems of aircraft.

use rustaerial_math::Real;
use rustaerial_model::aircraft::{
    AircraftWork, Channel, Control, Operation, Register, Source, Timed, run,
};

use super::look::{Look, viewed};
use super::magnetic::Magnetic;
use super::{Results, within_range};

/// Runs the channels that are due. `look` is at the motion that the last step reached, and `next`
/// has the numbers of all aircraft, which this changes.
pub(super) fn apply<T: Real>(
    look: &Look<'_, T>,
    magnetic: Option<&Magnetic<T>>,
    work: &mut AircraftWork<T>,
    elapsed: T,
    next: &mut [T],
) {
    let control = &look.aircraft.control;
    let registers = &mut work.registers;
    for slot in &control.slots {
        registers[slot.register.index()] = next[slot.place];
    }
    for seen in &control.seen {
        registers[seen.register.index()] = match (seen.before, seen.view.source) {
            (Some(place), _) => seen.view.of(next[place]),
            (None, Source::Magnetic(axis)) => {
                let field = magnetic.map_or(T::ZERO, |magnetic| magnetic.along(look, axis));
                seen.view.of(field)
            }
            _ => viewed(look, &seen.view, None),
        };
    }
    if let Some(register) = control.elapsed {
        registers[register.index()] = elapsed;
    }
    let is_long = elapsed > look.input.model.options().timestep;
    for channel in &control.channels {
        if is_due(channel, elapsed, is_long, registers) {
            let instructions = &control.program.instructions[channel.instructions.clone()];
            run(instructions, &look.aircraft.tables, registers);
        }
    }
    if is_long {
        end_delays(control, registers);
    }
    for slot in control.slots.iter().filter(|slot| slot.is_written) {
        next[slot.place] = within_range(registers[slot.register.index()]);
    }
}

/// Lets everything that is on its way through a delay arrive: after a long time, all of it is what
/// went in last.
#[cold]
fn end_delays<T: Real>(control: &Control, registers: &mut [T]) {
    for instruction in &control.program.instructions {
        if let Operation::Timed(Timed::Delay(length)) = instruction.operation {
            let [input, place, is_held] = instruction.inputs.map(Register::index);
            if registers[is_held] == T::ZERO {
                let newest = registers[input];
                registers[place] = T::ZERO;
                registers[place + 1..][..length as usize].fill(newest);
            }
        }
    }
}

/// Counts the steps of a channel, and says whether it runs in this one.
fn is_due<T: Real>(channel: &Channel, elapsed: T, is_long: bool, registers: &mut [T]) -> bool {
    if channel.switch.is_some_and(|switch| registers[switch.index()] == T::ZERO) {
        return false;
    }
    if is_long {
        return true;
    }
    let Some(counter) = channel.counter else { return true };
    let count = &mut registers[counter.index()];
    let rate = T::from_f64(f64::from(channel.rate));
    // The runs at the start do not count.
    if elapsed != T::ZERO {
        *count = if *count >= rate { T::ONE } else { *count + T::ONE };
    }
    *count >= rate
}

/// Notes what control systems see one step late. `next` is as in [`apply`].
pub(super) fn remember<T: Real>(look: &Look<'_, T>, results: Results<'_, T>, next: &mut [T]) {
    for seen in &look.aircraft.control.seen {
        if let Some(place) = seen.before {
            next[place] = within_range(look.read(seen.view.source, Some(results)));
        }
    }
}
