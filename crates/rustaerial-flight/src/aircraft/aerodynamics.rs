//! The forces of the air on aircraft, in the order that `docs/notes/jsbsim-functions.md`
//! tells.

use rustaerial_math::{Mat3, Real, SpatialForce, Vec3};
use rustaerial_model::aircraft::{
    AeroAxis, AeroFrame, Aircraft, AircraftWork, Part, Signal, Source, run,
};

use super::look::{Look, Results, viewed};
use super::program;

/// How often functions that need each other are computed in the first step.
const ROUNDS: usize = 16;

/// Where the numbers of this part are that every aircraft keeps from the step before, see
/// [`Aircraft::HEAD`].
const LIFT: usize = 4;
const COEFFICIENT: usize = 5;
const HYSTERESIS: usize = 6;

/// Computes the force of the air on the body, in its axes and about its origin.
pub(super) fn apply<T: Real>(look: &Look<'_, T>, work: &mut AircraftWork<T>) {
    let Aircraft { aerodynamics: parts, tables, .. } = look.aircraft;
    if look.has_no_past() {
        begin(look, work);
    }
    let (first, second) = parts.program.instructions.split_at(parts.before_torques);
    // Also without forces, because some functions only give a name to a value.
    run(first, tables, &mut work.registers);
    let mut force = Vec3::ZERO;
    let mut force_at_center = Vec3::ZERO;
    for term in &parts.terms {
        let sum = if term.is_at_center { &mut force_at_center } else { &mut force };
        let value = work.registers[term.value.index()];
        match term.axis {
            AeroAxis::Drag => sum.x -= value,
            AeroAxis::Side => sum.y -= value,
            AeroAxis::Lift => sum.z += value,
            AeroAxis::Roll | AeroAxis::Pitch | AeroAxis::Yaw => {}
        }
    }
    if !parts.terms.is_empty() {
        let axes = axes_of(look, parts.force_frame);
        (force, force_at_center) = (axes * force, axes * force_at_center);
    }
    // Functions of torques can read the forces.
    work.aerodynamics = SpatialForce::new(Vec3::ZERO, force);
    publish_forces(look, work);
    run(second, tables, &mut work.registers);

    let mut torque = Vec3::ZERO;
    for term in &parts.terms {
        let value = work.registers[term.value.index()];
        match term.axis {
            AeroAxis::Roll => torque.x += value,
            AeroAxis::Pitch => torque.y -= value,
            AeroAxis::Yaw => torque.z -= value,
            AeroAxis::Drag | AeroAxis::Side | AeroAxis::Lift => {}
        }
    }
    if !parts.terms.is_empty() {
        let mut point = look.reference_point();
        if let Some(shift) = parts.shift {
            point.x -= work.registers[shift.index()];
        }
        work.aerodynamics = SpatialForce::at_point(force, point)
            + SpatialForce::at_point(force_at_center, look.center);
        work.aerodynamics.angular += match parts.torque_frame {
            AeroFrame::Body => torque,
            frame => axes_of(look, frame) * torque,
        };
    }
    if !parts.after.instructions.is_empty() {
        super::publish(look, Part::Aerodynamics, work);
        program::run(&parts.after, tables, &mut work.registers);
    }
}

/// Turns forces in these axes into those of the body.
fn axes_of<T: Real>(look: &Look<'_, T>, frame: AeroFrame) -> Mat3<T> {
    match frame {
        AeroFrame::Wind => look.wind_axes(),
        AeroFrame::Stability => look.stability_axes(),
        AeroFrame::Body => Mat3::IDENTITY,
    }
}

/// Before the first step nothing is known of the step before. A function that reads another
/// one before its turn gets what that one is now, for which all are computed until nothing
/// changes any more.
#[cold]
fn begin<T: Real>(look: &Look<'_, T>, work: &mut AircraftWork<T>) {
    let Aircraft { aerodynamics: parts, tables, .. } = look.aircraft;
    for _ in 0..ROUNDS {
        program::run(&parts.program, tables, &mut work.registers);
        let mut has_changed = false;
        for load in look.aircraft.loads_of(Part::Accelerations) {
            if let Source::Register(of) = load.view.source {
                let now = work.registers[of.index()];
                let before = &mut work.registers[load.register.index()];
                // NaN differs from itself, but the rounds have an end.
                has_changed |= *before != now;
                *before = now;
            }
        }
        if !has_changed {
            break;
        }
    }
}

/// Gives the registers that show a force of the air what it is now. The torques and what
/// follows from them are not known yet.
fn publish_forces<T: Real>(look: &Look<'_, T>, work: &mut AircraftWork<T>) {
    for load in look.aircraft.loads_of(Part::Aerodynamics) {
        if let Source::Signal(
            Signal::AeroForceX
            | Signal::AeroForceY
            | Signal::AeroForceZ
            | Signal::StabilityForceX
            | Signal::StabilityForceZ,
        ) = load.view.source
        {
            let value = viewed(look, &load.view, Some(Results { work, accelerations: &[] }));
            work.registers[load.register.index()] = value;
        }
    }
}

/// Notes what this part needs in the next step.
pub(super) fn remember<T: Real>(look: &Look<'_, T>, work: &AircraftWork<T>, next: &mut [T]) {
    let start = look.aircraft.numbers.start;
    next[start + LIFT] = look.lift(work);
    next[start + COEFFICIENT] = signal(look, Signal::LiftCoefficientSquared, None);
    next[start + HYSTERESIS] = signal(look, Signal::StallHysteresis, None);
}

/// A value that only this part knows. It has the lift of the step before, or that of `work`
/// in the first step.
pub(super) fn signal<T: Real>(
    look: &Look<'_, T>,
    signal: Signal,
    work: Option<&AircraftWork<T>>,
) -> T {
    let remembered = |place: usize| look.numbers()[look.aircraft.numbers.start + place];
    match signal {
        Signal::LiftCoefficientSquared => {
            let force = look.signal(Signal::DynamicForce);
            // At a small speed the lift of the step before gives huge values. The limit is
            // that of JSBSim, 1 lbf/ft2.
            let limit = T::from_f64(0.453_592_37 * 9.806_65 / (0.3048 * 0.3048));
            if look.signal(Signal::DynamicPressure) <= limit || force == T::ZERO {
                return remembered(COEFFICIENT);
            }
            let first = work.filter(|_| look.has_no_past());
            let lift = first.map_or_else(|| remembered(LIFT), |work| look.lift(work));
            let coefficient = lift / force;
            coefficient * coefficient
        }
        Signal::StallHysteresis => match look.aircraft.aerodynamics.hysteresis {
            Some([attached, stalled]) if attached != 0.0 && stalled != 0.0 => {
                let alpha = look.signal(Signal::Alpha);
                if alpha > T::from_f64(stalled) {
                    T::ONE
                } else if alpha < T::from_f64(attached) {
                    T::ZERO
                } else {
                    remembered(HYSTERESIS)
                }
            }
            _ => T::ZERO,
        },
        _ => {
            let stall = look.aircraft.stall_angle.map_or(T::ZERO, |place| look.stored(place));
            let (alpha, near) = (look.signal(Signal::Alpha), T::from_f64(0.85));
            if stall == T::ZERO || alpha <= near * stall {
                return T::ZERO;
            }
            T::from_f64(10.0) * (alpha / stall - near)
        }
    }
}
