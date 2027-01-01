//! Other forces from outside on aircraft.

use rustaerial_math::{Real, SpatialForce, Vec3};
use rustaerial_model::aircraft::{AircraftWork, ExternalForce, ExternalFrame};

use super::look::Look;
use super::program;

/// Computes these forces on the body, in its axes and about its origin.
pub(super) fn apply<T: Real>(look: &Look<'_, T>, work: &mut AircraftWork<T>) {
    let parts = &look.aircraft.external;
    program::run(&parts.program, &look.aircraft.tables, &mut work.registers);
    for ExternalForce { frame, direction, place, size } in &parts.forces {
        let vector = |first: usize| {
            let [x, y, z] = [0, 1, 2].map(|axis| look.stored(first + axis));
            Vec3::new(x, y, z)
        };
        let force = vector(*direction) * work.registers[size.index()];
        let force = match frame {
            ExternalFrame::Body => force,
            ExternalFrame::Local => look.in_body(Vec3::new(force.x, -force.y, -force.z)),
            ExternalFrame::Wind => look.wind_axes() * force,
        };
        work.external += match place {
            Some(place) => {
                SpatialForce::at_point(force, look.aircraft.geometry.to_body(vector(*place)))
            }
            None => SpatialForce { angular: force, linear: Vec3::ZERO },
        };
    }
}
