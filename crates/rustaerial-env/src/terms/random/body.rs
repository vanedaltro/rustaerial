//! The mass of vehicles and how it is spread.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::State;

use super::{FACTOR, draw_vector};
use crate::registry::{Entry, Randomise};
use crate::{Distribution, Draw, Setup};

pub(super) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    vec![
        Entry {
            name: "mass",
            summary: "Multiplies the mass and the inertia of each vehicle by the same `factor`",
            make: |settings, _| {
                let factor = Distribution::read(settings, "factor", [0.9, 1.1], FACTOR)?;
                Ok(Box::new(Mass(factor)))
            },
        },
        Entry {
            name: "inertia",
            summary: "Spreads the mass of each body along each of its main axes: `factor` \
                      multiplies the mean square of the distance from the centre",
            make: |settings, _| {
                let factor = Distribution::read(settings, "factor", [0.8, 1.2], FACTOR)?;
                Ok(Box::new(Inertia(factor)))
            },
        },
        Entry {
            name: "center_of_mass",
            summary: "Moves the centre of mass of the main body of each vehicle by `offset` in m \
                      along each axis",
            make: |settings, _| {
                let offset = Distribution::read(settings, "offset", [-0.005, 0.005], [-1e3, 1e3])?;
                Ok(Box::new(CenterOfMass(offset)))
            },
        },
    ]
}

struct Mass(Distribution);

impl<T: Real> Randomise<T> for Mass {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let factor = self.0.draw(&mut draw.for_vehicle(agent));
            for body in &mut state.masses[vehicle.bodies.clone()] {
                body.mass *= factor;
                body.principal = body.principal * factor;
            }
        }
    }
}

struct Inertia(Distribution);

impl<T: Real> Randomise<T> for Inertia {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let factors = draw_vector(&self.0, &mut draw.for_vehicle(agent));
            for body in &mut state.masses[vehicle.bodies.clone()] {
                body.principal = spread(body.principal, factors);
            }
        }
    }
}

/// The moment about an axis is the integral of the squares of the distances along the two
/// others. Those integrals can have any factors, but the moments cannot: none may be larger
/// than the sum of the others.
fn spread<T: Real>(principal: Vec3<T>, factors: Vec3<T>) -> Vec3<T> {
    let half = (principal.x + principal.y + principal.z) * T::HALF;
    let along = Vec3::splat(half) - principal;
    // Rounding can make that of a flat plate negative.
    let clean = |value: T| value.select_less(T::ZERO, T::ZERO, value);
    let along = Vec3::new(clean(along.x), clean(along.y), clean(along.z)).component_mul(factors);
    Vec3::new(along.y + along.z, along.x + along.z, along.x + along.y)
}

struct CenterOfMass(Distribution);

impl<T: Real> Randomise<T> for CenterOfMass {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let offset = draw_vector(&self.0, &mut draw.for_vehicle(agent));
            state.masses[vehicle.bodies.start].center += offset;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box with the sides a, b and c and the mass m has the moments m (b^2 + c^2) / 12 and so
    /// on. Twice the mean square along x is the box with the side a sqrt(2).
    #[test]
    fn a_box_with_another_length_has_the_inertia_of_that_box() {
        let moments = |a: f64, b: f64, c: f64| {
            Vec3::new(b * b + c * c, a * a + c * c, a * a + b * b) * (3.0 / 12.0)
        };
        let found = spread(moments(1.0, 2.0, 0.0), Vec3::new(2.0, 1.0, 5.0));
        let expected = moments(2.0_f64.sqrt(), 2.0, 0.0);
        assert!((found - expected).norm() < 1e-15, "{found:?} {expected:?}");
    }
}
