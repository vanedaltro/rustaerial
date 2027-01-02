use rustaerial_math::{
    Frame, MINIMUM, Mat3, Real, SpatialForce, SpatialMatrix, SpatialMotion, Vec3,
};
use rustaerial_model::{ForceStage, Forces, MassProperties, Model, StageInput};

use crate::air::Flow;
use crate::ellipsoid::Shape;

/// Density in kg/m^3 and viscosity in Pa s.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fluid<T> {
    pub density: T,
    pub viscosity: T,
}

/// MuJoCo's two simple models of the force of a fluid on a moving body, for
/// [`StageKind::Air`](rustaerial_model::StageKind::Air).
///
/// A body with ellipsoids gets one force for each of them, with drag, lift and
/// the effect of the fluid that moves along. Any other body is treated as the
/// box that has its mass and moments of inertia, with drag only. A body without
/// mass gets no force, even if it has ellipsoids, as in MuJoCo. The box follows
/// the mass in the state, which can change. A body with [`AreaDrag`](crate::AreaDrag)
/// or the forces of an aircraft gets none of this, so that its drag does not count twice.
///
/// Density, viscosity and wind are those of the model's
/// [`Options`](rustaerial_model::Options), the same everywhere. If the model has an
/// [atmosphere](rustaerial_model::air::AtmosphereSpec), those of the air at the altitude of the
/// body take the place of a density and a viscosity above zero, and wind can differ from place
/// to place.
#[derive(Clone, Debug, PartialEq)]
pub struct SimpleFluid<T> {
    /// By the number of the ellipsoid in the model.
    shapes: Vec<Shape<T>>,
    /// By the number of the body: whether it has other drag instead.
    is_replaced: Vec<bool>,
}

impl<T: Real> SimpleFluid<T> {
    /// Prepares the forces for a model. `None` if density and viscosity are both
    /// zero, because then there are none.
    #[must_use]
    pub fn new(model: &Model<T>) -> Option<Self> {
        let options = model.options();
        if options.density == T::ZERO && options.viscosity == T::ZERO {
            return None;
        }
        let mut is_replaced = vec![false; model.bodies().len()];
        for drag in model.drags() {
            is_replaced[drag.body] = true;
        }
        for aircraft in model.aircraft() {
            is_replaced[aircraft.body] = true;
        }
        Some(Self { shapes: model.ellipsoids().iter().map(Shape::new).collect(), is_replaced })
    }
}

impl<T: Real> ForceStage<T> for SimpleFluid<T> {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let flow = Flow::new(input);
        let wants_damping = forces.wants_damping();
        let bodies = input.model.bodies().iter().zip(&input.state.masses).zip(input.bodies);
        let loads = forces.bodies_mut().iter_mut().zip(&self.is_replaced);
        let all = loads.zip(bodies).enumerate().skip(1);
        for (number, ((load, is_replaced), ((body, mass), motion))) in all {
            if *is_replaced || mass.mass < T::from_f64(MINIMUM) {
                continue;
            }
            let fluid = flow.fluid(number, mass.center);
            // The velocity through the air, in the axes of the frame.
            let through_air = |frame: &Frame<T>| {
                let wind = flow.velocity(number, frame.position);
                let linear = motion.air_velocity(frame.position, wind);
                let turn = |v| frame.rotation.transpose_mul(v);
                SpatialMotion::new(turn(motion.velocity.angular), turn(linear))
            };
            if body.ellipsoids.is_empty() {
                let frame = Frame::new(mass.attitude, mass.center);
                let (force, damping) = inertia_box(mass, &through_air(&frame), fluid);
                load.add_from(&frame, force, wants_damping.then_some(&damping));
                continue;
            }
            // A model other than that of `new` may have more; they get no force.
            for shape in self.shapes.get(body.ellipsoids.clone()).unwrap_or_default() {
                let velocity = through_air(&shape.frame);
                let damping = wants_damping.then(|| -shape.derivative(&velocity, fluid));
                load.add_from(&shape.frame, shape.force(&velocity, fluid), damping.as_ref());
            }
        }
    }
}

/// The force on the box with the same mass and moments of inertia, and its
/// damping, which is diagonal. All in the axes of the box, about its centre.
///
/// "Inertia model" in the chapter "Fluid forces" of MuJoCo's documentation. The
/// formulas there use half the sides, these the whole sides.
pub(crate) fn inertia_box<T: Real>(
    mass: &MassProperties<T>,
    velocity: &SpatialMotion<T>,
    fluid: Fluid<T>,
) -> (SpatialForce<T>, SpatialMatrix<T>) {
    let n = T::from_f64;
    let Fluid { density, viscosity } = fluid;
    let Vec3 { x: ix, y: iy, z: iz } = mass.principal;
    let side = |moments: T| {
        // Rounding can make the moments of a flat plate negative.
        let moments = moments.select_less(n(MINIMUM), n(MINIMUM), moments);
        (moments / mass.mass * n(6.0)).sqrt()
    };
    let (x, y, z) = (side(iy + iz - ix), side(ix + iz - iy), side(ix + iy - iz));

    // Stokes drag of a sphere with the mean side as its diameter.
    let diameter = (x + y + z) / n(3.0);
    let slow_turn = T::PI * diameter * diameter * diameter * viscosity;
    let slow_move = n(3.0) * T::PI * diameter * viscosity;

    // Drag at high speed: `quadratic * |v| * v` for each axis alone.
    let fourth = |side: T| side * side * side * side;
    let turn = Vec3::new(
        x * (fourth(y) + fourth(z)),
        y * (fourth(x) + fourth(z)),
        z * (fourth(x) + fourth(y)),
    ) * (density / n(64.0));
    let translation = Vec3::new(y * z, x * z, x * y) * (density * T::HALF);

    let size = |v: Vec3<T>| Vec3::new(v.x.abs(), v.y.abs(), v.z.abs());
    let turn = turn.component_mul(size(velocity.angular));
    let translation = translation.component_mul(size(velocity.linear));
    let force = SpatialForce::new(
        -(turn + Vec3::splat(slow_turn)).component_mul(velocity.angular),
        -(translation + Vec3::splat(slow_move)).component_mul(velocity.linear),
    );
    let damping = SpatialMatrix {
        angular_to_torque: Mat3::diagonal(turn * T::TWO + Vec3::splat(slow_turn)),
        linear_to_force: Mat3::diagonal(translation * T::TWO + Vec3::splat(slow_move)),
        ..SpatialMatrix::ZERO
    };
    (force, damping)
}
