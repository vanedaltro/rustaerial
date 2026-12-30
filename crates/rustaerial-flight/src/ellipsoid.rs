//! The ellipsoid model of the chapter "Fluid forces" in MuJoCo's documentation,
//! <https://mujoco.readthedocs.io/en/stable/computation/fluid.html>.
//!
//! The angular drag, the limits below which something counts as zero, and the
//! quadrature of the added mass are adapted from MuJoCo 4.2.0
//! (`engine_passive.c` and `engine_setconst.c`), because the documentation does
//! not settle them. The derivatives are our own.
//!
//! Copyright 2021 `DeepMind` Technologies Limited, Apache License 2.0; see
//! `THIRD-PARTY.md`.

use std::f64::consts::PI;

use rustaerial_math::{
    Frame, MINIMUM, Mat3, Real, SpatialForce, SpatialMatrix, SpatialMotion, Vec3,
};
use rustaerial_model::Ellipsoid;

use crate::fluid::Fluid;

/// What the forces need of an ellipsoid. Vectors are along its axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Shape<T> {
    /// Its pose in the body.
    pub frame: Frame<T>,
    /// The volume of the fluid that moves along when it moves.
    added_volume: Vec3<T>,
    /// The same for turning: moment of inertia divided by density.
    added_moment: Vec3<T>,
    /// The volume times the Magnus coefficient.
    magnus: T,
    kutta_lift: T,
    blunt_drag: T,
    slender_drag: T,
    /// Resistance to turning divided by density.
    angular_drag: Vec3<T>,
    /// `(r_y r_z, r_z r_x, r_x r_y)^2`, with the largest semi-axis as unit of
    /// length: `q` in the formulas.
    areas: Vec3<T>,
    /// The area of a circle around the largest semi-axis.
    circle: T,
    /// The largest area seen from any side.
    largest_area: T,
    /// The diameter of the sphere used for slow flow.
    diameter: T,
}

/// The flow along the velocity, without its speed.
struct Flow<T> {
    speed: T,
    /// The direction `u`, or zero if there is no velocity.
    direction: Vec3<T>,
    /// `q u`, for each axis.
    normal: Vec3<T>,
    /// `u . q u`
    p: T,
    /// `|q u|^2`
    m: T,
    /// The area that the ellipsoid covers, seen along the velocity.
    area: T,
}

impl<T: Real> Shape<T> {
    pub fn new(ellipsoid: &Ellipsoid<T>) -> Self {
        // Not in a loop, so 64 bit costs nothing and avoids loss of digits.
        let Vec3 { x, y, z } = ellipsoid.semi_axes.cast::<f64>();
        let coefficients = &ellipsoid.coefficients;
        let volume = 4.0 / 3.0 * PI * x * y * z;
        let largest = x.max(y).max(z);
        let smallest = x.min(y).min(z);
        let middle = x + y + z - largest - smallest;

        // The moment of the volume swept by turning about an axis.
        let swept = |along: f64, a: f64, b: f64| 8.0 / 15.0 * PI * along * a.max(b).powi(4);
        let most = swept(middle, largest, largest);
        let angular = coefficients.angular_drag.to_f64();
        let slender = coefficients.slender_drag.to_f64();
        let drag = |own: f64| angular * own + slender * (most - own);
        let square = |a: f64, b: f64| (a / largest * (b / largest)).powi(2);

        let (added_volume, added_moment) = added_mass([x, y, z]);
        Self {
            frame: Frame::new(ellipsoid.attitude, ellipsoid.position),
            added_volume: (Vec3::from_array(added_volume) * volume).cast(),
            added_moment: (Vec3::from_array(added_moment) * volume).cast(),
            magnus: coefficients.magnus_lift * T::from_f64(volume),
            kutta_lift: coefficients.kutta_lift,
            blunt_drag: coefficients.blunt_drag,
            slender_drag: coefficients.slender_drag,
            angular_drag: Vec3::new(
                drag(swept(x, y, z)),
                drag(swept(y, z, x)),
                drag(swept(z, x, y)),
            )
            .cast(),
            areas: Vec3::new(square(y, z), square(z, x), square(x, y)).cast(),
            circle: T::from_f64(PI * largest * largest),
            largest_area: T::from_f64(PI * largest * middle),
            diameter: T::from_f64(2.0 / 3.0 * (x + y + z)),
        }
    }

    fn flow(&self, velocity: Vec3<T>) -> Flow<T> {
        let speed = velocity.norm();
        let direction = unit(velocity, speed, T::from_f64(MINIMUM));
        let normal = self.areas.component_mul(direction);
        let p = direction.dot(normal);
        let m = normal.dot(normal);
        let area = if has_area(p) { self.circle * (m / p).sqrt() } else { T::ZERO };
        Flow { speed, direction, normal, p, m, area }
    }

    /// The Stokes drag for turning and for moving.
    fn slow(&self, viscosity: T) -> (T, T) {
        let d = self.diameter;
        (T::PI * viscosity * d * d * d, T::from_f64(3.0) * T::PI * viscosity * d)
    }

    /// The factor of the square of the speed in the drag, divided by density.
    fn drag(&self, flow: &Flow<T>) -> T {
        self.blunt_drag * flow.area + self.slender_drag * (self.largest_area - flow.area)
    }

    /// The torque and force of the fluid for a velocity relative to it, both in
    /// the axes of the ellipsoid and about its centre.
    pub fn force(&self, velocity: &SpatialMotion<T>, fluid: Fluid<T>) -> SpatialForce<T> {
        let Fluid { density, viscosity } = fluid;
        let SpatialMotion { angular: w, linear: v } = *velocity;
        let (slow_turn, slow_move) = self.slow(viscosity);
        let flow = self.flow(v);
        let u = flow.direction;

        // The momentum of the fluid that moves along, without the part that
        // depends on acceleration, which MuJoCo leaves out as well.
        let momentum = self.added_volume.component_mul(v);
        let spin = self.added_moment.component_mul(w);
        let turning = self.angular_drag.component_mul(w).norm();
        let torque = momentum.cross(v) + spin.cross(w) - w * turning;

        let magnus = w.cross(v) * self.magnus;
        let drag = v * (flow.speed * self.drag(&flow));
        let mut force = momentum.cross(w) + magnus - drag;
        if has_area(flow.p) {
            // The documentation has (normal x v) x v times area and angle. With
            // the triple product written out, much of that cancels.
            let factor = self.kutta(&flow) * flow.speed * flow.speed;
            force += (u * flow.p - flow.normal) * factor;
        }
        SpatialForce::new(torque * density - w * slow_turn, force * density - v * slow_move)
    }

    fn kutta(&self, flow: &Flow<T>) -> T {
        self.kutta_lift * self.circle * (flow.p / flow.m).sqrt()
    }

    /// The derivative of [`force`](Self::force) by the velocity.
    pub fn derivative(&self, velocity: &SpatialMotion<T>, fluid: Fluid<T>) -> SpatialMatrix<T> {
        let Fluid { density, viscosity } = fluid;
        let SpatialMotion { angular: w, linear: v } = *velocity;
        let (slow_turn, slow_move) = self.slow(viscosity);
        let flow = self.flow(v);
        let Flow { speed, direction: u, normal, p, m, area } = flow;

        let momentum = Mat3::skew(self.added_volume.component_mul(v));
        let spin = Mat3::skew(self.added_moment.component_mul(w));

        let against = self.angular_drag.component_mul(w);
        let turning = against.norm();
        let slope = self.angular_drag.component_mul(unit(against, turning, T::ZERO));
        let angular_to_torque = spin
            - scale_columns(Mat3::skew(w), self.added_moment)
            - Mat3::IDENTITY * turning
            - Mat3::outer(w, slope);

        let mut linear_to_force = Mat3::skew(w) * self.magnus
            - scale_columns(Mat3::skew(w), self.added_volume)
            - (Mat3::IDENTITY + Mat3::outer(u, u)) * (speed * self.drag(&flow));
        if has_area(p) {
            // `p`, `m` and the area depend on the direction only. With
            // q2 = q q u: grad(p) = 2 q u, grad(m) = 2 q2, both at speed 1.
            let bend = self.areas.component_mul(normal) * (T::ONE / m) - normal * (T::ONE / p);
            let more = (self.blunt_drag - self.slender_drag) * area * speed;
            linear_to_force -= Mat3::outer(u, bend) * more;

            // Lift is a homogeneous function of degree 2 of the velocity.
            let lift = u * p - normal;
            let shape = Mat3::IDENTITY * p - Mat3::diagonal(self.areas)
                + (Mat3::outer(u, normal) - Mat3::outer(normal, u)) * T::TWO
                - Mat3::outer(lift, bend + u);
            linear_to_force += shape * (self.kutta(&flow) * speed);
        }

        SpatialMatrix {
            angular_to_torque: angular_to_torque * density - Mat3::IDENTITY * slow_turn,
            linear_to_torque: (momentum - scale_columns(Mat3::skew(v), self.added_volume))
                * density,
            angular_to_force: (momentum - Mat3::skew(v) * self.magnus) * density,
            linear_to_force: linear_to_force * density - Mat3::IDENTITY * slow_move,
        }
    }
}

/// Whether the area has a direction. It has none without velocity, and MuJoCo
/// also takes it as zero for a needle that flies along its axis.
fn has_area<T: Real>(p: T) -> bool {
    p > T::from_f64(MINIMUM)
}

/// A vector divided by its length, or zero if the length is not above `limit`.
fn unit<T: Real>(vector: Vec3<T>, length: T, limit: T) -> Vec3<T> {
    if length > limit { vector * (T::ONE / length) } else { Vec3::ZERO }
}

/// The matrix times a diagonal matrix.
fn scale_columns<T: Real>(m: Mat3<T>, d: Vec3<T>) -> Mat3<T> {
    Mat3::from_rows(m.x.component_mul(d), m.y.component_mul(d), m.z.component_mul(d))
}

/// The added mass and added moments of inertia of an ellipsoid with these
/// semi-axes, divided by the mass of the fluid that it displaces.
///
/// L. B. Tuckerman, "Inertia factors of ellipsoids for use in airship design",
/// NACA report 210, 1925, as in MuJoCo's documentation.
pub(crate) fn added_mass(axes: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    // Prevents division by zero, with the size that MuJoCo uses.
    const LIMIT: f64 = 1e-14;
    let kappa = [0, 1, 2].map(|i| kappa(axes[i], axes[(i + 1) % 3], axes[(i + 2) % 3]));
    let mass = kappa.map(|k| k / (2.0 - k).max(LIMIT));
    let moment = [0, 1, 2].map(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        let (b, c) = (axes[j] * axes[j], axes[k] * axes[k]);
        let difference = kappa[j] - kappa[k];
        // Both parts of the fraction have the same sign.
        let below = (2.0 * (b - c) + (b + c) * difference).abs().max(LIMIT);
        (b - c).powi(2) * difference.abs() / below / 5.0
    });
    (mass, moment)
}

/// The integral over `l` from 0 to infinity of
/// `a b c / sqrt((a^2 + l)^3 (b^2 + l) (c^2 + l))`.
///
/// MuJoCo uses the 15-point Gauss-Kronrod rule after the change of variables
/// `l = x^3 / (1 - x)^2`. For thin shapes it differs from the exact integral, so
/// a better rule would give other forces than MuJoCo.
fn kappa(a: f64, b: f64, c: f64) -> f64 {
    /// Points between 0 and 1/2 and their weights. Each stands for a second point
    /// at the same distance from 1. MuJoCo rounds both to eight digits, and so
    /// do we.
    const RULE: [(f64, f64); 7] = [
        (0.00427231, 0.01146766),
        (0.02544604, 0.03154605),
        (0.06756779, 0.05239501),
        (0.12923441, 0.07032663),
        (0.20695638, 0.08450236),
        (0.29707742, 0.09517529),
        (0.39610752, 0.10221647),
    ];
    const MIDDLE_WEIGHT: f64 = 0.10474107;
    // Brings `l` to the size of the squared axes.
    let scale = (a.powi(3) * b * c).powf(0.4);
    let term = |x: f64| {
        let rest = 1.0 - x;
        let l = scale * x.powi(3) / rest.powi(2);
        let slope = scale * x.powi(2) * (3.0 - x) / rest.powi(3);
        let [a, b, c] = [a, b, c].map(|axis| 1.0 + l / (axis * axis));
        slope / (a * (a * b * c).sqrt())
    };
    let pairs = RULE.map(|(x, weight)| weight * (term(x) + term(1.0 - x)));
    (MIDDLE_WEIGHT * term(0.5) + pairs.iter().sum::<f64>()) / (a * a)
}
