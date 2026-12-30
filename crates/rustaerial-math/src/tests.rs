//! Every test runs in 32 and 64 bit.
//!
//! Tolerances are multiples of the machine epsilon. Each operation rounds by at
//! most half an epsilon of its result, so `n` operations on numbers up to `s`
//! are off by at most about `n * s / 2` epsilon.
//!
//! "MuJoCo" marks numbers printed by the `mju_` functions of MuJoCo 4.2.0 for
//! the same input, with 17 digits.

use crate::*;

macro_rules! both {
    ($($name:ident),+ $(,)?) => {
        mod single {
            $(#[test] fn $name() { super::$name::<f32>(); })+
        }
        mod double {
            $(#[test] fn $name() { super::$name::<f64>(); })+
        }
    };
}

both!(
    published_quaternion_products,
    published_vector_rotations,
    quaternions_agree_with_mujoco,
    attitude_update_is_exact,
    rotation_vector_and_back,
    special_quaternions,
    matrix_to_quaternion_and_back,
    frames_and_spatial_transforms,
    published_cuboid_inertia,
    inertia_shift_and_momentum,
    cross_products_are_dual,
    symmetric_matrices,
    published_eigenvalues,
    spatial_inertia_matches_its_definition,
    selection,
);

fn n<T: Real>(value: f64) -> T {
    T::from_f64(value)
}

fn v<T: Real>(x: f64, y: f64, z: f64) -> Vec3<T> {
    Vec3::new(n(x), n(y), n(z))
}

fn q<T: Real>(w: f64, x: f64, y: f64, z: f64) -> Quat<T> {
    Quat::new(n(w), n(x), n(y), n(z))
}

#[track_caller]
fn close<T: Real, const N: usize>(ours: [T; N], expected: [f64; N], epsilons: f64) {
    for (ours, expected) in ours.into_iter().zip(expected) {
        let error = (ours.to_f64() - expected).abs();
        let limit = epsilons * T::EPSILON.to_f64();
        assert!(error <= limit, "{ours} instead of {expected}: {error:e} > {limit:e}");
    }
}

#[track_caller]
fn close_vectors<T: Real>(ours: Vec3<T>, expected: Vec3<T>, epsilons: f64) {
    close(ours.to_array(), expected.cast::<f64>().to_array(), epsilons);
}

#[track_caller]
fn close_forces<T: Real>(ours: SpatialForce<T>, expected: SpatialForce<T>, epsilons: f64) {
    close_vectors(ours.angular, expected.angular, epsilons);
    close_vectors(ours.linear, expected.linear, epsilons);
}

#[track_caller]
fn close_motions<T: Real>(ours: SpatialMotion<T>, expected: SpatialMotion<T>, epsilons: f64) {
    close_vectors(ours.angular, expected.angular, epsilons);
    close_vectors(ours.linear, expected.linear, epsilons);
}

fn attitude<T: Real>() -> Quat<T> {
    q(0.9, 0.1, -0.3, 0.2).normalized()
}

fn motions<T: Real>() -> [SpatialMotion<T>; 2] {
    [
        SpatialMotion::new(v(0.1, 0.2, 0.3), v(0.4, 0.5, 0.6)),
        SpatialMotion::new(v(-0.7, 0.4, 0.2), v(0.3, -0.9, 0.5)),
    ]
}

/// Examples of `quatmultiply` in the documentation of the MATLAB Aerospace
/// Toolbox.
fn published_quaternion_products<T: Real>() {
    let a = q::<T>(1.0, 0.0, 1.0, 0.0);
    close((a * q(1.0, 0.5, 0.5, 0.75)).to_array(), [0.5, 1.25, 1.5, 0.25], 0.0);
    close((a * a).to_array(), [0.0, 0.0, 2.0, 0.0], 0.0);
    // Sums of two rounded numbers, each up to 2.
    close((a * q(2.0, 1.0, 0.1, 0.1)).to_array(), [1.9, 1.1, 2.1, -0.9], 2.0);
}

/// Examples of `quatrotate` in the same documentation. It turns the axes, not
/// the vector, which is our `inverse_rotate`.
fn published_vector_rotations<T: Real>() {
    let a = q::<T>(1.0, 0.0, 1.0, 0.0).normalized();
    // About 20 operations on numbers up to 8.
    close(a.inverse_rotate(v(1.0, 1.0, 1.0)).to_array(), [-1.0, 1.0, 1.0], 20.0);
    close(a.inverse_rotate(v(2.0, 3.0, 4.0)).to_array(), [-4.0, 3.0, 2.0], 80.0);
    // Printed with four digits, so it is off by up to half of the last one.
    let b = q::<T>(1.0, 0.5, 0.3, 0.1).normalized();
    let digits = 0.51e-4 / T::EPSILON.to_f64();
    close(b.inverse_rotate(v(1.0, 1.0, 1.0)).to_array(), [0.8519, 1.4741, 0.3185], digits);
    close(b.inverse_rotate(v(2.0, 3.0, 4.0)).to_array(), [1.3333, 5.1333, 0.9333], digits);
}

fn quaternions_agree_with_mujoco<T: Real>() {
    let a = attitude::<T>();
    let b = q::<T>(0.2, -0.7, 0.4, 0.5).normalized();
    let product =
        [0.2857182850463974, -0.8889013312554587, 0.11640374575964338, 0.3386290785735081];
    close((a * b).to_array(), product, 10.0);

    let m = a.to_matrix();
    close(m.x.to_array(), [0.7263157894736842, -0.4421052631578947, -0.5263157894736842], 10.0);
    close(m.y.to_array(), [0.31578947368421056, 0.894736842105263, -0.3157894736842105], 10.0);
    close(m.z.to_array(), [0.6105263157894737, 0.06315789473684214, 0.7894736842105263], 10.0);

    let vector = v(0.3, -1.2, 2.5);
    let turned = [-0.5673684210526313, -1.768421052631579, 2.0810526315789475];
    // About 20 operations on numbers up to 3.
    close(a.rotate(vector).to_array(), turned, 30.0);
    close((m * vector).to_array(), turned, 30.0);
    close_vectors(a.inverse_rotate(a.rotate(vector)), vector, 60.0);

    let log = [0.21060240739016323, -0.6318072221704897, 0.42120481478032645];
    close(a.rotation_vector().to_array(), log, 10.0);
}

fn attitude_update_is_exact<T: Real>() {
    // MuJoCo, for a large and a tiny turn. The half angle is about 1 radian.
    let a = attitude::<T>();
    let large = [0.24602882093423456, -0.015661538245389073, -0.5593897975741046, 0.79139597538748];
    close(a.integrated(v(0.3, -1.2, 2.5), n(0.7)).to_array(), large, 20.0);
    let tiny = [0.9233805168777672, 0.10259783520995179, -0.30779350562318647, 0.20519567041477366];
    close(a.integrated(v(1e-9, 2e-9, -3e-9), n(0.002)).to_array(), tiny, 10.0);

    // A turn about one axis adds angles, in one step or in many. This is where
    // a first-order update would fail.
    let axis = v::<T>(2.0, -1.0, 2.0) * n(1.0 / 3.0);
    let mut stepped = Quat::<T>::IDENTITY;
    for _ in 0..100 {
        stepped = stepped.integrated(axis * n(5.0), n(0.004));
    }
    let (sin, cos) = 1.0_f64.sin_cos();
    let expected = [cos, sin * 2.0 / 3.0, -sin / 3.0, sin * 2.0 / 3.0];
    // Rounding of 100 updates, a few epsilon each.
    close(stepped.to_array(), expected, 300.0);
    close(Quat::from_axis_angle(axis, n::<T>(2.0)).to_array(), expected, 4.0);

    assert_eq!(a.integrated(Vec3::ZERO, T::ONE), a.normalized());
}

fn rotation_vector_and_back<T: Real>() {
    // From nothing to just below half a turn, where the shortest way is unique.
    for angle in [0.0, 1e-30, 1e-8, 1e-3, 0.5, 2.0, 3.1] {
        let vector = v::<T>(0.6, 0.0, -0.8) * n(angle);
        let back = Quat::from_rotation_vector(vector).rotation_vector();
        close_vectors(back, vector, 10.0 * angle);
    }
    // Both signs of a quaternion are the same attitude.
    let a = attitude::<T>();
    let opposite = Quat::from_array(a.to_array().map(|value| -value));
    assert_eq!(opposite.rotation_vector(), a.rotation_vector());
}

fn special_quaternions<T: Real>() {
    assert_eq!(q::<T>(0.0, 0.0, 0.0, 0.0).normalized(), Quat::IDENTITY);
    assert!(!q::<T>(f64::NAN, 0.0, 0.0, 1.0).normalized().is_finite());
    // The square of this length is too large for either type.
    let long = T::from_f64(if T::EPSILON.to_f64() > 1e-10 { 2e19 } else { 1e155 });
    assert!(!Quat::new(T::ZERO, long, T::ZERO, T::ZERO).normalized().is_finite());
    // These are not, however long.
    let long = long * T::from_f64(0.01);
    let unit = Quat::new(T::ZERO, long, T::ZERO, T::ZERO).normalized();
    close(unit.to_array(), [0.0, 1.0, 0.0, 0.0], 2.0);
    assert!(!Quat::<T>::IDENTITY.integrated(v(f64::NAN, 0.0, 0.0), T::ONE).is_finite());
}

fn matrix_to_quaternion_and_back<T: Real>() {
    // One attitude for each branch: the largest element is w, x, y, z.
    for a in [
        q::<T>(0.9, 0.1, -0.3, 0.2),
        q(0.1, 0.9, -0.3, 0.2),
        q(0.1, 0.2, 0.9, -0.3),
        q(0.1, 0.2, -0.3, 0.9),
        q(0.0, 0.0, 1.0, 0.0),
    ] {
        let a = a.normalized();
        close(Quat::from_matrix(a.to_matrix()).to_array(), a.cast::<f64>().to_array(), 10.0);
    }
}

fn frames_and_spatial_transforms<T: Real>() {
    let frame = Frame::new(attitude::<T>(), v(0.4, -0.5, 0.6));

    // MuJoCo: `mju_transformSpatial` with the same rotation and shift.
    let [motion, _] = motions::<T>();
    let force = SpatialForce::new(motion.angular, motion.linear);
    // About 30 operations on numbers up to 1.
    let ours = frame.motion_to_child(motion);
    close(
        ours.angular.to_array(),
        [0.31894736842105265, 0.15368421052631578, 0.12105263157894736],
        15.0,
    );
    close(
        ours.linear.to_array(),
        [0.950421052631579, 0.23452631578947364, -0.15842105263157896],
        15.0,
    );
    let ours = frame.force_to_child(force);
    close(
        ours.angular.to_array(),
        [0.5105263157894737, -0.13684210526315788, -0.5105263157894737],
        15.0,
    );
    close(
        ours.linear.to_array(),
        [0.8147368421052632, 0.3084210526315789, 0.10526315789473684],
        15.0,
    );

    // There and back.
    close_motions(frame.motion_to_parent(frame.motion_to_child(motion)), motion, 30.0);
    close_forces(frame.force_to_parent(frame.force_to_child(force)), force, 30.0);

    // Two frames in a row are one frame.
    let second = Frame::new(q::<T>(0.2, -0.7, 0.4, 0.5).normalized(), v(1.0, 0.3, -0.2));
    let point = v(0.3, 0.2, -0.4);
    let chained = frame.point_to_parent(second.point_to_parent(point));
    close_vectors((frame * second).point_to_parent(point), chained, 30.0);
    close_vectors((frame * second).point_to_child(chained), point, 60.0);
    let chained = frame.motion_to_parent(second.motion_to_parent(motion));
    close_motions((frame * second).motion_to_parent(motion), chained, 60.0);
}

/// The `singlebody` model on Roy Featherstone's Spatial v2 page: a cuboid of
/// unit mass, 3 by 2 by 1, with one corner at the origin. Its inertia about a
/// corner is in every textbook: `m (b^2 + c^2) / 3` and `-m a b / 4`.
fn published_cuboid_inertia<T: Real>() {
    let about_center = SymMat3::diagonal(v::<T>(5.0 / 12.0, 10.0 / 12.0, 13.0 / 12.0));
    let inertia = RigidInertia::new(T::ONE, v(1.5, 1.0, 0.5), about_center);
    let SymMat3 { xx, yy, zz, xy, xz, yz } = inertia.rotational;
    close([xx, yy, zz], [5.0 / 3.0, 10.0 / 3.0, 13.0 / 3.0], 8.0);
    close([xy, xz, yz], [-1.5, -0.75, -0.5], 0.0);
}

fn inertia_shift_and_momentum<T: Real>() {
    let about_center = SymMat3::diagonal(v::<T>(0.3, 0.5, 0.6)).rotated(attitude().to_matrix());
    let (mass, center) = (n::<T>(2.0), v(0.1, -0.4, 0.3));
    let rigid = RigidInertia::new(mass, center, about_center);
    for motion in motions() {
        // Momentum from its definition: that of the centre, and its moment.
        let linear = motion.at_point(center) * mass;
        let angular = about_center * motion.angular + center.cross(linear);
        let expected = SpatialForce::new(angular, linear);
        // About 40 operations on numbers up to 2.
        close_forces(rigid * motion, expected, 40.0);
        close_forces(SpatialInertia::from(rigid) * motion, expected, 40.0);
    }
}

fn cross_products_are_dual<T: Real>() {
    let [a, b] = motions::<T>();
    let force = SpatialForce::new(v(0.2, -0.6, 0.1), v(0.8, 0.3, -0.5));
    // RBDA chapter 2: the two products are defined by keeping the power,
    // (a x b) . f = -b . (a x* f), and a motion does not change along itself.
    close([a.cross(b).dot(force) + b.dot(a.cross_force(force))], [0.0], 20.0);
    assert_eq!(a.cross(a), SpatialMotion::ZERO);
    // Worked out by hand: turning about z while sliding along x.
    let turning = SpatialMotion::new(v::<T>(0.0, 0.0, 2.0), v(3.0, 0.0, 0.0));
    let other = SpatialMotion::new(v(0.0, 1.0, 0.0), v(1.0, 0.0, 0.0));
    let expected = SpatialMotion::new(v(-2.0, 0.0, 0.0), v(0.0, 2.0, 3.0));
    assert_eq!(turning.cross(other), expected);
}

fn symmetric<T: Real>() -> SymMat3<T> {
    SymMat3 { xx: n(2.0), yy: n(1.5), zz: n(1.0), xy: n(0.3), xz: n(-0.2), yz: n(0.1) }
}

fn symmetric_matrices<T: Real>() {
    let s = symmetric::<T>();
    let r = attitude::<T>().to_matrix();
    let vector = v(0.3, -0.9, 0.5);
    close_vectors(s.to_mat3().inverse() * (s * vector), vector, 40.0);
    // The determinant of the first is too small for 32 bit, that of the second
    // too large.
    for size in [1e-14, 1e14] {
        let sized = s.to_mat3() * n::<T>(size);
        close_vectors(sized.inverse() * (sized * vector), vector, 40.0);
    }
    close_vectors(s.rotated(r) * vector, r * (s * r.transpose_mul(vector)), 40.0);
    close_vectors(SymMat3::outer(vector) * vector, vector * vector.dot(vector), 10.0);
    close_vectors(Mat3::outer(vector, r.y) * r.x, vector * r.y.dot(r.x), 10.0);
    close_vectors(Mat3::diagonal(vector) * r.x, vector.component_mul(r.x), 0.0);
    close_vectors(Mat3::skew(vector) * r.x, vector.cross(r.x), 0.0);
    close_vectors((r * r.transpose()) * vector, vector, 20.0);
    assert!(!Mat3::<T>::ZERO.inverse().x.is_finite());
}

fn published_eigenvalues<T: Real>() {
    // [2 1; 1 2] has the eigenvalues 1 and 3 in every textbook.
    let known = SymMat3 { xx: T::TWO, yy: T::TWO, zz: n(5.0), xy: T::ONE, ..SymMat3::ZERO };
    close(known.eigen().0.to_array(), [1.0, 3.0, 5.0], 10.0);

    // NumPy: `numpy.linalg.eigvalsh`.
    let (values, vectors) = symmetric::<T>().eigen();
    let mut sorted = values.to_array().map(Real::to_f64);
    sorted.sort_by(f64::total_cmp);
    let expected = [0.915081103456951, 1.427216497141532, 2.1577023994015176];
    // Three or four sweeps with nine rotations, on numbers up to 2.
    close(sorted.map(n::<T>), expected, 40.0);

    let back = SymMat3::diagonal(values).rotated(vectors);
    close([back.xx, back.yy, back.zz], [2.0, 1.5, 1.0], 40.0);
    close([back.xy, back.xz, back.yz], [0.3, -0.2, 0.1], 40.0);
    // A rotation, not a reflection.
    close([vectors.x.cross(vectors.y).dot(vectors.z)], [1.0], 40.0);

    let diagonal = SymMat3::diagonal(v::<T>(1.0, 3.0, 2.0));
    assert_eq!(diagonal.eigen(), (v(1.0, 3.0, 2.0), Mat3::IDENTITY));
}

fn spatial_inertia_matches_its_definition<T: Real>() {
    let [a, b] = motions::<T>();
    let frame = Frame::new(attitude::<T>(), v(0.4, -0.5, 0.6));
    // Not a rigid body: its linear part differs by direction.
    let mut inertia = SpatialInertia::from(RigidInertia::new(
        T::TWO,
        v(0.1, -0.4, 0.3),
        SymMat3::diagonal(v(0.3, 0.5, 0.6)),
    ));
    inertia.linear += symmetric();

    // RBDA chapter 2: X* I X^-1, applied one after the other.
    let expected = frame.force_to_parent(inertia * frame.motion_to_child(a));
    // About 100 operations on numbers up to 5.
    close_forces(frame.inertia_to_parent(&inertia) * a, expected, 100.0);

    let force = SpatialForce::new(v(0.2, -0.6, 0.1), v(0.8, 0.3, -0.5));
    close_forces(SpatialInertia::outer(force) * a, force * a.dot(force), 20.0);

    // The symmetric part gives the mean of both orders.
    let [m1, m2, m3, m4] = [a.angular, a.linear, b.angular, b.linear]
        .map(|row| Mat3::from_rows(row, b.linear.cross(row), a.angular + row));
    let full = SpatialMatrix {
        angular_to_torque: m1,
        linear_to_torque: m2,
        angular_to_force: m3,
        linear_to_force: m4,
    };
    let expected =
        SpatialForce::new(m1 * a.angular + m2 * a.linear, m3 * a.angular + m4 * a.linear);
    assert_eq!(full * a, expected);
    let expected = frame.force_to_parent(full * frame.motion_to_child(a));
    close_forces(frame.matrix_to_parent(&full) * a, expected, 100.0);
    close_forces(SpatialMatrix::from(inertia) * a, inertia * a, 20.0);

    let mean = (b.dot(full * a) + a.dot(full * b)) * T::HALF;
    let part = full.symmetric_part();
    close([b.dot(part * a)], [mean.to_f64()], 40.0);
    close([a.dot(part * b)], [mean.to_f64()], 40.0);
}

fn selection<T: Real>() {
    let (yes, no) = (T::ONE, T::TWO);
    assert_eq!(T::ZERO.select_less(T::ONE, yes, no), yes);
    assert_eq!(T::ONE.select_less(T::ONE, yes, no), no);
    assert_eq!(n::<T>(f64::NAN).select_less(T::ONE, yes, no), no);
}
