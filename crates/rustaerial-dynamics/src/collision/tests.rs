use rustaerial_math::{Frame, Quat, Random, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, ConstraintRecord, ContactMode, ConvexMesh, JointKind, JointSpec,
    MassProperties, Model, ModelBuilder, ShapeSpec, Solid, Stages, State,
};

use super::{Placed, quick};
use crate::{Workspace, forward};

struct Numbers(Random);

impl Numbers {
    /// From -1 to 1.
    fn next(&mut self) -> f64 {
        2.0 * self.0.uniform::<f64>() - 1.0
    }

    fn vector(&mut self) -> Vec3<f64> {
        Vec3::new(self.next(), self.next(), self.next())
    }

    fn attitude(&mut self) -> Quat<f64> {
        Quat::from_rotation_vector(self.vector() * 3.0)
    }
}

/// A plane, and free bodies with one solid each.
fn scene(plane: ShapeSpec, solids: &[Solid]) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.constraints.contact = ContactMode::Detect;
    builder.add_shape(plane);
    for &solid in solids {
        let principal = Vec3::splat(0.1);
        let mass = MassProperties { mass: 1.0, principal, ..MassProperties::default() };
        let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
        let body = BodySpec { mass, joints, ..BodySpec::default() };
        let body = builder.add_body(BodyHandle::WORLD, body);
        builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
    }
    builder
}

fn place<T: Real>(state: &mut State<T>, body: usize, position: Vec3<f64>) {
    let position = position.cast::<T>().to_array();
    state.positions[7 * body..][..3].copy_from_slice(&position);
}

fn look<T: Real>(model: &Model<T>, state: &State<T>) -> Workspace<T> {
    let mut workspace = Workspace::new(model);
    forward(model, &Stages::new(), state, &mut workspace).unwrap();
    workspace
}

fn a_ball_touches_a_plane_where_they_meet<T: Real>(tolerance: f64) {
    let mut random = Numbers(Random::new(5, 0, 0, 0));
    let (mut near, mut far) = (0, 0);
    for _ in 0..500 {
        let (position, attitude) = (random.vector(), random.attitude());
        let margin = 0.1 * random.next().abs();
        let gap = 0.1 * random.next().abs();
        let plane = ShapeSpec { position, attitude, margin, gap, ..ShapeSpec::default() };
        let radius = 0.6 + 0.5 * random.next();
        let model = scene(plane, &[Solid::Sphere { radius }]).build::<T>().unwrap();
        let mut state = State::new(&model);
        let center = random.vector() * 1.5;
        place(&mut state, 0, center);
        let workspace = look(&model, &state);

        let normal = attitude.normalized().to_matrix() * Vec3::new(0.0, 0.0, 1.0);
        let distance = normal.dot(center - position) - radius;
        let [contact] = workspace.contacts() else {
            assert!(distance > margin + gap - tolerance);
            far += 1;
            continue;
        };
        near += 1;
        assert!(distance < margin + gap + tolerance);
        assert!((contact.distance.to_f64() - distance).abs() < tolerance);
        assert!((contact.normal().cast() - normal).norm() < tolerance);
        let middle = center - normal * (radius + distance / 2.0);
        assert!((contact.position.cast::<f64>() - middle).norm() < tolerance);
        let axes = contact.frame.transpose() * contact.frame;
        let identity = rustaerial_math::Mat3::<T>::IDENTITY;
        for (own, expected) in [(axes.x, identity.x), (axes.y, identity.y), (axes.z, identity.z)] {
            assert!((own - expected).norm().to_f64() < tolerance);
        }
        assert_eq!((contact.shapes, contact.bodies), ([0, 1], [0, 1]));
        if (distance - margin).abs() > tolerance {
            assert_eq!(contact.is_touching(&model), distance < margin);
        }
    }
    assert!(near > 100 && far > 100);
}

#[test]
fn a_ball_touches_a_plane_where_they_meet_in_both_precisions() {
    a_ball_touches_a_plane_where_they_meet::<f64>(1e-14);
    a_ball_touches_a_plane_where_they_meet::<f32>(2e-6);
}

/// If the boxes are said to be apart, no points of the two shapes may be near.
#[test]
fn the_quick_test_never_leaves_out_what_is_near() {
    let mut random = Numbers(Random::new(6, 0, 0, 0));
    let half_lengths = [Vec3::new(0.5, 0.1, 0.3), Vec3::new(0.2, 0.6, 0.2)];
    let solids = half_lengths.map(|half_lengths| Solid::Box { half_lengths });
    let model = scene(ShapeSpec::default(), &solids).build::<f64>().unwrap();
    let mut apart = 0;
    for _ in 0..2000 {
        let poses =
            [(); 2].map(|()| Frame::new(random.attitude().normalized(), random.vector() * 0.8));
        let reach = 0.1 * random.next();
        let placed = |i: usize| Placed { shape: &model.shapes()[i + 1], pose: poses[i] };
        let plane = Placed {
            shape: &model.shapes()[0],
            pose: Frame::new(random.attitude().normalized(), random.vector()),
        };
        let mut point = |i: usize| {
            // Corners and edges are the likely places.
            let Vec3 { x, y, z } = random.vector() * 1.5;
            let h = half_lengths[i];
            let part = Vec3::new(
                x.clamp(-1.0, 1.0) * h.x,
                y.clamp(-1.0, 1.0) * h.y,
                z.clamp(-1.0, 1.0) * h.z,
            );
            poses[i].point_to_parent(part)
        };
        if quick::are_boxes_apart(&placed(0), &placed(1), reach) {
            apart += 1;
            for _ in 0..50 {
                assert!((point(0) - point(1)).norm() > reach);
            }
        }
        if quick::are_boxes_apart(&plane, &placed(0), reach) {
            apart += 1;
            for _ in 0..50 {
                let above = plane.pose.axis_z().dot(point(0) - plane.pose.position);
                assert!(above > reach);
            }
        }
    }
    assert!(apart > 500, "{apart}");
}

#[test]
fn the_deepest_contacts_are_kept() {
    let depths = [0.1, 0.4, -1.0, 0.2, 0.5, 0.3];
    let mut builder = scene(ShapeSpec::default(), &[Solid::Sphere { radius: 1.0 }; 6]);
    builder.options.constraints.contact_capacity = Some(3);
    let model = builder.build::<f64>().unwrap();
    assert_eq!(model.contact_capacity(), 3);
    let mut state = State::new(&model);
    for (number, (depth, x)) in
        depths.into_iter().zip([0.0, 9.0, 18.0, 27.0, 36.0, 45.0]).enumerate()
    {
        place(&mut state, number, Vec3::new(x, 0.0, 1.0 - depth));
    }
    let mut workspace = look(&model, &state);
    // Still in the order of the pairs.
    let bodies: Vec<_> = workspace.contacts().iter().map(|contact| contact.bodies[1]).collect();
    assert_eq!(bodies, [2, 5, 6]);

    // The state remembers it after a step.
    assert_eq!(state.record, Some(ConstraintRecord::default()));
    crate::step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
    let record = state.record.unwrap();
    assert_eq!(record.left_out, 2);
    let first = model.shape_pairs()[record.first_touch.unwrap()];
    assert_eq!(first.shapes, [0, 1]);
}

/// A workspace remembers sizes and more of its model, so it must notice another one.
#[test]
fn a_workspace_can_serve_several_models() {
    let model = |radius| scene(ShapeSpec::default(), &[Solid::Sphere { radius }]).build().unwrap();
    let models: [Model<f64>; 2] = [model(1.0), model(0.1)];
    let mut state = State::new(&models[0]);
    place(&mut state, 0, Vec3::new(0.0, 0.0, 0.5));
    let mut workspace = Workspace::new(&models[1]);
    for (model, count) in [(&models[0], 1), (&models[1], 0), (&models[0], 1)] {
        forward(model, &Stages::new(), &state, &mut workspace).unwrap();
        assert_eq!(workspace.contacts().len(), count);
    }
}

/// A copy of a list has less memory than the list. That must not cost any corners of the
/// polygons where faces lie on each other.
#[test]
fn a_cloned_workspace_finds_the_same_contacts() {
    let half_lengths = Vec3::new(0.1, 0.12, 0.05);
    let corner = |i: u8| Vec3::new(f32::from(i % 2), f32::from(i / 2 % 2), f32::from(i / 4));
    let corners: Vec<_> = (0..8).map(|i| corner(i) * 0.2).collect();
    let table = Solid::Box { half_lengths: Vec3::new(1.0, 1.0, 0.1) };
    for (solid, height) in [
        (Solid::Box { half_lengths }, 0.05),
        (Solid::Cylinder { radius: 0.1, half_length: 0.05 }, 0.05),
        (Solid::Mesh(0), 0.0),
    ] {
        let mut builder = scene(ShapeSpec { solid: table, ..ShapeSpec::default() }, &[]);
        builder.add_convex_mesh(ConvexMesh::new(&corners).unwrap());
        let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
        let principal = Vec3::splat(0.1);
        let mass = MassProperties { mass: 1.0, principal, ..MassProperties::default() };
        let body =
            builder.add_body(BodyHandle::WORLD, BodySpec { mass, joints, ..BodySpec::default() });
        builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
        let model = builder.build::<f64>().unwrap();
        let mut state = State::new(&model);
        // Over the edge of the table and turned, so that its faces are cut.
        place(&mut state, 0, Vec3::new(0.95, 0.0, 0.1 + height - 0.001));
        let turn = Quat::from_rotation_vector(Vec3::new(0.0, 0.0, 0.35));
        state.positions[3..7].copy_from_slice(&turn.to_array());
        let new = look(&model, &state);
        assert_eq!(new.contacts().len(), 4, "{solid:?}");
        let mut cloned = Workspace::new(&model).clone();
        forward(&model, &Stages::new(), &state, &mut cloned).unwrap();
        assert_eq!(cloned.contacts(), new.contacts(), "{solid:?}");
    }
}
