use rustaerial_math::{Quat, Random, Real, Vec3};

use crate::*;

fn ball(body: BodyHandle, name: &str) -> ShapeSpec {
    let solid = Solid::Sphere { radius: 0.5 };
    ShapeSpec { name: name.into(), body, solid, ..ShapeSpec::default() }
}

/// A floor and `count` balls that move on their own.
fn balls(count: usize) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.add_shape(ShapeSpec { name: "floor".into(), ..ShapeSpec::default() });
    for number in 0..count {
        let principal = Vec3::splat(0.1);
        let mass = MassProperties { mass: 1.0, principal, ..MassProperties::default() };
        let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
        let body = BodySpec { mass, joints, ..BodySpec::default() };
        let body = builder.add_body(BodyHandle::WORLD, body);
        builder.add_shape(ball(body, &format!("ball {number}")));
    }
    builder
}

/// The text for a wrong shape of the ball.
fn shape_error(change: impl FnOnce(&mut ShapeSpec)) -> String {
    let mut builder = balls(1);
    change(&mut builder.shapes_mut()[1]);
    builder.build::<f64>().unwrap_err().to_string()
}

#[test]
fn bad_shapes_are_named() {
    let start = "shape 1 'ball 0': ";
    let name = |text: &str| format!("{start}{text}");
    let sizes = name("sizes must be finite and above zero");
    assert_eq!(shape_error(|s| s.solid = Solid::Sphere { radius: 0.0 }), sizes);
    let thin = Solid::Box { half_lengths: Vec3::new(1.0, f64::NAN, 1.0) };
    assert_eq!(shape_error(|s| s.solid = thin), sizes);
    let thin = Solid::Capsule { radius: 1.0, half_length: -1.0 };
    assert_eq!(shape_error(|s| s.solid = thin), sizes);
    assert_eq!(shape_error(|s| s.solid = Solid::Mesh(0)), name("there is no such convex mesh"));
    let field = Solid::HeightField(3);
    assert_eq!(shape_error(|s| s.solid = field), name("there is no such height field"));
    let plane = name("a plane is only possible on a body that cannot move");
    assert_eq!(shape_error(|s| s.solid = Solid::Plane), plane);
    let position = name("position must be finite");
    assert_eq!(shape_error(|s| s.position.x = f64::INFINITY), position);
    let attitude = name("attitude must be finite and not zero");
    assert_eq!(shape_error(|s| s.attitude = Quat::new(0.0, 0.0, 0.0, 0.0)), attitude);
    let friction = name("friction must be finite and not negative");
    assert_eq!(shape_error(|s| s.friction[1] = -0.1), friction);
    let softness = name("softness must be finite");
    assert_eq!(shape_error(|s| s.softness.reference[0] = f64::NAN), softness);
    assert_eq!(shape_error(|s| s.gap = f64::NAN), name("margin and gap must be finite"));
    assert!(shape_error(|s| s.body = BodyHandle(7)).starts_with(start));
    assert!(shape_error(|s| s.name = "floor".into()).starts_with("shape 1 'floor': "));
}

/// What fits 64 bits can be infinite or zero in 32.
#[test]
fn shapes_must_fit_the_type_of_numbers() {
    for radius in [1e-60, 1e60] {
        let mut builder = balls(1);
        builder.shapes_mut()[1].solid = Solid::Sphere { radius };
        assert!(builder.build::<f64>().is_ok() && builder.build::<f32>().is_err());
    }
}

type Change<'a> = &'a dyn Fn(&mut ModelBuilder);

#[test]
fn bad_pairs_limits_and_options_are_reported() {
    let errors = |change: Change<'_>| {
        let mut builder = balls(2);
        change(&mut builder);
        builder.problems::<f64>().len()
    };
    let pair = |shapes| PairSpec { shapes, ..PairSpec::default() };
    let limits = |lower, upper| {
        let limit = Some(Limit::new(Range { lower, upper }));
        let mass =
            MassProperties { mass: 1.0, principal: Vec3::splat(0.1), ..MassProperties::default() };
        let kind = JointKind::Hinge;
        let axis = Vec3::new(1.0, 0.0, 0.0);
        let joints = vec![JointSpec { kind, axis, limit, ..JointSpec::default() }];
        BodySpec { mass, joints, ..BodySpec::default() }
    };
    let wrong: [(&str, Change); 16] = [
        ("shape", &|b| _ = b.add_pair(pair([1, 9]))),
        ("itself", &|b| _ = b.add_pair(pair([1, 1]))),
        ("friction", &|b| {
            let mut pair = pair([0, 1]);
            pair.parameters.friction[4] = -1.0;
            b.add_pair(pair);
        }),
        ("two planes", &|b| {
            let plane = b.add_shape(ShapeSpec::default());
            b.add_pair(pair([0, plane]));
        }),
        ("body", &|b| _ = b.add_exclusion(BodyHandle::WORLD, BodyHandle(9))),
        ("order", &|b| _ = b.add_body(BodyHandle::WORLD, limits(1.0, 0.0))),
        ("no range", &|b| _ = b.add_body(BodyHandle::WORLD, limits(0.0, 0.0))),
        ("infinite", &|b| _ = b.add_body(BodyHandle::WORLD, limits(0.0, f64::INFINITY))),
        ("free", &|b| {
            let limit = Some(Limit::new(Range { lower: 0.0, upper: 1.0 }));
            b.body_mut(BodyHandle(1)).unwrap().joints[0].limit = limit;
        }),
        ("loss", &|b| {
            b.body_mut(BodyHandle(1)).unwrap().joints[0].friction_loss.force = -1.0;
        }),
        ("ratio", &|b| b.options.constraints.friction_ratio = 0.0),
        ("tolerance", &|b| b.options.constraints.tolerance = f64::NAN),
        ("capacity", &|b| b.options.constraints.contact_capacity = Some(0)),
        ("rows", &|b| {
            let heights = vec![0.0; 2];
            let half_lengths = [1.0; 2];
            b.add_height_field(HeightFieldSpec {
                rows: 1,
                columns: 2,
                half_lengths,
                depth: 1.0,
                heights,
            });
        }),
        ("heights", &|b| {
            let heights = vec![0.0; 3];
            let half_lengths = [1.0; 2];
            b.add_height_field(HeightFieldSpec {
                rows: 2,
                columns: 2,
                half_lengths,
                depth: 1.0,
                heights,
            });
        }),
        ("override", &|b| {
            b.options.constraints.replace = Some(ContactOverride {
                margin: f64::NAN,
                softness: Softness::default(),
                friction: [1.0; 5],
            });
        }),
    ];
    assert_eq!(errors(&|_| {}), 0);
    for (name, change) in wrong {
        assert_eq!(errors(change), 1, "{name}");
    }
}

#[test]
fn memory_for_contacts_fits_the_model() {
    let capacity = |count, asked| {
        let mut builder = balls(count);
        builder.options.constraints.contact_capacity = asked;
        builder.build::<f64>().unwrap().contact_capacity()
    };
    // Each ball has one contact with the floor and one with each other ball.
    assert_eq!(capacity(0, None), 0);
    assert_eq!(capacity(0, Some(10)), 0);
    assert_eq!(capacity(1, None), 1);
    assert_eq!(capacity(4, None), 10);
    // Many balls cannot all touch each other.
    assert_eq!(capacity(20, None), 21 * 8);
    // The user can choose, but more than there can be is of no use.
    assert_eq!(capacity(4, Some(3)), 3);
    assert_eq!(capacity(20, Some(200)), 200);
    assert_eq!(capacity(4, Some(1000)), 10);
}

/// Models without contacts and limits have no more numbers to store.
#[test]
fn only_models_that_need_it_store_more() {
    let sizes = |change: Change<'_>| {
        let mut builder = balls(2);
        change(&mut builder);
        let model = builder.build::<f32>().unwrap();
        let state = State::new(&model);
        (model.has_constraints(), state.warm_start.len(), state.record.is_some())
    };
    assert_eq!(sizes(&|_| {}), (true, 12, true));
    assert_eq!(
        sizes(&|b| b.shapes_mut().iter_mut().for_each(|s| s.collision_type = 0)),
        (false, 0, false)
    );
    let mode = |mode| move |b: &mut ModelBuilder| b.options.constraints.contact = mode;
    assert_eq!(sizes(&mode(ContactMode::Off)), (false, 0, false));
    // Contacts are only noted, so there is nothing to solve.
    assert_eq!(sizes(&mode(ContactMode::Detect)), (false, 0, true));
    let loss = |on: bool| {
        move |b: &mut ModelBuilder| {
            b.options.constraints.contact = ContactMode::Off;
            b.options.constraints.friction_loss = on;
            b.body_mut(BodyHandle(1)).unwrap().joints[0].friction_loss.force = 1.0;
        }
    };
    // The solver has something to note.
    assert_eq!(sizes(&loss(true)), (true, 12, true));
    assert_eq!(sizes(&loss(false)), (false, 0, false));
}

#[test]
fn records_are_stored_without_loss() {
    for first_touch in [None, Some(0), Some(77)] {
        let record = ConstraintRecord { first_touch, left_out: 5, unsolved: 6 };
        assert_eq!(ConstraintRecord::from_array(record.to_array::<f32>()), record);
    }
    // A user can write anything.
    let strange = ConstraintRecord::from_array([f32::NAN, -3.0, -0.5]);
    assert_eq!(strange, ConstraintRecord::default());

    let mut record = ConstraintRecord::default();
    record.include(ConstraintRecord { first_touch: Some(3), left_out: 2, unsolved: 3 });
    record.include(ConstraintRecord { first_touch: Some(1), left_out: 1, unsolved: 1 });
    assert_eq!(record, ConstraintRecord { first_touch: Some(3), left_out: 2, unsolved: 4 });
}

/// Points on the surface of a solid, in its own axes.
fn surface(solid: Solid, points: &[Vec3<f64>], random: &mut Random) -> Vec3<f64> {
    let mut next = || 2.0 * random.uniform::<f64>() - 1.0;
    let (x, y, z) = (next(), next(), next());
    let direction = Vec3::new(x, y, z);
    let direction = direction * (1.0 / direction.norm());
    match solid {
        Solid::Sphere { radius } => direction * radius,
        Solid::Ellipsoid { semi_axes: s } => {
            Vec3::new(direction.x * s.x, direction.y * s.y, direction.z * s.z)
        }
        Solid::Capsule { radius, half_length } => {
            direction * radius + Vec3::new(0.0, 0.0, half_length * z.signum())
        }
        Solid::Cylinder { radius, half_length } => {
            let length = x.hypot(y);
            Vec3::new(x / length * radius, y / length * radius, half_length * z.signum())
        }
        Solid::Box { half_lengths: h } => {
            Vec3::new(h.x * x.signum(), h.y * y.signum(), h.z * z.signum())
        }
        Solid::Mesh(_) => points[usize::from(x > 0.0) + 2 * usize::from(y > 0.0)],
        Solid::Plane | Solid::HeightField(_) => unreachable!("these have no such surface"),
    }
}

/// Otherwise the quick test would leave out contacts.
#[test]
fn balls_and_boxes_contain_their_shapes() {
    let mut random = Random::new(3, 0, 0, 0);
    let mut builder = balls(1);
    let corners = [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 3.0], [-0.5, -1.0, -0.2]];
    let mesh = ConvexMesh::new(&corners.map(|[x, y, z]| Vec3::<f32>::new(x, y, z))).unwrap();
    let points = mesh.vertices().to_vec();
    let mesh = builder.add_convex_mesh(mesh);
    for solid in [
        Solid::Sphere { radius: 0.3 },
        Solid::Capsule { radius: 0.2, half_length: 0.7 },
        Solid::Ellipsoid { semi_axes: Vec3::new(0.1, 0.9, 0.4) },
        Solid::Cylinder { radius: 0.4, half_length: 0.2 },
        Solid::Box { half_lengths: Vec3::new(0.3, 0.1, 0.8) },
        Solid::Mesh(mesh),
    ] {
        builder.shapes_mut()[1].solid = solid;
        let model = builder.build::<f64>().unwrap();
        let shape = model.shapes()[1];
        let (mut farthest, mut outermost) = (0.0_f64, Vec3::ZERO);
        for _ in 0..2000 {
            let point = surface(solid, &points, &mut random);
            farthest = farthest.max(point.norm());
            let Vec3 { x, y, z } = point - shape.box_center;
            outermost = Vec3::new(x.abs(), y.abs(), z.abs()).max_with(outermost);
        }
        let rounding = 1e-12;
        assert!(farthest <= shape.radius + rounding, "{solid:?}");
        // And they are not much too large.
        assert!(farthest > shape.radius * 0.98, "{solid:?}");
        for (own, most) in outermost.to_array().into_iter().zip(shape.box_half_lengths.to_array()) {
            assert!(own <= most + rounding && own > most * 0.95, "{solid:?}");
        }
    }
}

trait MaxWith {
    fn max_with(self, other: Self) -> Self;
}

impl MaxWith for Vec3<f64> {
    fn max_with(self, other: Self) -> Self {
        Vec3::new(self.x.max(other.x), self.y.max(other.y), self.z.max(other.z))
    }
}

/// A list of all pairs of a very large scene would need more memory than there is.
#[test]
fn too_many_pairs_are_refused_at_once() {
    let mut builder = balls(1);
    let body = builder.bodies().next().unwrap().0;
    for _ in 0..3000 {
        builder.add_shape(ball(body, ""));
        builder.add_shape(ball(BodyHandle::WORLD, ""));
    }
    let error = builder.build::<f64>().unwrap_err().to_string();
    assert!(error.contains("too many shapes can touch each other"), "{error}");
}

#[test]
fn values_are_the_same_in_32_bit() {
    let model = balls(1).build::<f32>().unwrap();
    let parameters = &model.contact_parameters()[0];
    assert_eq!(parameters.softness, Softness::default());
    assert_eq!(parameters.friction, [1.0, 1.0, 0.005, 0.0001, 0.0001].map(f32::from_f64));
}
