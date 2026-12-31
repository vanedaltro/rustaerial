//! Where things are in a picture, and how far away.

use rustaerial_math::{Frame, Quat, Vec3};
use rustaerial_render::{Arrow, Axes, Camera, Line, Overlay, Point};

use crate::{SIZE, depth, draw, point, shapes};

/// The middle of a pixel.
fn middle(column: u32, row: u32) -> (f64, f64) {
    (f64::from(column) + 0.5, f64::from(row) + 0.5)
}

#[test]
fn left_is_left_and_up_is_up() {
    // It looks forward along x. The half height of the picture is a third of the distance.
    let mut camera = Camera::look_at(point(0.0, 0.0, 1.0), point(5.0, 0.0, 1.0));
    camera.field_of_view = 2.0 * (1.0_f64 / 3.0).atan();
    // 3 m ahead, half a metre to the left and a quarter up.
    let seen = camera.project(point(3.0, 0.5, 1.25), SIZE).unwrap();
    // One metre there has 120 pixels.
    assert!((seen.x - (160.0 - 60.0)).abs() < 1e-9, "{seen:?}");
    assert!((seen.y - (120.0 - 30.0)).abs() < 1e-9, "{seen:?}");
    assert!((seen.distance - 3.0).abs() < 1e-12);
    // Behind the camera there is nothing.
    assert_eq!(camera.project(point(-3.0, 0.0, 1.0), SIZE), None);

    let ray = camera.ray(seen.x, seen.y, SIZE);
    let expected = point(3.0, 0.5, 0.25);
    assert!((ray - expected * (1.0 / expected.norm())).norm() < 1e-12, "{ray:?}");
}

#[test]
fn a_ray_goes_through_what_is_projected_there() {
    let mut camera = Camera::look_at(point(3.0, -2.0, 4.0), point(-1.0, 1.0, 0.5));
    camera.attitude = Quat::new(0.3, -0.7, 0.2, 0.5).normalized();
    for (x, y) in [(0.0, 0.0), (17.3, 200.1), (160.0, 120.0), (320.0, 240.0)] {
        let there = camera.position + camera.ray(x, y, SIZE) * 7.0;
        let seen = camera.project(there, SIZE).unwrap();
        assert!((seen.x - x).abs() < 1e-9 && (seen.y - y).abs() < 1e-9, "{seen:?}");
    }
}

/// The requirement: a camera faces a wall 2 m away.
#[test]
fn a_wall_is_as_far_away_as_it_is() {
    if !rustaerial_render::can_test() {
        return;
    }
    for distance in [0.02, 2.0, 1000.0, 50_000.0] {
        let world = shapes(&format!(
            "<geom type='box' size='1 {0} {0}' pos='{1} 0 0'/>",
            distance * 2.0,
            distance + 1.0
        ));
        let camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
        let image = depth(&world, &camera);
        // Along the axis, so it is the same in the corners.
        for (column, row) in [(160, 120), (0, 0), (319, 239), (0, 239)] {
            let found = f64::from(image.distance(column, row).unwrap());
            let error = (found - distance).abs();
            assert!(error < 1e-3_f64.max(distance * 1e-6), "{distance}: {found}");
        }
    }
}

/// A shape about its own origin: whether a line hits it, and where.
type Hit = fn(Vec3<f64>, Vec3<f64>) -> Option<f64>;

/// The first place at which `a t^2 + 2 b t + c` is zero.
fn first_root(a: f64, b: f64, c: f64) -> Option<f64> {
    let inside = b * b - a * c;
    (inside >= 0.0 && a > 0.0).then(|| (-b - inside.sqrt()) / a)
}

fn ball(from: Vec3<f64>, along: Vec3<f64>, radius: f64) -> Option<f64> {
    first_root(along.dot(along), from.dot(along), from.dot(from) - radius * radius)
}

/// The side of a cylinder along z, between two heights.
fn tube(from: Vec3<f64>, along: Vec3<f64>, radius: f64, half: f64) -> Option<f64> {
    let flat = |v: Vec3<f64>| point(v.x, v.y, 0.0);
    let (a, b) = (flat(from), flat(along));
    let hit = first_root(b.dot(b), a.dot(b), a.dot(a) - radius * radius)?;
    ((from + along * hit).z.abs() <= half).then_some(hit)
}

fn nearest(hits: impl IntoIterator<Item = Option<f64>>) -> Option<f64> {
    hits.into_iter().flatten().min_by(f64::total_cmp)
}

const SHAPES: [(&str, Hit); 5] = [
    ("type='sphere' size='0.5'", |from, along| ball(from, along, 0.5)),
    ("type='ellipsoid' size='0.6 0.3 0.15'", |from, along| {
        let shrink = point(1.0 / 0.6, 1.0 / 0.3, 1.0 / 0.15);
        ball(from.component_mul(shrink), along.component_mul(shrink), 1.0)
    }),
    ("type='capsule' size='0.2 0.4'", |from, along| {
        let end = |z| ball(from - point(0.0, 0.0, z), along, 0.2);
        nearest([tube(from, along, 0.2, 0.4), end(0.4), end(-0.4)])
    }),
    ("type='cylinder' size='0.4 0.2'", |from, along| {
        let end = |z: f64| {
            let hit = (z - from.z) / along.z;
            let place = from + along * hit;
            (place.x.hypot(place.y) <= 0.4).then_some(hit)
        };
        nearest([tube(from, along, 0.4, 0.2), end(0.2), end(-0.2)])
    }),
    ("type='box' size='0.5 0.3 0.2'", |from, along| {
        let (mut enter, mut leave) = (f64::NEG_INFINITY, f64::INFINITY);
        for ((from, along), half) in
            from.to_array().into_iter().zip(along.to_array()).zip([0.5, 0.3, 0.2])
        {
            let sides = [(-half - from) / along, (half - from) / along];
            enter = enter.max(sides[0].min(sides[1]));
            leave = leave.min(sides[0].max(sides[1]));
        }
        (enter <= leave).then_some(enter)
    }),
];

/// Every pixel of every shape against the exact line of sight.
#[test]
fn shapes_have_their_outline_and_depth() {
    if !rustaerial_render::can_test() {
        return;
    }
    let attitude = Quat::new(0.8, 0.3, -0.4, 0.2).normalized();
    let place = point(12.0, -7.0, 3.0);
    let camera = Camera::look_at(point(10.6, -5.9, 3.9), point(12.05, -7.0, 3.05));
    for (shape, hit) in SHAPES {
        let world = shapes(&format!(
            "<geom {shape} pos='12 -7 3' quat='{} {} {} {}'/>",
            attitude.w, attitude.x, attitude.y, attitude.z
        ));
        let image = depth(&world, &camera);
        let exact = |x: f64, y: f64| {
            let ray = camera.ray(x, y, SIZE);
            let from = attitude.inverse_rotate(camera.position - place);
            hit(from, attitude.inverse_rotate(ray)).map(|far| far * ray.dot(camera.direction()))
        };
        let (mut hits, mut edges) = (0, 0);
        for row in 0..SIZE[1] {
            for column in 0..SIZE[0] {
                let (x, y) = middle(column, row);
                let found = f64::from(image.distance(column, row).unwrap());
                let expected = exact(x, y);
                hits += u32::from(expected.is_some());
                // Round shapes have flat sides, so their surface is up to 0.24 % of the
                // radius too deep: half of it from the 64 sides, and half from the 32 steps
                // between the poles. This is below half a pixel here, but it can move an
                // edge over the middle of a pixel, and depth changes fast there.
                let corners = [(-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5), (0.5, 0.5)];
                let around = corners.map(|(right, down)| exact(x + right, y + down));
                if around.iter().any(|other| other.is_some() != expected.is_some()) {
                    edges += 1;
                    continue;
                }
                match expected {
                    None => assert!(found.is_infinite(), "{shape} at {column}, {row}: {found}"),
                    Some(expected) => {
                        let spread = around.iter().flatten().map(|other| (other - expected).abs());
                        let tolerance = 0.0024 * 0.6 + spread.fold(0.0, f64::max);
                        let error = (found - expected).abs();
                        assert!(error < tolerance, "{shape} at {column}, {row}: {error}");
                    }
                }
            }
        }
        // The shape fills a good part of the picture, and nearly all of it was compared.
        assert!(hits > 5000 && edges * 10 < hits, "{shape}: {hits} hits, {edges} at edges");
    }
}

#[test]
fn a_plane_without_end_reaches_the_horizon() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom type='plane' size='0 0 1'/>");
    // Far from the origin too, because the plane comes along.
    let camera = Camera::look_at(point(5e5, 0.0, 10.0), point(5e5 + 100.0, 0.0, 10.0));
    let image = depth(&world, &camera);
    for row in 0..SIZE[1] {
        let ray = |shift: f64| camera.ray(160.5, f64::from(row) + 0.5 + shift, SIZE);
        let found = f64::from(image.distance(160, row).unwrap());
        if ray(0.0).z >= 0.0 {
            assert!(found.is_infinite(), "row {row}: {found}");
        } else {
            // Cards move corners to the nearest 1/256 of a pixel, which matters most right
            // below the horizon.
            let [far, near] = [-1.0, 1.0].map(|side| {
                let ray = ray(side / 128.0);
                -10.0 / ray.z * ray.x
            });
            assert!((near..=far).contains(&found), "row {row}: {found}, not {near} to {far}");
        }
    }
}

#[test]
fn a_picture_does_not_depend_on_the_distance_to_the_origin() {
    if !rustaerial_render::can_test() {
        return;
    }
    let picture = |x: f64| {
        let world = shapes(&format!(
            "<light directional='true' dir='1 1 -2'/>
             <geom type='box' size='.3 .2 .1' pos='{x} 0 0' euler='10 20 30'/>
             <geom type='sphere' size='.1' pos='{x} 0 .4'/>"
        ));
        let camera = Camera::look_at(point(x + 1.5, 1.0, 1.0), point(x, 0.0, 0.0));
        draw(&world, &camera, &Overlay::new())
    };
    let (near, far) = (picture(0.0), picture(131_072.0));
    let differences = near.pixels().iter().zip(far.pixels()).filter(|(a, b)| a.abs_diff(**b) > 1);
    // Rounding can move an edge over one of the four places of a pixel.
    let count = differences.count();
    assert!(count < 20, "{count} bytes differ");
}

/// The columns and rows of the pixels that are mostly red.
fn red(image: &rustaerial_render::Image) -> Option<([u32; 2], [u32; 2])> {
    let mut found: Option<([u32; 2], [u32; 2])> = None;
    for row in 0..SIZE[1] {
        for column in 0..SIZE[0] {
            let [red, green, blue, _] = image.pixel(column, row).unwrap();
            if red > 200 && green < 100 && blue < 100 {
                let (columns, rows) = found.get_or_insert(([column; 2], [row; 2]));
                *columns = [columns[0].min(column), columns[1].max(column)];
                *rows = [rows[0].min(row), rows[1].max(row)];
            }
        }
    }
    found
}

#[test]
fn arrows_and_lines_are_where_they_should_be() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom type='box' size='.1 .1 .1' pos='50 0 0'/>");
    let mut camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
    camera.field_of_view = 2.0 * (1.0_f64 / 3.0).atan();
    let color = [1.0, 0.0, 0.0, 1.0];
    // 3 m away, one metre has 120 pixels.
    let (from, to) = (point(3.0, 0.5, -0.25), point(3.0, 0.5, 0.75));

    let arrow = Arrow { from, to, width: 0.05, color };
    let image = draw(&world, &camera, &Overlay { arrows: vec![arrow], ..Overlay::default() });
    let (columns, rows) = red(&image).unwrap();
    // The head is 2.5 times as wide as the shaft: 15 pixels. The tip is thinner than a
    // pixel.
    assert!(columns[0].abs_diff(92) <= 1 && columns[1].abs_diff(107) <= 1, "{columns:?}");
    assert!(rows[0].abs_diff(30) <= 3 && rows[1].abs_diff(149) <= 1, "{rows:?}");

    let line = Line { from, to, width: 4.0, color };
    let image = draw(&world, &camera, &Overlay { lines: vec![line], ..Overlay::default() });
    assert_eq!(red(&image), Some(([98, 101], [30, 149])));
}

/// Its width is the same near and far, also if it begins behind the camera.
#[test]
fn a_line_towards_the_camera_is_equally_wide_everywhere() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom type='box' size='.1 .1 .1' pos='50 0 0'/>");
    let camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
    let color = [1.0, 0.0, 0.0, 1.0];
    for (from, to, width) in [
        (point(1.0, 0.35, 0.0), point(19.0, -4.0, 0.0), 3.0),
        (point(19.0, -4.0, 0.0), point(1.0, 0.35, 0.0), 6.0),
        (point(-9.0, 0.2, 0.0), point(5.0, 0.0, 0.0), 3.0),
    ] {
        let line = Line { from, to, width, color };
        let image = draw(&world, &camera, &Overlay { lines: vec![line], ..Overlay::default() });
        // At the near end of what is seen, and at the far end.
        let far = if from.x > to.x { from } else { to };
        let far = camera.project(far, SIZE).unwrap().x;
        let near = if from.x < 0.0 {
            20.0
        } else {
            camera.project(point(1.0, 0.35, 0.0), SIZE).unwrap().x
        };
        let (low, high) = (near.min(far) + 4.0, near.max(far) - 4.0);
        assert!(high - low > 60.0, "{low} {high}");
        for column in 0..SIZE[0] {
            if !(low..high).contains(&f64::from(column)) {
                continue;
            }
            // In parts of 1, because pixels at the edge are only partly covered.
            let covered = |row| f64::from(255 - image.pixel(column, row).unwrap()[2]) / 255.0;
            let rows: f64 = (0..SIZE[1]).map(covered).sum::<f64>();
            let empty = (0..20).map(covered).sum::<f64>() * f64::from(SIZE[1]) / 20.0;
            // The background is not black, so a full pixel counts for less.
            let full = 1.0 - empty / f64::from(SIZE[1]);
            let found = (rows - empty) / full;
            assert!((found - width).abs() < 1.2, "{width} at column {column}: {found}");
        }
    }
    // What is behind the camera is not there.
    let line = Line { from: point(-9.0, 0.0, 0.0), to: point(-1.0, 0.0, 0.1), width: 9.0, color };
    let image = draw(&world, &camera, &Overlay { lines: vec![line], ..Overlay::default() });
    assert_eq!(red(&image), None);
}

/// The end of each axis has its colour, and is where the camera and the attitude say.
#[test]
fn each_axis_has_its_colour_and_direction() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom type='box' size='.1 .1 .1' pos='-50 0 0'/>");
    let camera = Camera::look_at(point(3.0, -2.0, 2.5), Vec3::ZERO);
    let origin = point(0.1, -0.1, 0.2);
    for attitude in [Quat::IDENTITY, Quat::new(0.9, 0.2, -0.3, 0.1).normalized()] {
        let axes = Axes { pose: Frame::new(attitude, origin), length: 0.8, is_on_top: false };
        let image = draw(&world, &camera, &Overlay { axes: vec![axes], ..Overlay::default() });
        for (part, axis) in [point(1.0, 0.0, 0.0), point(0.0, 1.0, 0.0), point(0.0, 0.0, 1.0)]
            .into_iter()
            .enumerate()
        {
            // In its head, which begins at three quarters of the length.
            let place = origin + attitude.rotate(axis) * (0.8 * 0.85);
            let seen = camera.project(place, SIZE).unwrap();
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "inside")]
            let found = image.pixel(seen.x as u32, seen.y as u32).unwrap();
            let is_strongest = (0..3).all(|other| other == part || found[part] > found[other] + 60);
            assert!(is_strongest, "axis {part} of {attitude:?}: {found:?}");
        }
    }
}

/// A camera whose pixels are not square, by its own formula. `mujoco.rs` compares one with
/// MuJoCo.
#[test]
fn a_camera_can_be_wider_than_high() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom type='box' size='.5 .3 .3' pos='2.5 0 0'/>");
    let mut camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
    camera.field_of_view = 2.0 * (0.75_f64).atan();
    camera.stretch = 2.0;
    // The front is 2 m away: 160 pixels for each metre and radian, so 48 rows, and twice as
    // many columns.
    let image = depth(&world, &camera);
    let is_there = |column, row| image.distance(column, row).unwrap().is_finite();
    assert_eq!((0..SIZE[0]).filter(|column| is_there(*column, 120)).count(), 96);
    assert_eq!((0..SIZE[1]).filter(|row| is_there(160, *row)).count(), 48);
    let corner = point(2.0, 0.3, 0.3);
    let seen = camera.project(corner, SIZE).unwrap();
    assert!((seen.x - 112.0).abs() < 1e-9 && (seen.y - 96.0).abs() < 1e-9, "{seen:?}");
    let ray = camera.ray(seen.x, seen.y, SIZE);
    assert!((ray - corner * (1.0 / corner.norm())).norm() < 1e-12, "{ray:?}");
}

/// What is inside of a body is hidden or not, as it is asked for, and looks the same if not.
#[test]
fn what_is_on_top_is_seen_through_a_body() {
    if !rustaerial_render::can_test() {
        return;
    }
    let empty = shapes("<geom type='box' size='.1 .1 .1' pos='50 0 0'/>");
    let body = shapes("<geom type='box' size='.5 2 2' pos='3 0 0' rgba='0 0 1 1'/>");
    let camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
    let place = point(3.0, 0.4, 0.2);
    let overlays = |is_on_top| {
        let color = [1.0, 0.0, 0.0, 1.0];
        let points = vec![Point { position: place, width: 20.0, color, is_on_top }];
        // Its x axis is the red one, and points to the left.
        let left = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), std::f64::consts::FRAC_PI_2);
        let axes = vec![Axes { pose: Frame::new(left, place), length: 0.3, is_on_top }];
        [Overlay { points, ..Overlay::default() }, Overlay { axes, ..Overlay::default() }]
    };
    for (hidden, seen) in overlays(false).iter().zip(&overlays(true)) {
        let free = red(&draw(&empty, &camera, hidden)).unwrap();
        assert_eq!(red(&draw(&body, &camera, hidden)), None);
        let through = red(&draw(&body, &camera, seen)).unwrap();
        for (free, through) in [free.0, free.1].iter().zip([through.0, through.1]) {
            // Rounding may move an edge to the next pixel.
            let near = |end: usize| free[end].abs_diff(through[end]) <= 1;
            assert!(near(0) && near(1), "{free:?} {through:?}");
        }
    }
}
