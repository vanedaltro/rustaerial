//! Shapes for contact, drag and suggestions, against closed forms and against a measuring
//! that shares no code with the crate.

use std::collections::BTreeSet;
use std::f64::consts::{PI, TAU};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use rustaerial_cad::{
    Assembly, Collision, CollisionSettings, Confidence, Direction, Feature, FeatureKind, Format,
    JointHint, JointKind, Look, Part, Piece, Role, SensorKind, Settings, Shape, Spin, Suggestion,
    Surface, UnitSource, Watch, collision, collision_watched, drag, plan, read, suggest,
};
use rustaerial_math::{Frame, Mat3, Vec3};

type TestResult = Result<(), Box<dyn std::error::Error>>;
type Vector = Vec3<f64>;

const TWO_MM: CollisionSettings = CollisionSettings { pieces: 16, error: 0.002 };

// Shapes made of triangles.

/// A closed surface over a grid of `n` by `m` corners that joins itself in both directions.
fn ring(n: u32, m: u32, corner: impl Fn(f64, f64) -> Vector) -> Surface {
    let points = (0..n * m).map(|index| {
        corner(TAU * f64::from(index / m) / f64::from(n), TAU * f64::from(index % m) / f64::from(m))
    });
    let points = points.collect();
    let at = |i: u32, j: u32| (i % n) * m + j % m;
    let triangles = (0..n * m).flat_map(|index| {
        let (i, j) = (index / m, index % m);
        let [a, b, c, d] = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
        [[a, b, c], [a, c, d]]
    });
    Surface { points, triangles: triangles.collect() }
}

/// The side of a body with a round section of radius `r` at height `z`, and its ends.
fn turned(profile: &[[f64; 2]], around: u32) -> Surface {
    let count = u32::try_from(profile.len()).unwrap_or(0);
    let mut points = Vec::new();
    for [r, z] in profile {
        for step in 0..around {
            let (s, c) = (TAU * f64::from(step) / f64::from(around)).sin_cos();
            points.push(Vector::new(r * c, r * s, *z));
        }
    }
    let mut triangles = Vec::new();
    for level in 0..count - 1 {
        for step in 0..around {
            let next = (step + 1) % around;
            let [a, b] = [level * around + step, level * around + next];
            triangles.extend([[a, b, b + around], [a, b + around, a + around]]);
        }
    }
    let ends = [(0, profile[0][1]), (count - 1, profile[profile.len() - 1][1])];
    for (level, z) in ends {
        let middle = u32::try_from(points.len()).unwrap_or(0);
        points.push(Vector::new(0.0, 0.0, z));
        for step in 0..around {
            let [a, b] = [level * around + step, level * around + (step + 1) % around];
            triangles.push(if level == 0 { [middle, b, a] } else { [middle, a, b] });
        }
    }
    Surface { points, triangles }
}

fn cylinder(radius: f64, length: f64) -> Surface {
    turned(&[[radius, -0.5 * length], [radius, 0.5 * length]], 64)
}

/// A flat outline, counted against the clock, between two heights.
fn plate(outline: &[[f64; 2]], cover: &[[u32; 3]], height: f64) -> Surface {
    let count = u32::try_from(outline.len()).unwrap_or(0);
    let level = |z: f64| outline.iter().map(move |[x, y]| Vector::new(*x, *y, z));
    let points = level(0.0).chain(level(height)).collect();
    let mut triangles = Vec::new();
    for [a, b, c] in cover {
        triangles.extend([[*a, *c, *b], [a + count, b + count, c + count]]);
    }
    for a in 0..count {
        let b = (a + 1) % count;
        triangles.extend([[a, b, b + count], [a, b + count, a + count]]);
    }
    Surface { points, triangles }
}

fn block(x: f64, y: f64, z: f64) -> Surface {
    let outline = [[-x, -y], [x, -y], [x, y], [-x, y]].map(|side| side.map(|own| 0.5 * own));
    let mut block = plate(&outline, &[[0, 1, 2], [0, 2, 3]], z);
    for point in &mut block.points {
        point.z -= 0.5 * z;
    }
    block
}

/// Somewhere and turned about no main axis.
fn somewhere() -> Frame<f64> {
    let (s, c) = 0.7_f64.sin_cos();
    let (u, w) = 0.4_f64.sin_cos();
    let about_z = Mat3::from_rows(
        Vector::new(c, -s, 0.0),
        Vector::new(s, c, 0.0),
        Vector::new(0.0, 0.0, 1.0),
    );
    let about_x = Mat3::from_rows(
        Vector::new(1.0, 0.0, 0.0),
        Vector::new(0.0, w, -u),
        Vector::new(0.0, u, w),
    );
    Frame { rotation: about_z * about_x, position: Vector::new(0.13, -0.07, 0.31) }
}

fn moved(mut surface: Surface, frame: &Frame<f64>) -> Surface {
    for point in &mut surface.points {
        *point = frame.point_to_parent(*point);
    }
    surface
}

// The slow measuring.

fn corners(surface: &Surface) -> Vec<[Vector; 3]> {
    let corner = |index: u32| surface.points[index as usize];
    surface.triangles.iter().map(|triangle| triangle.map(corner)).collect()
}

/// How far a point is outside of a convex piece, or below zero if it is inside.
fn outside(piece: &Piece, point: Vector) -> f64 {
    match piece {
        Piece::Box { frame, half_lengths } => {
            let own = frame.point_to_child(point).to_array();
            let half = half_lengths.to_array();
            let over = [0, 1, 2].map(|side| own[side].abs() - half[side]);
            let away = over.map(|side| side.max(0.0).powi(2)).iter().sum::<f64>().sqrt();
            if away > 0.0 { away } else { over.into_iter().fold(f64::NEG_INFINITY, f64::max) }
        }
        Piece::Cylinder { frame, radius, half_length } => {
            let own = frame.point_to_child(point);
            let over = [own.x.hypot(own.y) - radius, own.z.abs() - half_length];
            let away = over[0].max(0.0).hypot(over[1].max(0.0));
            if away > 0.0 { away } else { over[0].max(over[1]) }
        }
        Piece::Capsule { frame, radius, half_length } => {
            let own = frame.point_to_child(point);
            let beyond = (own.z.abs() - half_length).max(0.0);
            Vector::new(own.x, own.y, beyond).norm() - radius
        }
        Piece::Sphere { center, radius } => (point - *center).norm() - radius,
        Piece::Hull(surface) => {
            let over = corners(surface).into_iter().filter_map(|[a, b, c]| {
                let normal = (b - a).cross(c - a);
                let length = normal.norm();
                (length > 0.0).then(|| normal.dot(point - a) / length)
            });
            over.fold(f64::NEG_INFINITY, f64::max)
        }
    }
}

/// Points on a triangle, about `step` apart.
fn on([a, b, c]: [Vector; 3], step: f64) -> Vec<Vector> {
    let longest = (b - a).norm().max((c - a).norm()).max((c - b).norm());
    let mut count = 1;
    while f64::from(count) * step < longest && count < 200 {
        count += 1;
    }
    let mut points = Vec::new();
    for i in 0..=count {
        for j in 0..=count - i {
            let [u, v] = [i, j].map(|own| f64::from(own) / f64::from(count));
            points.push(a + (b - a) * u + (c - a) * v);
        }
    }
    points
}

/// The farthest that the part sticks out of all pieces.
fn uncovered(surface: &Surface, collision: &Collision, step: f64) -> f64 {
    let points = corners(surface).into_iter().flat_map(|triangle| on(triangle, step));
    let away = points.map(|point| {
        let pieces = collision.pieces.iter().map(|piece| outside(piece, point));
        pieces.fold(f64::INFINITY, f64::min)
    });
    away.fold(f64::NEG_INFINITY, f64::max)
}

fn settings_of(pieces: usize, error: f64) -> CollisionSettings {
    CollisionSettings { pieces, error }
}

fn assert_close(found: f64, expected: f64, tolerance: f64, what: &str) {
    let error = (found - expected).abs();
    assert!(error <= tolerance, "{what} is {found} instead of {expected}");
}

// Shapes for contact.

#[test]
fn simple_shapes_are_found_again() {
    let frame = somewhere();
    let along = |found: &Frame<f64>| found.rotation.transpose().z.dot(frame.rotation.transpose().z);
    let near = |found: Vector| (found - frame.position).norm();

    let found = collision(&moved(block(0.08, 0.05, 0.02), &frame), &TWO_MM);
    let [Piece::Box { frame: own, half_lengths }] = &found.pieces[..] else {
        panic!("a block is {:?}", found.pieces)
    };
    let mut half = half_lengths.to_array();
    half.sort_by(f64::total_cmp);
    for (found, expected) in half.into_iter().zip([0.01, 0.025, 0.04]) {
        assert_close(found, expected, 1e-6, "half a side of the block");
    }
    assert!(near(own.position) < 1e-6);

    let found = collision(&moved(cylinder(0.014, 0.03), &frame), &TWO_MM);
    let [Piece::Cylinder { frame: own, radius, half_length }] = &found.pieces[..] else {
        panic!("a cylinder is {:?}", found.pieces)
    };
    assert_close(*radius, 0.014, 1e-6, "the radius");
    assert_close(*half_length, 0.015, 1e-6, "half the length");
    assert!(near(own.position) < 1e-6 && along(own).abs() > 1.0 - 1e-9);
    // The middle of each of the 64 flat sides is under the round one by this.
    let sagitta = 0.014 * (1.0 - (PI / 64.0).cos());
    let error = found.error.expect("it was measured");
    assert!((sagitta..2e-4).contains(&error), "{error} for {sagitta}");

    let ball: Vec<[f64; 2]> = (0..=32)
        .map(|step| (PI * f64::from(step) / 32.0).sin_cos())
        .map(|(s, c)| [0.02 * s.max(1e-9), -0.02 * c])
        .collect();
    let found = collision(&moved(turned(&ball, 64), &frame), &TWO_MM);
    let [Piece::Sphere { center, radius }] = &found.pieces[..] else {
        panic!("a ball is {:?}", found.pieces)
    };
    assert_close(*radius, 0.02, 1e-4, "the radius of the ball");
    assert!(near(*center) < 1e-4);

    let rod: Vec<[f64; 2]> = ball
        .iter()
        .map(|[r, z]| [0.5 * r, 0.5 * z + if *z < 0.0 { -0.03 } else { 0.03 }])
        .collect();
    let found = collision(&moved(turned(&rod, 64), &frame), &settings_of(16, 0.0005));
    let [Piece::Capsule { frame: own, radius, half_length }] = &found.pieces[..] else {
        panic!("a rod is {:?}", found.pieces)
    };
    assert_close(*radius, 0.01, 1e-4, "the radius of the rod");
    assert_close(*half_length, 0.03, 2e-4, "half the length of the rod");
    assert!(along(own).abs() > 1.0 - 1e-6, "{}", along(own));
}

/// An L with sides of 100 mm and arms of 20 mm width.
fn corner_plate() -> Surface {
    let outline = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.02], [0.02, 0.02], [0.02, 0.1], [0.0, 0.1]];
    plate(&outline, &[[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]], 0.006)
}

#[test]
fn a_corner_needs_two_pieces() {
    let surface = moved(corner_plate(), &somewhere());
    let found = collision(&surface, &TWO_MM);
    assert_eq!(found.pieces.len(), 2, "{:?}", found.pieces);
    assert!(found.error.is_some_and(|error| error < 0.002), "{:?}", found.error);
    assert!(uncovered(&surface, &found, 0.002) < 1e-7);

    // One hull goes straight from arm to arm. The farthest point on it from the part is in
    // the middle, where the way to both arms is the same: x + y = 0.12, so 0.06 - 0.02.
    // A box is worse.
    let one = collision(&surface, &settings_of(1, 0.002));
    let [Piece::Hull(_)] = &one.pieces[..] else { panic!("one piece is {:?}", one.pieces) };
    assert_close(one.error.unwrap_or(0.0), 0.04, 0.04 * 0.03, "the error of one hull");
    assert!(one.error >= Some(0.04 - 1e-9), "never too small");
}

/// A torus has no flat side, a hole, and no convex part.
#[test]
fn the_error_of_a_torus_is_right() {
    let (large, small) = (0.05, 0.01);
    let torus = ring(48, 24, |u, v| {
        let way = large + small * v.cos();
        Vector::new(way * u.cos(), way * u.sin(), small * v.sin())
    });
    // One hull closes the hole. The middle of its flat side is the farthest from the torus.
    let one = collision(&torus, &settings_of(1, 0.001));
    let expected = f64::hypot(large, small) - small;
    let error = one.error.expect("it was measured");
    assert_close(error, expected, 0.04 * expected, "the error of one hull");

    let mut last = f64::INFINITY;
    for pieces in [4, 8, 16, 32] {
        let found = collision(&torus, &settings_of(pieces, 0.001));
        assert!(found.pieces.len() <= pieces);
        let error = found.error.expect("it was measured");
        assert!(uncovered(&torus, &found, 0.001) <= error);
        // When they are as near as asked for, more pieces are not used.
        assert!(error < last || last <= 0.001, "{pieces} pieces: {error} after {last}");
        // Between n cuts the hull of an arc leaves the inner side by the height of the arc.
        // The best n equal pieces have this error, and no n pieces can be better by much.
        let angle = PI / f64::from(u32::try_from(pieces).expect("small"));
        let equal = (large - small) * (1.0 - angle.cos());
        assert!(error > 0.5 * equal, "{pieces} pieces: {error} is less than possible");
        assert!(error < 4.0 * equal.max(0.001), "{pieces} pieces: {error} for {equal}");
        last = error;
    }
}

/// The ends of a tube lie in one plane. Their box covers the bore, so that a tube which should
/// follow the drawing more closely was closed, with 28 mm to the wall instead of 1 mm.
#[test]
fn a_tube_stays_open() {
    let (outer, inner, length) = (0.05, 0.045, 0.1);
    let mut tube = turned(&[[outer, 0.0], [outer, length]], 48);
    // Without the middles of the two ends, which become rings instead.
    tube.points.truncate(96);
    tube.triangles.retain(|own| own.iter().all(|corner| *corner < 96));
    let bore = turned(&[[inner, 0.0], [inner, length]], 48);
    tube.points.extend(&bore.points[..96]);
    let sides = bore.triangles.iter().filter(|own| own.iter().all(|corner| *corner < 96));
    tube.triangles.extend(sides.map(|[a, b, c]| [a + 96, c + 96, b + 96]));
    for own in 0..48 {
        let next = (own + 1) % 48;
        tube.triangles.extend([[own, own + 96, next + 96], [own, next + 96, next]]);
        let [a, b, c, d] = [own + 48, next + 48, next + 144, own + 144];
        tube.triangles.extend([[a, b, c], [a, c, d]]);
    }

    let mut last = f64::INFINITY;
    for (pieces, wanted) in [(16, 0.002), (32, 0.001), (32, 0.000_5), (64, 0.000_5), (256, 0.000_5)]
    {
        let found = collision(&tube, &settings_of(pieces, wanted));
        let error = found.error.expect("it was measured");
        assert!(uncovered(&tube, &found, 0.002) < 1e-7);
        // Who asks for more gets no less.
        assert!(error < last * 1.05, "{pieces} pieces for {wanted}: {error} after {last}");
        assert!(error < 2.1 * wanted, "{pieces} pieces for {wanted}: {error}");
        last = error;
        // The bore is open: everything up to near the wall.
        for step in 0..=20_u32 {
            let z = length * f64::from(step) / 20.0;
            for turn in 0..24_u32 {
                let (s, c) = (TAU * f64::from(turn) / 24.0).sin_cos();
                let way = inner * (PI / 48.0).cos() - error - 1e-4;
                let point = Vector::new(way * c, way * s, z);
                let gap = found.pieces.iter().map(|own| outside(own, point));
                assert!(gap.fold(f64::INFINITY, f64::min) > 0.0, "{point:?} is filled");
            }
        }
    }
}

/// Every point on the common surface of the pieces is at most the error from the part.
#[test]
fn the_error_is_not_too_small() -> TestResult {
    let example = read(example(), &Settings::default(), &Watch::default())?;
    let index = example.find("frame").ok_or("no frame")?;
    let frame = example.shape_of(index).and_then(|shape| shape.surface.as_ref()).ok_or("empty")?;
    for (surface, settings) in [(frame, TWO_MM), (&corner_plate(), settings_of(1, 0.002))] {
        let found = collision(surface, &settings);
        assert!(uncovered(surface, &found, 0.004) < 1e-7);
        let part = corners(surface);
        let error = found.error.ok_or("not measured")?;
        let mut most = 0.0_f64;
        for (own, piece) in found.pieces.iter().enumerate() {
            // Spheres and round sides are in the test of simple shapes.
            let faces = match piece {
                Piece::Hull(surface) => corners(surface),
                Piece::Box { frame, half_lengths: half } => {
                    let shape = block(2.0 * half.x, 2.0 * half.y, 2.0 * half.z);
                    corners(&moved(shape, frame))
                }
                other => return Err(format!("not expected: {other:?}").into()),
            };
            for point in faces.into_iter().flat_map(|face| on(face, 0.004)) {
                let is_hidden = found.pieces.iter().enumerate();
                let mut others = is_hidden.filter(|(other, _)| *other != own);
                if others.any(|(_, other)| outside(other, point) < 0.0) {
                    continue;
                }
                if !is_inside(&part, point) {
                    let ways = part.iter().map(|triangle| distance(point, triangle));
                    most = most.max(ways.fold(f64::INFINITY, f64::min));
                }
            }
        }
        assert!(most <= error + 1e-9, "{most} is more than {error}");
        assert!(most > 0.5 * error, "{error} is much more than {most}");
    }
    Ok(())
}

/// By the angle that the surface covers as seen from the point: van Oosterom and Strackee,
/// "The Solid Angle of a Plane Triangle", 1983.
fn is_inside(part: &[[Vector; 3]], point: Vector) -> bool {
    let angles = part.iter().map(|triangle| {
        let [a, b, c] = triangle.map(|corner| corner - point);
        let [x, y, z] = [a.norm(), b.norm(), c.norm()];
        let below = x * y * z + a.dot(b) * z + a.dot(c) * y + b.dot(c) * x;
        2.0 * a.dot(b.cross(c)).atan2(below)
    });
    angles.sum::<f64>().abs() > TAU
}

/// By the best of the plane and the three sides.
fn distance(point: Vector, [a, b, c]: &[Vector; 3]) -> f64 {
    let normal = (*b - *a).cross(*c - *a);
    let normal = normal * (1.0 / normal.norm());
    let sides = [(*a, *b), (*b, *c), (*c, *a)];
    if sides.iter().all(|(from, to)| (*to - *from).cross(point - *from).dot(normal) >= 0.0) {
        return normal.dot(point - *a).abs();
    }
    let ways = sides.iter().map(|(from, to)| {
        let way = *to - *from;
        let place = (way.dot(point - *from) / way.dot(way)).clamp(0.0, 1.0);
        (point - *from - way * place).norm()
    });
    ways.fold(f64::INFINITY, f64::min)
}

#[test]
fn broken_surfaces_end() {
    let good = corner_plate();
    let with = |change: &dyn Fn(&mut Surface)| {
        let mut surface = good.clone();
        change(&mut surface);
        surface
    };
    let cases = [
        ("empty", Surface::default()),
        ("no triangles", with(&|own| own.triangles.clear())),
        ("no points", with(&|own| own.points.clear())),
        ("a wrong index", with(&|own| own.triangles[3] = [0, 1, u32::MAX])),
        ("not a number", with(&|own| own.points[2].x = f64::NAN)),
        ("all not a number", with(&|own| own.points.fill(Vector::splat(f64::NAN)))),
        ("endless", with(&|own| own.points[2].x = f64::INFINITY)),
        ("huge", with(&|own| own.points.iter_mut().for_each(|point| *point = *point * 1e300))),
        ("tiny", with(&|own| own.points.iter_mut().for_each(|point| *point = *point * 1e-200))),
        ("far away", with(&|own| own.points.iter_mut().for_each(|point| point.x += 1e5))),
        ("one point", with(&|own| own.points.fill(Vector::splat(0.1)))),
        ("a line", with(&|own| own.points.iter_mut().for_each(|p| (p.y, p.z) = (0.0, 0.0)))),
        ("flat", with(&|own| own.points.iter_mut().for_each(|point| point.z = 0.0))),
        ("open", with(&|own| own.triangles.truncate(5))),
        ("inside out", with(&|own| own.triangles.iter_mut().for_each(|t| t.reverse()))),
        ("twice", with(&|own| own.triangles.extend(good.triangles.clone()))),
    ];
    for (what, surface) in cases {
        for settings in [TWO_MM, settings_of(1, 1e-5), settings_of(256, 1e-5)] {
            let found = collision(&surface, &settings);
            assert!(found.pieces.len() <= settings.pieces, "{what}");
            for piece in &found.pieces {
                let is_good = match piece {
                    Piece::Box { half_lengths: half, .. } => {
                        half.is_finite() && half.x.min(half.y).min(half.z) > 0.0
                    }
                    Piece::Cylinder { radius, half_length, .. }
                    | Piece::Capsule { radius, half_length, .. } => {
                        *radius > 0.0 && *half_length > 0.0 && radius.is_finite()
                    }
                    Piece::Sphere { radius, .. } => *radius > 0.0 && radius.is_finite(),
                    Piece::Hull(hull) => hull.points.iter().all(|point| point.is_finite()),
                };
                assert!(is_good, "{what}: {piece:?}");
            }
        }
    }
    // Settings that `Settings::check` refuses give nothing.
    for settings in [settings_of(0, 0.002), settings_of(9999, 0.002), settings_of(4, f64::NAN)] {
        assert_eq!(collision(&good, &settings), Collision::default());
    }
}

/// A ring with waves, which many pieces fit badly.
fn wavy(n: u32, m: u32) -> Surface {
    ring(n, m, |u, v| {
        let small = 0.01 + 0.002 * (9.0 * v).sin() * (40.0 * u).sin();
        let way = 0.08 + 0.01 * (5.0 * u).sin() + small * v.cos();
        Vector::new(way * u.cos(), way * u.sin(), small * v.sin())
    })
}

#[test]
fn the_same_part_gives_the_same_pieces() {
    let surface = wavy(150, 40);
    let settings = settings_of(12, 0.001);
    let first = collision(&surface, &settings);
    assert_eq!(first, collision(&surface, &settings));
    assert!(Some(uncovered(&surface, &first, 0.003)) <= first.error);
}

#[test]
fn finding_pieces_can_be_stopped() {
    let watch = Watch::default();
    watch.cancel();
    assert_eq!(collision_watched(&corner_plate(), &TWO_MM, &watch), None);

    let surface = wavy(900, 250);
    let settings = settings_of(64, 0.0005);
    let watch = Watch::default();
    let (result, ended) = std::thread::scope(|scope| {
        let work = scope.spawn(|| (collision_watched(&surface, &settings, &watch), Instant::now()));
        std::thread::sleep(Duration::from_millis(100));
        watch.cancel();
        let cancelled = Instant::now();
        let (result, ended) = work.join().expect("no panic");
        (result, ended.saturating_duration_since(cancelled))
    });
    assert_eq!(result, None);
    // It takes milliseconds. A busy computer may need longer, but nobody waits for minutes.
    assert!(ended < Duration::from_secs(20), "{ended:?}");
}

// Drag.

fn look(surface: Surface, frame: Frame<f64>) -> Look {
    let pieces = vec![Piece::Sphere { center: Vector::ZERO, radius: 1.0 }];
    let shape = Shape { name: String::new(), surface: Some(surface), volume: None, color: None };
    let collision = Collision { pieces, error: None };
    Look { name: "part".into(), shape: shape.into(), frame, collision }
}

#[test]
fn drag_areas_are_those_of_the_shadow() -> TestResult {
    let areas = |looks: &[Look]| drag(looks).map(|drag| drag.area).ok_or("no drag");
    let check = |found: [f64; 3], expected: [f64; 3]| {
        for (found, expected) in found.into_iter().zip(expected) {
            assert_close(found / expected, 1.0, 0.003, "the share of the area");
        }
    };
    let here = Frame::IDENTITY;
    check(areas(&[look(block(0.3, 0.2, 0.1), here)])?, [0.02, 0.03, 0.06]);
    // The section of a cylinder with 64 sides.
    let circle = 32.0 * 0.05_f64.powi(2) * (TAU / 64.0).sin();
    check(areas(&[look(cylinder(0.05, 0.2), here)])?, [0.02, 0.02, circle]);

    // What is behind something does not count twice, and what is beside it does.
    let at = |x: f64, y: f64| Frame { position: Vector::new(x, y, 0.0), ..here };
    let two = [look(block(0.1, 0.1, 0.1), here), look(block(0.1, 0.1, 0.1), at(0.3, 0.05))];
    check(areas(&two)?, [0.015, 0.02, 0.02]);

    // A turned block: the diagonal of its section is seen.
    let (s, c) = (PI / 4.0).sin_cos();
    let turn = Mat3::from_rows(
        Vector::new(c, -s, 0.0),
        Vector::new(s, c, 0.0),
        Vector::new(0.0, 0.0, 1.0),
    );
    let turned = Frame { rotation: turn, position: Vector::new(5.0, -3.0, 2.0) };
    let wide = 0.1 * 2.0_f64.sqrt() * 0.1;
    check(areas(&[look(block(0.1, 0.1, 0.1), turned)])?, [wide, wide, 0.01]);

    assert_eq!(drag(&[]), None);
    let mut broken = block(0.1, 0.1, 0.1);
    broken.points[0].x = f64::NAN;
    if let Some(drag) = drag(&[look(broken, here)]) {
        assert!(drag.area.iter().all(|area| area.is_finite()));
    }
    let drag = drag(&two).ok_or("no drag")?;
    assert!(drag.reason.contains("not measured"), "{}", drag.reason);
    Ok(())
}

// Suggestions.

fn example() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/cad/quadcopter.step")
}

/// An assembly of parts with names, shapes and places.
fn assembly(parts: &[(&str, &Surface, Frame<f64>)]) -> Assembly {
    let mut made = Assembly {
        file: "test.step".into(),
        format: Format::Step,
        unit: UnitSource::File,
        parts: Vec::new(),
        shapes: Vec::new(),
        joints: Vec::new(),
        notes: Vec::new(),
    };
    for (name, surface, frame) in parts {
        let shape = Shape {
            name: String::new(),
            surface: Some((*surface).clone()),
            volume: None,
            color: None,
        };
        made.shapes.push(shape.into());
        made.parts.push(Part {
            path: (*name).into(),
            name: (*name).into(),
            parent: None,
            frame: *frame,
            shape: Some(made.shapes.len() - 1),
            features: [].into(),
        });
    }
    made
}

fn at(x: f64, y: f64, z: f64) -> Frame<f64> {
    Frame { position: Vector::new(x, y, z), ..Frame::IDENTITY }
}

/// A propeller about z with twisted blades that rise against the clock if `rise` is above
/// zero.
fn propeller(blades: u32, radius: f64, rise: f64) -> Surface {
    let mut surface = turned(&[[0.1 * radius, 0.0], [0.1 * radius, 0.08 * radius]], 24);
    for blade in 0..blades {
        let (s, c) = (TAU * f64::from(blade) / f64::from(blades) + 0.3).sin_cos();
        let mut wing = block(0.95 * radius, 0.14 * radius, 0.01 * radius);
        for point in &mut wing.points {
            let (x, y) = (point.x + 0.525 * radius, point.y);
            *point = Vector::new(x * c - y * s, x * s + y * c, point.z + y * rise + 0.04 * radius);
        }
        let start = u32::try_from(surface.points.len()).expect("small");
        surface.points.extend(wing.points);
        let shift = |triangle: &[u32; 3]| triangle.map(|corner| corner + start);
        surface.triangles.extend(wing.triangles.iter().map(shift));
    }
    surface
}

fn rotors(found: &[Suggestion]) -> Vec<&rustaerial_cad::Rotor> {
    let rotors = found.iter().filter_map(|own| match own {
        Suggestion::Rotor(rotor) => Some(rotor),
        _ => None,
    });
    rotors.collect()
}

#[test]
fn the_example_has_four_rotors_and_a_battery() -> TestResult {
    let assembly = read(example(), &Settings::default(), &Watch::default())?;
    let found = suggest(&assembly, &Settings::default());
    let rotors = rotors(&found);
    let expected = [
        ("front_left", [0.08, 0.08], Spin::Cw),
        ("rear_left", [-0.08, 0.08], Spin::Ccw),
        ("rear_right", [-0.08, -0.08], Spin::Cw),
        ("front_right", [0.08, -0.08], Spin::Ccw),
    ];
    assert_eq!(rotors.len(), 4);
    for (rotor, (name, [x, y], spin)) in rotors.iter().zip(expected) {
        assert_eq!((&*rotor.name, rotor.spin), (name, spin));
        assert_close(rotor.position[0], x, 1e-6, name);
        assert_close(rotor.position[1], y, 1e-6, name);
        assert_eq!(rotor.axis, [0.0, 0.0, 1.0]);
        assert_close(rotor.diameter, 0.127, 1e-3, "the diameter");
        // The blades are level in this file, so the direction is only a guess.
        assert_eq!(rotor.confidence, Some(Confidence::Medium));
        assert!(!rotor.confirmed && !rotor.reason.is_empty());
    }
    let count = |role: Role| {
        let is_it = |own: &&Suggestion| matches!(own, Suggestion::Part(p) if p.role == Some(role));
        found.iter().filter(is_it).count()
    };
    assert_eq!([Role::Propeller, Role::Motor, Role::Battery].map(count), [4, 4, 1]);
    // The pins of the propellers are not hinges.
    assert!(!found.iter().any(|own| matches!(own, Suggestion::Joint(_))));

    // Nothing has an effect until it is confirmed, and nothing is suggested twice.
    let mut settings = Settings::default();
    for suggestion in found {
        assert!(settings.add(suggestion));
    }
    assert_eq!(plan(&assembly, &settings)?.rotors.len(), 0);
    assert_eq!(suggest(&assembly, &settings), []);
    Ok(())
}

#[test]
fn blades_show_which_way_a_propeller_turns() {
    // Nameless, and in a file whose x axis is up.
    let to_x = Mat3::from_rows(
        Vector::new(0.0, 0.0, 1.0),
        Vector::new(1.0, 0.0, 0.0),
        Vector::new(0.0, 1.0, 0.0),
    );
    for blades in [2, 3, 5] {
        let [ccw, cw] = [0.25, -0.25].map(|rise| propeller(blades, 0.06, rise));
        let body = block(0.06, 0.06, 0.06);
        let place = |y: f64, z: f64| Frame { rotation: to_x, position: Vector::new(0.05, y, z) };
        let parts = [
            ("Body1", &body, at(0.0, 0.0, 0.0)),
            ("Body2", &ccw, place(0.1, 0.1)),
            ("Body3", &cw, place(-0.1, 0.1)),
            ("Body4", &ccw, place(-0.1, -0.1)),
            ("Body5", &cw, place(0.1, -0.1)),
        ];
        let assembly = assembly(&parts);
        let found = suggest(&assembly, &Settings::default());
        let axes = found.iter().find_map(|own| match own {
            Suggestion::Axes(axes, _) => Some(axes),
            _ => None,
        });
        assert_eq!(axes.map(|axes| axes.up), Some(Direction::PlusX), "{blades} blades");
        let rotors = rotors(&found);
        assert_eq!(rotors.len(), 4, "{blades} blades");
        for rotor in rotors {
            let is_ccw = rotor.position[1] * rotor.position[2] > 0.0;
            assert_eq!(rotor.spin, if is_ccw { Spin::Ccw } else { Spin::Cw }, "{blades} blades");
            assert_eq!(rotor.axis, [1.0, 0.0, 0.0]);
            assert_close(rotor.diameter, 0.12, 0.002, "the diameter");
            assert_eq!(rotor.confidence, Some(Confidence::Medium), "there is no name");
        }
    }
}

#[test]
fn motors_or_their_holes_show_rotors_too() {
    let plate = block(0.25, 0.25, 0.004);
    let motor = cylinder(0.014, 0.016);
    let mut parts = vec![("plate", &plate, at(0.0, 0.0, 0.0))];
    let places = [[0.1, 0.1], [-0.1, 0.1], [-0.1, -0.1], [0.1, -0.1]];
    parts.extend(places.map(|[x, y]| ("x", &motor, at(x, y, 0.01))));
    let found = suggest(&assembly(&parts), &Settings::default());
    let found = rotors(&found);
    assert_eq!(found.len(), 4);
    assert!(found.iter().all(|own| own.confidence == Some(Confidence::Low)));
    // It is between two motors that are 0.2 m apart.
    assert_close(found[0].diameter, 0.18, 1e-9, "the diameter");

    // Four holes on a circle of 16 mm at each corner, and some others.
    let mut only = assembly(&parts[..1]);
    let hole = |x: f64, y: f64| Feature {
        kind: FeatureKind::Hole,
        frame: at(x, y, 0.0),
        radius: Some(0.0016),
        length: Some(0.004),
        area: None,
    };
    let mut holes = Vec::new();
    for [x, y] in places {
        for [u, v] in [[0.008, 0.0], [0.0, 0.008], [-0.008, 0.0], [0.0, -0.008]] {
            holes.push(hole(x + u, y + v));
        }
    }
    holes.extend([hole(0.03, 0.0), hole(0.01, 0.02)]);
    only.parts[0].features = holes.clone().into();
    let found = suggest(&only, &Settings::default());
    let found: BTreeSet<_> = rotors(&found).iter().map(|own| own.name.clone()).collect();
    assert_eq!(found.len(), 4, "{found:?}");

    // One of them alone is not a vehicle.
    only.parts[0].features = holes[..4].into();
    assert_eq!(suggest(&only, &Settings::default()), []);
}

#[test]
fn hinges_are_told_from_screws() {
    let body = block(0.04, 0.02, 0.02);
    let horn = block(0.02, 0.005, 0.002);
    let screw = cylinder(0.001, 0.006);
    let mut parts = vec![
        ("servo body", &body, at(0.0, 0.0, 0.0)),
        ("horn", &horn, at(0.0, 0.0, 0.02)),
        ("cover", &horn, at(0.0, 0.0, -0.02)),
    ];
    parts.push(("M2 screw", &screw, at(0.01, 0.0, 0.02)));
    let mut assembly = assembly(&parts);
    let mut hint = |a: usize, b: usize, x: f64| {
        assembly.joints.push(JointHint {
            kind: JointKind::Hinge,
            parts: [a, b],
            frame: at(x, 0.0, 0.01),
            confidence: Confidence::Medium,
            reason: "a pin is in a hole".into(),
        });
    };
    hint(0, 1, 0.0);
    // Two pins side by side hold the cover, and the screw is a screw.
    hint(0, 2, -0.01);
    hint(0, 2, 0.01);
    hint(3, 1, 0.01);
    let found = suggest(&assembly, &Settings::default());
    let joints: Vec<_> = found
        .iter()
        .filter_map(|own| match own {
            Suggestion::Joint(joint) => Some(joint),
            _ => None,
        })
        .collect();
    let [joint] = joints[..] else { panic!("{joints:?}") };
    assert_eq!(joint.parts, ["horn"]);
    assert_eq!((joint.axis, joint.position), ([0.0, 0.0, 1.0], [0.0, 0.0, 0.01]));
    assert!(!joint.confirmed);
}

#[test]
fn a_camera_shows_the_front() {
    let body = block(0.1, 0.2, 0.03);
    let small = block(0.02, 0.02, 0.02);
    let blades = propeller(3, 0.06, 0.25);
    let mut parts = vec![
        ("body", &body, at(0.0, 0.0, 0.0)),
        ("FPV Camera", &small, at(0.0, -0.11, 0.0)),
        ("GPS module", &small, at(0.0, 0.09, 0.02)),
        ("camera mount", &small, at(0.0, -0.09, 0.0)),
    ];
    let places = [[0.1, 0.1], [-0.1, 0.1], [-0.1, -0.1], [0.1, -0.1]];
    parts.extend(places.map(|[x, y]| ("prop", &blades, at(x, y, 0.03))));
    let found = suggest(&assembly(&parts), &Settings::default());
    let axes = found.iter().find_map(|own| match own {
        Suggestion::Axes(axes, _) => Some((axes.front, axes.up)),
        _ => None,
    });
    assert_eq!(axes, Some((Direction::MinusY, Direction::PlusZ)));
    let sensors: Vec<_> = found
        .iter()
        .filter_map(|own| match own {
            Suggestion::Sensor(sensor) => Some((sensor.kind, sensor.position, sensor.axis)),
            _ => None,
        })
        .collect();
    let front = Some([0.0, -1.0, 0.0]);
    let expected = [
        (SensorKind::Camera, [0.0, -0.11, 0.0], front),
        (SensorKind::Gps, [0.0, 0.09, 0.02], None),
    ];
    assert_eq!(sensors, expected);
    // All four turn the same way, which a vehicle cannot fly with.
    for rotor in rotors(&found) {
        assert!(rotor.reason.contains("not as many"), "{}", rotor.reason);
    }
}
