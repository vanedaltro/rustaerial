//! Compares where pairs of shapes touch with MuJoCo: more than 10,000 random ones, and
//! some that are special. `tests/data/pairs.py` makes the numbers.

mod shapes;

use std::sync::LazyLock;

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::ConvexMesh;
use serde_json::Value;
use shapes::{How, Placed, Random, Touch, World};

static STORED: LazyLock<Value> =
    LazyLock::new(|| serde_json::from_str(include_str!("../data/pairs.json")).unwrap());

fn number(value: &Value) -> f64 {
    value.as_f64().unwrap()
}

fn count(value: &Value) -> usize {
    usize::try_from(value.as_u64().unwrap()).unwrap()
}

fn list<T>(value: &Value, item: impl Fn(&Value) -> T) -> Vec<T> {
    value.as_array().unwrap().iter().map(item).collect()
}

fn forms(kind: &'static Value) -> [&'static str; 2] {
    [0, 1].map(|index| kind["forms"][index].as_str().unwrap())
}

fn world() -> World {
    #[expect(clippy::cast_possible_truncation)]
    let vertex = |v: &Value| Vec3::from_array([0, 1, 2].map(|axis| number(&v[axis]) as f32));
    World {
        meshes: list(&STORED["meshes"], |mesh| ConvexMesh::new(&list(mesh, vertex)).unwrap()),
        rows: count(&STORED["rows"]),
        columns: count(&STORED["columns"]),
        half_lengths: [0, 1].map(|axis| number(&STORED["half_lengths"][axis])),
        depth: number(&STORED["depth"]),
        step: number(&STORED["step"]),
        highest: u32::try_from(count(&STORED["highest"])).unwrap(),
    }
}

/// A random pair, and what MuJoCo says about it.
struct Case {
    forms: [&'static str; 2],
    number: usize,
    pair: [Placed; 2],
    margin: f64,
    /// See `compare` in `pairs.py`.
    letter: char,
    /// The number of points.
    points: usize,
    /// The least distance, if the letter is `o`.
    distance: Option<f64>,
    /// The place of that point. Not stored for all.
    place: Option<Touch>,
}

impl Case {
    fn name(&self) -> String {
        format!("{} and {}, number {}", self.forms[0], self.forms[1], self.number)
    }
}

fn cases(world: &World) -> Vec<Case> {
    let mut cases = vec![];
    for (seed, kind) in STORED["random"].as_array().unwrap().iter().enumerate() {
        let forms = forms(kind);
        let mut random = Random(seed as u64);
        let mut distances = list(&kind["distances"], number).into_iter();
        let mut places = list(&kind["places"], |row| list(row, number)).into_iter().peekable();
        let letters = kind["touch"].as_str().unwrap().chars();
        let points = kind["points"].as_str().unwrap().bytes();
        for (number, (letter, points)) in letters.zip(points).enumerate() {
            let pair = world.random_pair(&mut random, forms);
            let distance = if letter == 'o' { distances.next() } else { None };
            #[expect(clippy::cast_precision_loss)]
            let place = places.next_if(|row| row[0] == number as f64).map(|row| Touch {
                distance: distance.unwrap(),
                position: Vec3::from_array([row[1], row[2], row[3]]),
                normal: Vec3::from_array([row[4], row[5], row[6]]),
            });
            let (margin, points) = (kind["margin"].as_f64().unwrap(), usize::from(points - b'0'));
            cases.push(Case { forms, number, pair, margin, letter, points, distance, place });
        }
        assert!(distances.next().is_none() && places.next().is_none());
    }
    assert_eq!(cases.len(), count(&STORED["pairs"]) * STORED["random"].as_array().unwrap().len());
    assert!(cases.len() > 10_000);
    cases
}

fn deepest(touches: &[Touch]) -> Option<Touch> {
    touches.iter().copied().min_by(|a, b| a.distance.total_cmp(&b.distance))
}

/// Checks whether they touch and how deep.
fn compare<T: Real>(how: How, tolerance: f64) {
    let world = world();
    for case in cases(&world) {
        let touch = deepest(&world.touches::<T>(&case.pair, case.margin, how));
        // What goes through a wall in the terrain is pushed out to its surface. A round
        // shape has nearly the same depth at the wall for a while, but not above it.
        let tolerance = if case.forms[0] == "field" { 10.0 * tolerance } else { tolerance };
        match (case.letter, touch) {
            ('?', _) | ('.', None) | ('x', Some(_)) => {}
            ('o', Some(touch)) => {
                let expected = case.distance.unwrap();
                let difference = (touch.distance - expected).abs();
                assert!(difference < tolerance, "{}: {touch:?}, {expected}", case.name());
            }
            (letter, touch) => panic!("{}: {letter} but {touch:?}", case.name()),
        }
    }
}

#[test]
fn random_pairs_touch_as_in_mujoco() {
    compare::<f64>(How::Exact, 1e-6);
}

/// After the usual 35 iterations, round shapes are not quite exact. MuJoCo itself is up to
/// 0.006 off then, for the same pairs.
#[test]
fn the_usual_options_are_nearly_as_exact() {
    compare::<f64>(How::Single, 5e-5);
    compare::<f32>(How::Single, 1e-4);
}

#[test]
fn places_and_normals_are_those_of_mujoco() {
    let world = world();
    let mut compared = 0;
    for case in cases(&world) {
        let Some(expected) = case.place else { continue };
        let touches = world.touches::<f64>(&case.pair, case.margin, How::Exact);
        // Some have several points of the same depth.
        let (position, normal) = touches
            .iter()
            .filter(|touch| (touch.distance - expected.distance).abs() < 1e-6)
            .map(|touch| {
                let position = (touch.position - expected.position).norm();
                (position, (touch.normal - expected.normal).norm())
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        // For a round surface, the direction changes with the square root of the distance.
        assert!(position < 5e-5 && normal < 1e-4, "{}: {position}, {normal}", case.name());
        compared += 1;
    }
    assert!(compared > 400, "{compared}");
}

/// The distance at which a pair begins to count is where it should be, for all of them.
/// A negative margin asks whether they overlap by more than that.
///
/// Not for terrain, where a point that does not count makes room for another way out, and
/// not for two boxes: they touch with a face, even if two edges are a shorter way out.
#[test]
fn pairs_begin_to_touch_at_their_distance() {
    let world = world();
    for case in cases(&world) {
        let Some(distance) = case.distance else { continue };
        if case.forms[0] == "field" || case.forms == ["box", "box"] {
            continue;
        }
        let begins = |margin| !world.touches::<f64>(&case.pair, margin, How::Exact).is_empty();
        assert!(begins(distance + 1e-5), "{}: not at {distance}", case.name());
        assert!(!begins(distance - 1e-5), "{}: too early at {distance}", case.name());
    }
}

/// MuJoCo has more or fewer points in a few cases, because its search ends at another corner
/// or edge of two faces that are not quite parallel.
#[test]
fn flat_faces_touch_at_as_many_points_as_in_mujoco() {
    let world = world();
    let (mut several, mut other) = (0, vec![]);
    for case in cases(&world) {
        if case.letter == 'x' || case.letter == '?' {
            continue;
        }
        let points = world.touches::<f64>(&case.pair, case.margin, How::Several).len();
        several += usize::from(case.points > 1);
        if points != case.points {
            other.push((case.name(), points, case.points));
        }
    }
    assert!(several > 1000, "{several}");
    assert!(other.len() < 10, "{} {other:?}", other.len());
}

/// Shapes in the same place, with parallel faces, edge on edge, very thin, small or large.
#[test]
fn special_pairs_touch_as_in_mujoco() {
    let world = world();
    for kind in STORED["special"].as_array().unwrap() {
        let forms = forms(kind);
        for (index, place) in STORED["places"].as_array().unwrap().iter().enumerate() {
            let place = place.as_str().unwrap();
            let expected = kind["distances"][index].as_f64();
            let pair = World::special_pair(forms, place);
            let touch = deepest(&world.touches::<f64>(&pair, 0.02, How::Exact));
            let distance = touch.map(|touch| touch.distance);
            let text = format!("{forms:?} {place}: {distance:?}, {expected:?}");
            let (Some(distance), Some(expected)) = (distance, expected) else {
                assert_eq!(distance, expected, "{text}");
                continue;
            };
            // MuJoCo goes from inside to the surface, and for round shapes in the same
            // place it stops before the end. Ours is never too short.
            let short = if place.contains("concentric") { 3e-4 } else { 1e-6 };
            assert!(distance < expected + 1e-6 && distance > expected - short, "{text}");
        }
    }
}

/// The random shapes again, but their sizes differ by up to ten million, they are far from
/// the origin, or in each other. What comes out must be usable, whatever it is.
fn extreme_pairs_give_usable_points<T: Real>() {
    let world = world();
    let mut random = Random(77);
    let mut touching = 0;
    for kind in STORED["random"].as_array().unwrap() {
        for _ in 0..300 {
            let mut pair = world.random_pair(&mut random, forms(kind));
            let mut scale = || 10.0_f64.powi(random.below(8).cast_signed() - 4);
            let scales = [scale(), scale()];
            for (placed, scale) in pair.iter_mut().zip(scales) {
                placed.scale(scale);
            }
            let nearness = [0.0, 1e-12, 1e-6, 0.5, 1.0][random.below(5) as usize];
            let between = pair[1].position - pair[0].position;
            let far = random.vector(1.0) * [0.0, 1.0, 1000.0][random.below(3) as usize];
            pair[0].position = far;
            pair[1].position = far + between * (nearness * scales[0].max(scales[1]));
            if random.below(3) == 0 {
                pair[1].attitude = pair[0].attitude;
            }
            let touches = world.touches::<T>(&pair, 0.0, How::Several);
            touching += usize::from(!touches.is_empty());
            assert!(touches.len() <= 50);
            for touch in touches {
                let is_unit = (touch.normal.norm() - 1.0).abs() < 1e-5;
                let is_finite = touch.position.is_finite() && touch.distance.is_finite();
                assert!(is_unit && is_finite, "{pair:?}: {touch:?}");
            }
        }
    }
    assert!(touching > 3000, "{touching}");
}

#[test]
fn extreme_pairs_give_usable_points_in_both_precisions() {
    extreme_pairs_give_usable_points::<f64>();
    extreme_pairs_give_usable_points::<f32>();
}

/// Moves the second shape by the distance along the normal. Then the two must just touch.
#[test]
fn the_normal_is_a_way_out() {
    let world = world();
    for case in cases(&world).iter().filter(|case| case.forms[0] != "field") {
        let touches = world.touches::<f64>(&case.pair, 0.0, How::Single);
        let Some(touch) = deepest(&touches) else { continue };
        let mut pair = case.pair.clone();
        pair[1].position += touch.normal * (1e-4 - touch.distance);
        let left = world.touches::<f64>(&pair, 0.0, How::Single);
        assert!(left.is_empty(), "{}: {touch:?}, then {left:?}", case.name());
    }
}

/// What stands on flat ground must not feel the edges between its triangles.
#[test]
fn flat_terrain_is_like_a_plane() {
    let world = World { highest: 0, ..world() };
    let mut random = Random(5);
    for form in ["sphere", "capsule", "ellipsoid", "cylinder", "box", "mesh"] {
        let mut touching = 0;
        for number in 0..500 {
            let [field, mut other] = world.random_pair(&mut random, ["field", form]);
            let ground = World::special_pair(["plane", form], "concentric")[0].clone();
            let ground = Placed { position: field.position, attitude: field.attitude, ..ground };
            // Upright and turned about the vertical axis by any angle, as most things are.
            let turn = Quat { w: 1.0, x: 0.0, y: 0.0, z: random.number(-9.0, 9.0) }.normalized();
            if number % 2 == 0 {
                other.attitude = field.attitude * turn;
            }
            let place = |x: f64, y: f64, z: f64| {
                field.position + field.attitude.to_matrix() * Vec3::new(x, y, z)
            };
            // Over the middle, some exactly over an edge or a corner of the triangles.
            let (x, y) = (random.number(-0.1, 0.1), random.number(-0.1, 0.1));
            let (x, y) = [(x, y), (x, 0.0), (0.0, 0.0), (0.0, y)][number % 4];
            other.position = place(x, y, 1.0);
            let expected = |other: &Placed| {
                deepest(&world.touches::<f64>(&[ground.clone(), other.clone()], 9.0, How::Exact))
            };
            // From just above the ground to a little inside.
            let height = 1.0 - expected(&other).unwrap().distance + random.number(-0.01, 0.002);
            other.position = place(x, y, height);
            let least = expected(&other).unwrap();

            // An edge between triangles counts up to 0.26 degrees, and two faces that touch
            // have the normal of the second one, up to 5.1 degrees. Both as in MuJoCo.
            for (how, depth, slope) in [(How::Exact, 2e-6, 5e-3), (How::Several, 5e-5, 0.09)] {
                let touches = world.touches::<f64>(&[field.clone(), other.clone()], 0.0, how);
                let Some(touch) = deepest(&touches) else {
                    assert!(least.distance > -1e-9, "{form} {number}: {least:?}");
                    continue;
                };
                touching += 1;
                let text = format!("{form} {number}: {touches:?}, {least:?}");
                assert!((touch.distance - least.distance).abs() < depth, "{text}");
                for touch in touches {
                    assert!((touch.normal - least.normal).norm() < slope, "{text}");
                }
            }
        }
        assert!(touching > 500, "{form}: {touching}");
    }
}
