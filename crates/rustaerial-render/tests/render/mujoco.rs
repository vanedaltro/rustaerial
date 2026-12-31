//! The scenes, compared with what MuJoCo's own renderer sees. `tests/data/views.py` stores that.

use std::collections::BTreeMap;
use std::path::Path;

use rustaerial_render::{DepthImage, Overlay, SegmentImage, World};

use crate::stored::read;
use crate::{draw, renderer, scene};

const SIZE: [u32; 2] = [160, 120];

/// Calls `test` with each camera of each scene: its name and its number.
fn each_camera(mut test: impl FnMut(&str, &World, usize)) {
    for name in ["shapes", "surfaces", "textures"] {
        let world = scene(name);
        let cameras: Vec<String> = world.camera_names().map(str::to_owned).collect();
        for (number, camera) in cameras.iter().enumerate() {
            test(&format!("{name}-{camera}"), &world, number);
        }
    }
}

fn theirs(name: &str) -> Vec<u8> {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/mujoco");
    read(&folder.join(format!("{name}.png"))).1
}

/// The places of the pixels inside of the border, with those around them.
fn inner(size: [u32; 2]) -> impl Iterator<Item = (usize, [usize; 8])> {
    let [width, height] = size.map(|side| side as usize);
    (1..height - 1).flat_map(move |row| (1..width - 1).map(move |column| row * width + column)).map(
        move |at| {
            let around = [
                at - width - 1,
                at - width,
                at - width + 1,
                at - 1,
                at + 1,
                at + width - 1,
                at + width,
                at + width + 1,
            ];
            (at, around)
        },
    )
}

#[test]
fn the_same_shapes_are_at_the_same_places_and_distances() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut renderer = renderer();
    each_camera(|name, world, camera| {
        let camera = world.camera(camera).unwrap();
        let (mut segments, mut depth) = (SegmentImage::default(), DepthImage::default());
        renderer.draw_segments(world, &camera, SIZE, &mut segments).unwrap();
        renderer.draw_depth(world, &camera, SIZE, &mut depth).unwrap();
        // They have 0 for nothing, and we have -1.
        let shapes: Vec<_> = theirs(&format!("{name}-shapes")).into_iter().map(i32::from).collect();
        let distances = theirs(&format!("{name}-distances"));
        let distances: Vec<_> =
            distances.as_chunks().0.iter().map(|bytes| u16::from_be_bytes(*bytes)).collect();
        let is_same = |at: usize| segments.shapes()[at] + 1 == shapes[at];

        // MuJoCo's round shapes have half as many sides, so they are smaller by up to 0.6 % of
        // their radius. That moves edges by less than a pixel.
        let (mut compared, mut wrong) = (0, Vec::new());
        for (at, around) in inner(SIZE) {
            let is_inside = around.iter().all(|&other| shapes[other] == shapes[at]);
            // The plate is a plane, which MuJoCo also shows from behind, but nearly clear.
            let is_behind = name == "textures-back" && shapes[at] == 8;
            if !is_inside || is_behind {
                continue;
            }
            assert!(is_same(at), "{name}: {} at {at}, not {}", segments.shapes()[at], shapes[at]);
            // 65535 is far away.
            if shapes[at] == 0 || distances[at] == u16::MAX {
                continue;
            }
            let theirs = f64::from(distances[at]) / 1000.0;
            let ours = f64::from(depth.distances()[at]);
            // Where the surface is steep, a shift by a part of a pixel matters.
            let steep = around.iter().map(|&other| distances[other].abs_diff(distances[at]));
            let steep = f64::from(steep.max().unwrap()) / 1000.0;
            compared += 1;
            if (ours - theirs).abs() > 0.003 + 0.3 * steep {
                wrong.push((at, ours, theirs));
            }
        }
        assert!(compared > 4000, "{name}: {compared}");
        assert!(wrong.is_empty(), "{name}: {} of {compared}, {:?}", wrong.len(), wrong[0]);
        // The numbers of bodies belong to the shapes.
        let bodies: BTreeMap<_, _> =
            segments.shapes().iter().copied().zip(segments.bodies().iter().copied()).collect();
        for (shape, body) in bodies {
            // Those of the world come first.
            let is_box = name.starts_with("shapes") && shape == 8;
            let expected = if shape < 0 { -1 } else { i32::from(is_box) };
            assert_eq!(body, expected, "{name}: shape {shape}");
        }
    });
}

/// Every kind of picture on every kind of shape, and the sky. A picture that is mirrored,
/// turned, or has another size on one shape differs on a third of its pixels. The rest is that
/// each renderer has its own way to make small pictures smaller: up to 7 % on the cylinder, where
/// they repeat most.
#[test]
fn pictures_lie_on_shapes_as_in_mujoco() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = scene("textures");
    let mut renderer = renderer();
    for (number, name) in ["main", "back"].into_iter().enumerate() {
        let camera = world.camera(number).unwrap();
        let image = draw(&world, &camera, &Overlay::new());
        let mut segments = SegmentImage::default();
        renderer.draw_segments(&world, &camera, crate::SIZE, &mut segments).unwrap();
        let colors = theirs(&format!("textures-{name}-colors"));
        let mut shares: BTreeMap<i32, [u32; 2]> = BTreeMap::new();
        for (at, around) in inner(crate::SIZE) {
            let shape = segments.shapes()[at];
            if around.iter().any(|&other| segments.shapes()[other] != shape) {
                continue;
            }
            let ours = &image.pixels()[4 * at..4 * at + 3];
            let differs = ours
                .iter()
                .zip(&colors[3 * at..])
                .any(|(ours, theirs)| ours.abs_diff(*theirs) > 60);
            let [count, wrong] = shares.entry(shape).or_default();
            *count += 1;
            *wrong += u32::from(differs);
        }
        assert!(shares.len() >= 12, "{shares:?}");
        for (shape, [count, wrong]) in shares {
            assert!(wrong * 10 <= count, "{name}: shape {shape} differs on {wrong} of {count}");
        }
    }
}
