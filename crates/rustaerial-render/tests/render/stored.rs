//! Pictures that are stored beside this test, so that a change of any of them is seen.
//!
//! They were drawn by this renderer, on a graphics card with Metal. After a change on purpose,
//! look at the new ones and store them:
//!
//! ```sh
//! STORE_PICTURES=1 cargo test -p rustaerial-render --test render stored
//! ```
//!
//! Whether they are right is what the other tests here say, `mujoco.rs` above all.

use std::path::{Path, PathBuf};
use std::{env, fs};

use rustaerial_math::{Frame, Quat};
use rustaerial_render::{
    Arrow, Axes, Camera, Driver, Gpu, Highlight, Image, Line, Overlay, PixelOrder, Point, Renderer,
    Trail, World,
};

use crate::{point, scene, shapes};

/// Cards may round differently, look at other places of a pixel, and mix the pixels of a
/// texture with less exact weights. In flat parts of a picture that is one or two steps of 255,
/// so this is a difference that nobody sees.
const SAME: u8 = 6;
/// At the edges of shapes, of shadows and in textures, one of the four places of a pixel can be
/// on the other side, which changes it by any amount. This share of all pixels may differ.
const EDGES: f64 = 0.01;
/// What lies on top of a world is small and has many edges. This share of the pixels that it
/// changes may differ. It is less than half of the smallest part of any of these pictures, and
/// `a_missing_part_is_noticed` makes sure of that.
const OVERLAY_EDGES: f64 = 0.05;

fn folder() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/pictures")
}

/// The columns, the rows, and three bytes of each pixel.
pub fn read(path: &Path) -> ([u32; 2], Vec<u8>) {
    let file = fs::File::open(path).unwrap_or_else(|error| panic!("{}: {error}", path.display()));
    let mut reader = png::Decoder::new(std::io::BufReader::new(file)).read_info().unwrap();
    let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut pixels).unwrap();
    pixels.truncate(info.buffer_size());
    ([info.width, info.height], pixels)
}

fn is_same(a: &[u8], b: &[u8]) -> bool {
    a.iter().zip(b).all(|(a, b)| a.abs_diff(*b) <= SAME)
}

/// Textures are mixed in the plain way here. In the usual one, which keeps them sharp far away,
/// 10 % of the pixels of `textures.png` differ with Mesa's llvmpipe, which cannot do it, and
/// 2 % with WARP. `mujoco.rs` looks at textures that are mixed in the usual way.
fn picture(world: &World, camera: &Camera, overlay: &Overlay, size: [u32; 2]) -> Image {
    let gpu = Gpu::open(Driver::Best).expect("these tests need something that draws");
    let mut renderer = Renderer::with_sharpness(gpu, 1).unwrap();
    let mut image = Image::default();
    renderer.draw(world, camera, overlay, size, PixelOrder::Rgba, &mut image).unwrap();
    image
}

/// The three bytes of each pixel of the stored picture. With `STORE_PICTURES`, `image` is
/// stored first.
fn stored(name: &str, image: &Image) -> Vec<u8> {
    let path = folder().join(format!("{name}.png"));
    if env::var_os("STORE_PICTURES").is_some() {
        image.write_png(&path, true).unwrap();
    }
    let (size, stored) = read(&path);
    assert_eq!(size, [image.width(), image.height()]);
    stored
}

/// Refuses a picture of which too much is not as stored.
fn judge(name: &str, image: &Image, share: f64, most: f64) {
    if share > most {
        // Beside other files of the build, to look at.
        let found = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}.png"));
        image.write_png(&found, true).unwrap();
        panic!("{:.2} % of {name}.png differ, see {}", 100.0 * share, found.display());
    }
}

/// Compares a picture with the stored one of this name.
fn compare(name: &str, image: &Image) {
    let stored = stored(name, image);
    let pairs = image.pixels().as_chunks::<4>().0.iter().zip(stored.as_chunks::<3>().0);
    let differ = pairs.filter(|(drawn, stored)| !is_same(&drawn[..3], &stored[..])).count();
    judge(name, image, share(differ, stored.len() / 3), EDGES);
}

fn share(part: usize, all: usize) -> f64 {
    let number = |count: usize| f64::from(u32::try_from(count).unwrap());
    number(part) / number(all.max(1))
}

/// A picture with and without something on top.
struct Pair<'p> {
    with: &'p [[u8; 3]],
    without: &'p [[u8; 3]],
}

/// Of the pixels that the overlay changes in one pair or the other, the share that is not the
/// same in both. All others count for nothing: they are of the world, which has a picture of its
/// own.
fn overlay_difference(drawn: &Pair<'_>, stored: &Pair<'_>) -> f64 {
    let (mut changed, mut differ) = (0, 0);
    let pixels = drawn.with.iter().zip(drawn.without).zip(stored.with.iter().zip(stored.without));
    for ((with, without), (stored_with, stored_without)) in pixels {
        if is_same(with, without) && is_same(stored_with, stored_without) {
            continue;
        }
        changed += 1;
        differ += usize::from(!is_same(with, stored_with));
    }
    share(differ, changed)
}

fn colors(image: &Image) -> Vec<[u8; 3]> {
    image
        .pixels()
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&[red, green, blue, _]| [red, green, blue])
        .collect()
}

#[test]
fn scenes_look_as_they_did() {
    if !rustaerial_render::can_test() {
        return;
    }
    for name in ["shapes", "surfaces", "textures"] {
        let world = scene(name);
        assert_eq!(world.left_out(), [] as [String; 0], "{name}");
        let camera = world.camera(0).unwrap();
        compare(name, &picture(&world, &camera, &Overlay::new(), crate::SIZE));
    }
}

/// The world below the overlays, and where it is seen from.
fn table() -> (World, Camera) {
    let world = shapes(
        "<light pos='1 -1 3' dir='-.3 .3 -1'/><geom type='plane' size='0 0 1' rgba='.7 .75 .7 1'/>
         <body pos='0 0 .4'><freejoint/><geom type='box' size='.25 .25 .1' rgba='.3 .4 .6 1'/></body>",
    );
    (world, Camera::look_at(point(1.6, -1.8, 1.4), point(0.0, 0.0, 0.35)))
}

/// Everything that can lie on top of a world, by the names of the pictures.
fn overlays() -> [(&'static str, Overlay); 6] {
    let none = Overlay::default;
    let arrow = |from, to, color| Arrow { from, to, width: 0.03, color };
    let spiral = |step: u8| {
        let angle = f64::from(step) * 0.3;
        point(0.5 * angle.cos(), 0.5 * angle.sin(), 0.15 + 0.012 * f64::from(step))
    };
    let turned = Quat::new(0.9, 0.2, -0.3, 0.1).normalized();
    let axes = |attitude, position, length| Axes {
        pose: Frame::new(attitude, position),
        length,
        is_on_top: false,
    };
    [
        // The last one goes through the box, which hides a part of it.
        (
            "arrows",
            Overlay {
                arrows: vec![
                    arrow(point(0.2, 0.2, 0.5), point(0.2, 0.2, 1.0), [0.9, 0.2, 0.1, 1.0]),
                    arrow(point(-0.2, -0.2, 0.5), point(-0.2, -0.2, 0.62), [0.1, 0.6, 0.2, 1.0]),
                    arrow(point(-0.6, 0.0, 0.4), point(0.6, 0.0, 0.4), [0.9, 0.7, 0.1, 0.6]),
                ],
                ..none()
            },
        ),
        (
            "lines",
            Overlay {
                lines: (0..5_u8)
                    .map(|number| {
                        let y = f64::from(number) * 0.2 - 0.4;
                        let width = 1.0 + f64::from(number);
                        let color = [0.1, 0.1, 0.5, 1.0];
                        // Above the box, so that all of each is seen.
                        Line { from: point(-0.6, y, 0.55), to: point(0.6, y, 0.75), width, color }
                    })
                    .collect(),
                ..none()
            },
        ),
        (
            "trail",
            Overlay {
                trails: vec![Trail {
                    points: (0..60).map(spiral).collect(),
                    width: 3.0,
                    color: [0.9, 0.1, 0.1, 1.0],
                    oldest_color: [0.9, 0.9, 0.2, 1.0],
                }],
                ..none()
            },
        ),
        (
            "axes",
            Overlay {
                axes: vec![
                    axes(Quat::IDENTITY, point(0.0, 0.0, 0.5), 0.4),
                    axes(turned, point(0.5, -0.4, 0.1), 0.25),
                ],
                ..none()
            },
        ),
        (
            "points",
            Overlay {
                points: [(-0.25, -0.25), (0.25, -0.25), (0.25, 0.25), (-0.25, 0.25)]
                    .map(|(x, y): (f64, f64)| {
                        let color = [0.95, 0.3, 0.1, 1.0];
                        Point { position: point(x, y, 0.5), width: 9.0, color, is_on_top: false }
                    })
                    .to_vec(),
                ..none()
            },
        ),
        (
            "highlight",
            Overlay {
                highlights: vec![Highlight { body: 1, color: [1.0, 0.6, 0.1, 0.6] }],
                ..none()
            },
        ),
    ]
}

const SMALL: [u32; 2] = [160, 120];

#[test]
fn overlays_look_as_they_did() {
    if !rustaerial_render::can_test() {
        return;
    }
    let (world, camera) = table();
    let below = picture(&world, &camera, &Overlay::new(), SMALL);
    compare("table", &below);
    let stored_below = stored("table", &below);
    let below = colors(&below);
    for (name, overlay) in overlays() {
        let image = picture(&world, &camera, &overlay, SMALL);
        let stored = stored(name, &image);
        let drawn = Pair { with: &colors(&image), without: &below };
        let known = Pair { with: stored.as_chunks().0, without: stored_below.as_chunks().0 };
        judge(name, &image, overlay_difference(&drawn, &known), OVERLAY_EDGES);
    }
}

/// A test of the test: without any one part of an overlay, its picture is refused, with a good
/// distance to what cards may do differently.
#[test]
fn a_missing_part_is_noticed() {
    /// The overlay without each of its parts.
    fn without_one(overlay: &Overlay) -> Vec<Overlay> {
        fn less<T: Clone>(list: &[T], set: impl Fn(Vec<T>) -> Overlay) -> Vec<Overlay> {
            let without = |left_out: usize| {
                let kept = list.iter().enumerate().filter(|(number, _)| *number != left_out);
                set(kept.map(|(_, part)| part.clone()).collect())
            };
            (0..list.len()).map(without).collect()
        }
        let all = || overlay.clone();
        [
            less(&overlay.arrows, |arrows| Overlay { arrows, ..all() }),
            less(&overlay.lines, |lines| Overlay { lines, ..all() }),
            less(&overlay.trails, |trails| Overlay { trails, ..all() }),
            less(&overlay.axes, |axes| Overlay { axes, ..all() }),
            less(&overlay.points, |points| Overlay { points, ..all() }),
            less(&overlay.highlights, |highlights| Overlay { highlights, ..all() }),
        ]
        .concat()
    }
    if !rustaerial_render::can_test() {
        return;
    }
    let (world, camera) = table();
    let draw = |overlay: &Overlay| colors(&picture(&world, &camera, overlay, SMALL));
    let below = draw(&Overlay::new());
    for (name, overlay) in overlays() {
        let whole = draw(&overlay);
        let parts = without_one(&overlay);
        assert!(!parts.is_empty(), "{name}");
        for (number, less) in parts.iter().enumerate() {
            let less = Pair { with: &draw(less), without: &below };
            let share = overlay_difference(&less, &Pair { with: &whole, without: &below });
            assert!(share > 2.0 * OVERLAY_EDGES, "{name} without part {number}: {share}");
        }
    }
}
