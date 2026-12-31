//! How long pictures take. `docs/benchmarks.md` has results and explains them.
//!
//! ```sh
//! cargo bench -p rustaerial-render --bench drawing
//! ```
//!
//! Prints Markdown tables. Other programs disturb some measurements, so all settings take turns,
//! round after round.

use std::fmt::Write as _;
use std::sync::Arc;
use std::time::Instant;

use rustaerial_model::State;
use rustaerial_render::{
    CameraImages, CameraRequest, DepthImage, Driver, Gpu, Image, Overlay, PixelOrder, Renderer,
    World,
};

const ROUNDS: usize = 40;

/// Terrain with 10,000 cells, a floor with a texture, 200 obstacles of all basic shapes, and a
/// drone with a camera.
fn typical() -> World {
    let mut heights = String::new();
    for cell in 0..101 * 101 {
        let (row, column) = (f64::from(cell / 101), f64::from(cell % 101));
        let height = (row * 0.21).sin() * (column * 0.17).cos() + 1.0;
        write!(heights, "{height:.3} ").expect("a text has room");
    }
    let mut obstacles = String::new();
    for number in 0..200 {
        let kind = ["box", "cylinder", "capsule", "ellipsoid", "sphere"][number % 5];
        let (x, y) = (number % 20, number / 20);
        write!(
            obstacles,
            "<geom type='{kind}' size='.2 .15 .3' pos='{} {} .5' euler='{} 20 0' \
             rgba='.{} .5 .4 1'/>",
            2 * x,
            2 * y,
            10 * number,
            1 + number % 9
        )
        .expect("a text has room");
    }
    world(&format!(
        "<asset><hfield name='hills' nrow='101' ncol='101' size='20 20 2 .1'
           elevation='{heights}'/>
           <texture name='tiles' type='2d' builtin='checker' width='256' height='256'/>
           <material name='tiles' texture='tiles' texrepeat='1 1' texuniform='true'/></asset>
         <worldbody>
           <light pos='10 5 20' dir='0 0 -1' cutoff='60'/>
           <light type='directional' dir='1 1 -1' castshadow='false' diffuse='.3 .3 .3'/>
           <geom type='plane' size='0 0 1' material='tiles'/>
           <geom type='hfield' hfield='hills' pos='15 35 0'/>{obstacles}
           <body pos='-2 -2 3'><freejoint/>
             <geom type='box' size='.15 .15 .04' mass='1'/>
             <geom type='cylinder' size='.1 .01' pos='.15 .15 .05'/>
             <geom type='cylinder' size='.1 .01' pos='-.15 .15 .05'/>
             <geom type='cylinder' size='.1 .01' pos='-.15 -.15 .05'/>
             <geom type='cylinder' size='.1 .01' pos='.15 -.15 .05'/>
             <camera pos='.2 .2 0' xyaxes='1 -1 0 .3 .3 1' fovy='70'/></body>
         </worldbody>"
    ))
}

/// A room for learning: a floor, 20 obstacles and a drone with a camera.
fn room() -> World {
    let mut obstacles = String::new();
    for number in 0..20 {
        let kind = ["box", "cylinder", "capsule", "sphere"][number % 4];
        let (x, y) = (3 + 2 * (number % 5), 2 * (number / 5));
        write!(obstacles, "<geom type='{kind}' size='.2 .5 .5' pos='{x} {} .5'/>", y - 3)
            .expect("a text has room");
    }
    world(&format!(
        "<worldbody><light pos='4 0 8'/><geom type='plane' size='0 0 1'/>{obstacles}
           <body pos='0 0 1'><freejoint/><geom type='box' size='.15 .15 .04' mass='1'/>
             <camera pos='.2 0 0' xyaxes='0 -1 0 0 0 1' fovy='90'/></body></worldbody>"
    ))
}

fn world(content: &str) -> World {
    let text = format!("<mujoco>{content}</mujoco>");
    let loaded = rustaerial_format::Loader::new().load_text(&text, "").expect("it is valid");
    World::new(Arc::new(loaded.model), &loaded.scene).expect("it fits")
}

/// The least, the median and the greatest of some times, in milliseconds.
fn spread(mut times: Vec<f64>) -> [f64; 3] {
    times.sort_by(f64::total_cmp);
    [times[0], times[times.len() / 2], times[times.len() - 1]]
}

/// Calls all of these in turns.
fn measure(calls: &mut [Box<dyn FnMut() + '_>]) -> Vec<[f64; 3]> {
    let mut times = vec![Vec::new(); calls.len()];
    // The first round only makes memory.
    for round in 0..=ROUNDS {
        for (call, times) in calls.iter_mut().zip(&mut times) {
            let started = Instant::now();
            call();
            if round > 0 {
                times.push(started.elapsed().as_secs_f64() * 1e3);
            }
        }
    }
    times.into_iter().map(spread).collect()
}

fn open() -> Renderer {
    Gpu::open(Driver::Best).and_then(Renderer::new).expect("this needs something that draws")
}

fn large() {
    let world = typical();
    let camera = world.camera(0).expect("it has one");
    let sizes = [[640, 480], [1280, 720], [1920, 1080], [3840, 2160]];
    let mut calls: Vec<Box<dyn FnMut() + '_>> = Vec::new();
    for size in sizes {
        let (mut renderer, mut image) = (open(), Image::default());
        let (world, camera) = (&world, &camera);
        calls.push(Box::new(move || {
            let (none, order) = (Overlay::new(), PixelOrder::Rgba);
            renderer.draw(world, camera, &none, size, order, &mut image).expect("it draws");
        }));
        let (mut renderer, mut image) = (open(), DepthImage::default());
        calls.push(Box::new(move || {
            renderer.draw_depth(world, camera, size, &mut image).expect("it draws");
        }));
    }
    let times = measure(&mut calls);
    println!("| Picture | What | Least ms | Median ms | Greatest ms | Pictures/s |");
    println!("|---|---|---|---|---|---|");
    let names = sizes.iter().flat_map(|size| ["colours", "distances"].map(|what| (size, what)));
    for (([width, height], what), [least, median, most]) in names.zip(times) {
        let rate = 1e3 / median;
        println!(
            "| {width} x {height} | {what} | {least:.2} | {median:.2} | {most:.2} | {rate:.0} |"
        );
    }
}

fn small() {
    let what = [
        ("colours", [true, false, false]),
        ("distances", [false, true, false]),
        ("numbers", [false, false, true]),
        ("all", [true, true, true]),
    ];
    let mut settings = Vec::new();
    for (copies, side) in [(64, 64), (1024, 64), (1024, 128)] {
        settings.extend(what.map(|(name, parts)| (copies, side, name, parts)));
    }
    let calls = settings.iter().map(|&(copies, side, _, [color, depth, segmentation])| {
        let (mut world, mut renderer, mut images) = (room(), open(), CameraImages::default());
        let request = CameraRequest {
            cameras: vec![0],
            width: side,
            height: side,
            color,
            depth,
            segmentation,
        };
        let mut state = State::new(world.model());
        Box::new(move || {
            let place = |copy: usize, world: &mut World| {
                state.positions[1] = f64::from(u32::try_from(copy).unwrap_or(0)) * 1e-3;
                world.update(&state)
            };
            let drawn = renderer.draw_copies(&mut world, copies, place, &request, &mut images);
            drawn.expect("it draws");
        }) as Box<dyn FnMut()>
    });
    let mut calls: Vec<_> = calls.collect();
    let times = measure(&mut calls);
    println!("| Copies | Picture | What | Least ms | Median ms | Greatest ms | Pictures/s |");
    println!("|---|---|---|---|---|---|---|");
    for ((copies, side, name, _), [least, median, most]) in settings.iter().zip(times) {
        let rate = f64::from(u32::try_from(*copies).unwrap_or(0)) * 1e3 / median;
        println!(
            "| {copies} | {side} x {side} | {name} | {least:.2} | {median:.2} | {most:.2} | \
             {rate:.0} |"
        );
    }
}

fn main() {
    let renderer = open();
    println!("{:?}\n", renderer.gpu().info());
    large();
    println!();
    small();
}
