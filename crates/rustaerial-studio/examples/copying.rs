//! Measures how long pictures take to get into the window, at three sizes:
//!
//! ```text
//! cargo run --release --example copying              without a window (Linux and macOS)
//! cargo run --release --example copying -- --window  in a window, for some seconds
//! ```
//!
//! The numbers and what they decided are in openspec/changes/add-viewer/design.md.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;
use std::time::{Duration, Instant};

use gpui::prelude::*;
use gpui::{
    Context, Corners, Entity, HeadlessAppContext, RenderImage, Window, WindowBounds, WindowOptions,
    canvas, px, size,
};
use image::{Frame, RgbaImage};
use rustaerial_model::State;
use rustaerial_render::{Driver, Gpu, Image, Overlay, PixelOrder, Renderer, World};
use rustaerial_session::{LoadRequest, Session};

const SIZES: [[u32; 2]; 3] = [[1280, 720], [1920, 1080], [3840, 2160]];
/// The first ones make buffers and pipelines, and are not counted.
const WARM_UP: usize = 20;
const FRAMES: usize = 100;

/// The times of each size. They are filled while painting.
#[derive(Default)]
struct Times {
    draw: Vec<Duration>,
    copy: Vec<Duration>,
    between: Vec<Duration>,
    last: Option<Instant>,
}

struct Bench {
    renderer: Renderer,
    world: World,
    state: State<f64>,
    old: Option<Arc<RenderImage>>,
    times: Rc<RefCell<Times>>,
    size: usize,
}

impl Bench {
    fn new() -> Self {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/race.xml");
        let session = Session::load(&LoadRequest::file(path)).expect("the example is there");
        let world = World::new(Arc::clone(session.model()), session.scene()).expect("it fits");
        let renderer = Gpu::open(Driver::Best).and_then(Renderer::new);
        let renderer = renderer.unwrap_or_else(|error| panic!("{error}"));
        let info = renderer.gpu().info();
        println!("{} ({}), {}", info.name, info.interface, std::env::consts::OS);
        println!("Median and 95th percentile in milliseconds:");
        println!("       size       draw and read      copy to GPUI    between frames");
        let state = State::new(session.model());
        Self { renderer, world, state, old: None, times: Rc::default(), size: 0 }
    }

    /// Whether all sizes were measured. Prints a line at the end of each.
    fn is_done(&mut self) -> bool {
        let is_full = self.times.borrow().copy.len() >= WARM_UP + FRAMES;
        if is_full {
            let times = self.times.take();
            let [width, height] = SIZES[self.size];
            let [draw, copy, between] = [times.draw, times.copy, times.between].map(summary);
            println!("{:>11}  {draw:>18}  {copy:>16}  {between:>16}", format!("{width}x{height}"));
            self.size += 1;
        }
        self.size == SIZES.len()
    }
}

fn summary(mut times: Vec<Duration>) -> String {
    times.drain(..WARM_UP.min(times.len()));
    times.sort();
    let at = |share: usize| times[(times.len() - 1) * share / 100].as_secs_f64() * 1e3;
    format!("{:.2} / {:.2}", at(50), at(95))
}

impl Render for Bench {
    fn render(&mut self, window: &mut Window, _: &mut Context<Self>) -> impl IntoElement {
        if self.is_done() {
            return canvas(|_, _, _| {}, |_, (), _, _| {}).size_full();
        }
        let started = Instant::now();
        // It turns, so every picture is another one.
        self.state.positions[0] += 0.001;
        self.world.update(&self.state).expect("it is finite");
        let mut picture = Image::default();
        let camera = self.world.overview();
        let (overlay, size) = (Overlay::new(), SIZES[self.size]);
        let result = self.renderer.draw(
            &self.world,
            &camera,
            &overlay,
            size,
            PixelOrder::Bgra,
            &mut picture,
        );
        result.unwrap_or_else(|error| panic!("{error}"));
        let drawn = started.elapsed();

        let old = self.old.take();
        let times = Rc::clone(&self.times);
        let started = Instant::now();
        let pixels = RgbaImage::from_raw(size[0], size[1], picture.into_pixels());
        let frame = Frame::new(pixels.expect("it has this size"));
        let image = Arc::new(RenderImage::new(vec![frame]));
        self.old = Some(Arc::clone(&image));
        if let Some(old) = old {
            window.drop_image(old).expect("it was shown");
        }
        let made = started.elapsed();
        window.request_animation_frame();
        canvas(
            |_, _, _| {},
            move |bounds, (), window, _| {
                let started = Instant::now();
                let painted =
                    window.paint_image(bounds, bounds, Corners::default(), image, 0, false);
                painted.expect("there is room for it");
                let now = Instant::now();
                let mut times = times.borrow_mut();
                times.draw.push(drawn);
                times.copy.push(made + (now - started));
                if let Some(last) = times.last.replace(now) {
                    times.between.push(now - last);
                }
            },
        )
        .size_full()
    }
}

fn main() {
    if std::env::args().any(|argument| argument == "--window") {
        in_window();
    } else if cfg!(windows) {
        eprintln!("On Windows, GPUI needs a window: add -- --window");
        std::process::exit(2);
    } else {
        in_memory();
    }
}

fn in_window() {
    gpui_platform::application().run(|cx| {
        let bounds = WindowBounds::centered(None, size(px(960.0), px(540.0)), cx);
        let options = WindowOptions { window_bounds: Some(bounds), ..WindowOptions::default() };
        cx.spawn(async move |cx| {
            let opened = cx.update(|cx| {
                // A window behind others is not drawn.
                cx.activate(true);
                cx.open_window(options, |_, cx| {
                    let bench = cx.new(|_| Bench::new());
                    cx.observe_release(&bench, |_, cx| cx.quit()).detach();
                    bench
                })
            });
            let window = opened.await.expect("a window is needed");
            loop {
                cx.background_executor().timer(Duration::from_millis(100)).await;
                let is_done = window.update(cx, |bench, _, _| bench.size == SIZES.len());
                if is_done.unwrap_or(true) {
                    cx.update(|cx| cx.quit());
                    return;
                }
            }
        })
        .detach();
    });
}

/// The same without a window, so the display does not set the pace.
fn in_memory() {
    let mut app = HeadlessAppContext::with_platform(
        gpui_platform::bench_text_system(),
        Arc::new(()),
        gpui_platform::current_headless_renderer,
    );
    let mut bench: Option<Entity<Bench>> = None;
    let window = app.open_window(size(px(960.0), px(540.0)), |_, cx| {
        bench.insert(cx.new(|_| Bench::new())).clone()
    });
    let window = window.expect("no window is needed");
    let bench = bench.expect("the window has it");
    while app.read_entity(&bench, |bench, _| bench.size < SIZES.len()) {
        app.update_entity(&bench, |_, cx| cx.notify());
        app.run_until_parked();
        // It also makes the card draw the frame, so its work does not pile up.
        app.capture_screenshot(window.into()).expect("GPUI draws into memory");
    }
}
