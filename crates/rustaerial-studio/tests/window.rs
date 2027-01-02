//! The window with everything in it, but not on any screen. GPUI draws it with the
//! graphics card into memory. It cannot do so on Windows, where this says so and passes.
//!
//! With `RUSTAERIAL_PICTURES=folder`, the pictures of the window are written there, for people
//! who want to see how it looks.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::thread::sleep;
use std::time::{Duration, Instant};

use gpui::prelude::*;
use gpui::{
    AnyWindowHandle, Entity, ExternalPaths, FileDropEvent, HeadlessAppContext, KeyUpEvent,
    Keystroke, Modifiers, MouseButton, MouseDownEvent, MouseMoveEvent, MouseUpEvent, PlatformInput,
    point, px, size,
};
use gpui_component::{Root, Theme, ThemeMode};
use rustaerial_render::{Camera, Driver, Gpu, Image, Overlay, PixelOrder, Renderer, World};
use rustaerial_session::{
    Analysis, FileRequest, LoadRequest, RecordRate, RecordRequest, Session, TrimRequest, Wanted,
};
use rustaerial_studio::importing::fields::Key;
use rustaerial_studio::importing::{Page, Thing};
use rustaerial_studio::{
    Document, Gamepads, Importing, Level, Mark, OpenRequest, Orbit, PadButton, Recording, Studio,
};

const LONG: Duration = Duration::from_secs(30);
const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

macro_rules! command {
    ($key:literal) => {
        if cfg!(target_os = "macos") { concat!("cmd-", $key) } else { concat!("ctrl-", $key) }
    };
}

type Test = (&'static str, fn(&mut Window));

fn main() {
    if cfg!(windows) {
        println!("not tested: GPUI draws nothing without a window on Windows");
        return;
    }
    if !rustaerial_render::can_test() {
        return;
    }
    let tests: [Test; 15] = [
        ("tab_reaches_everything", tab_reaches_everything),
        ("the_end_of_the_app_finishes_the_recording", the_end_of_the_app_finishes_the_recording),
        ("an_empty_window_asks_for_a_model", an_empty_window_asks_for_a_model),
        ("mistakes_are_explained", mistakes_are_explained),
        ("the_picture_is_that_of_the_renderer", the_picture_is_that_of_the_renderer),
        ("the_mouse_chooses_and_turns", the_mouse_chooses_and_turns),
        ("dragging_the_time_bar_shows_that_moment", dragging_the_time_bar_shows_that_moment),
        ("forces_and_more_are_shown_on_request", forces_and_more_are_shown_on_request),
        ("keys_fly_the_vehicle", keys_fly_the_vehicle),
        ("the_sticks_of_a_gamepad_fly_the_vehicle", the_sticks_of_a_gamepad_fly_the_vehicle),
        ("a_dropped_recording_is_shown", a_dropped_recording_is_shown),
        ("a_model_opens_in_a_steady_flight", a_model_opens_in_a_steady_flight),
        ("a_recording_of_an_edited_model_opens_both", a_recording_of_an_edited_model_opens_both),
        ("values_are_found_and_changed_with_keys", values_are_found_and_changed_with_keys),
        ("a_dropped_drawing_becomes_a_model", a_dropped_drawing_becomes_a_model),
    ];
    for (name, test) in tests {
        test(&mut Window::new());
        println!("{name} ... ok");
    }
}

/// A window with the app.
struct Window {
    app: HeadlessAppContext,
    handle: AnyWindowHandle,
    studio: Entity<Studio>,
}

impl Window {
    fn new() -> Self {
        let mut app = HeadlessAppContext::with_platform(
            gpui_platform::bench_text_system(),
            Arc::new(gpui_kit_assets::Assets),
            gpui_platform::current_headless_renderer,
        );
        // The simulation and the drawing have threads that GPUI does not know.
        app.allow_parking();
        app.update(rustaerial_studio::window::init);
        let mut studio = None;
        let window = app
            .open_window(size(px(1200.0), px(760.0)), |window, cx| {
                let entity = cx.new(|cx| Studio::new(window, cx));
                studio = Some(entity.clone());
                cx.new(|cx| Root::new(entity, window, cx))
            })
            .unwrap();
        Self { app, handle: window.into(), studio: studio.unwrap() }
    }

    fn update<R>(
        &mut self,
        change: impl FnOnce(&mut Studio, &mut gpui::Window, &mut gpui::Context<Studio>) -> R,
    ) -> R {
        let studio = self.studio.clone();
        let update = |_, window: &mut gpui::Window, cx: &mut gpui::App| {
            studio.update(cx, |studio, cx| change(studio, window, cx))
        };
        self.app.update_window(self.handle, update).unwrap()
    }

    /// Shows new frames until something is so.
    fn wait(&mut self, what: &str, is_so: impl Fn(&mut Studio) -> bool) {
        let started = Instant::now();
        loop {
            // Its clock stands still otherwise, and so do the hands.
            self.app.advance_clock(Duration::from_millis(10));
            self.app.run_until_parked();
            self.app.capture_screenshot(self.handle).unwrap();
            // There is no display that asks for the next frame of what moves.
            let is_so = self.update(|studio, _, cx| {
                cx.notify();
                is_so(studio)
            });
            if is_so {
                return;
            }
            let problem = self.update(|studio, _, _| studio.problem().map(String::from));
            assert!(started.elapsed() < LONG, "{what}: {problem:?}");
            sleep(Duration::from_millis(5));
        }
    }

    fn open(&mut self, paths: &[PathBuf]) {
        let request = OpenRequest::from_paths(paths).unwrap();
        self.update(|studio, window, cx| studio.open(request, window, cx));
        self.wait("opening", |studio| studio.time().is_some());
    }

    fn example(&mut self) {
        self.open(&[Path::new(EXAMPLES).join("quadrotor.xml")]);
    }

    fn document<R>(&mut self, look: impl FnOnce(&mut Document) -> R) -> R {
        self.update(|studio, _, _| look(studio.document_mut().unwrap()))
    }

    fn key(&mut self, name: &'static str) {
        let stroke = Keystroke::parse(name).unwrap();
        let press = |_, window: &mut gpui::Window, cx: &mut gpui::App| {
            window.dispatch_keystroke(stroke, cx);
        };
        self.app.update_window(self.handle, press).unwrap();
        self.app.run_until_parked();
        self.app.capture_screenshot(self.handle).unwrap();
    }

    fn type_text(&mut self, text: &'static str) {
        for place in 0..text.len() {
            self.key(&text[place..=place]);
        }
    }

    fn send(&mut self, input: PlatformInput) {
        let send = |_, window: &mut gpui::Window, cx: &mut gpui::App| {
            window.dispatch_event(input, cx);
        };
        self.app.update_window(self.handle, send).unwrap();
        self.app.run_until_parked();
    }

    /// Presses the left button at one place and lets it go at another, with a stop between.
    fn drag(&mut self, from: [f32; 2], to: [f32; 2]) {
        let place = |[x, y]: [f32; 2]| point(px(x), px(y));
        let (button, modifiers) = (MouseButton::Left, Modifiers::default());
        self.send(PlatformInput::MouseDown(MouseDownEvent {
            button,
            position: place(from),
            modifiers,
            click_count: 1,
            first_mouse: false,
        }));
        for position in [place([from[0].midpoint(to[0]), from[1].midpoint(to[1])]), place(to)] {
            let pressed_button = Some(button);
            self.send(PlatformInput::MouseMove(MouseMoveEvent {
                position,
                pressed_button,
                modifiers,
            }));
        }
        let up = MouseUpEvent { button, position: place(to), modifiers, click_count: 1 };
        self.send(PlatformInput::MouseUp(up));
    }

    /// Writes the window into a file, if somebody wants to see it, in light and in dark.
    fn show(&mut self, name: &str) {
        let Some(folder) = std::env::var_os("RUSTAERIAL_PICTURES") else { return };
        for (mode, end) in [(ThemeMode::Light, "light"), (ThemeMode::Dark, "dark")] {
            self.app.update(|cx| Theme::change(mode, None, cx));
            self.update(|_, _, cx| cx.notify());
            self.app.run_until_parked();
            let picture = self.app.capture_screenshot(self.handle).unwrap();
            let picture: image::RgbaImage = picture;
            write_png(&Path::new(&folder).join(format!("{name}-{end}.png")), &picture);
        }
    }
}

fn write_png(path: &Path, picture: &image::RgbaImage) {
    let file = std::fs::File::create(path).unwrap();
    let mut encoder = png::Encoder::new(file, picture.width(), picture.height());
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_compression(png::Compression::High);
    let pixels = picture.pixels().flat_map(|pixel| [pixel.0[0], pixel.0[1], pixel.0[2]]);
    let pixels: Vec<u8> = pixels.collect();
    encoder.write_header().unwrap().write_image_data(&pixels).unwrap();
}

fn an_empty_window_asks_for_a_model(window: &mut Window) {
    window.show("empty");
    // The keys do nothing bad without a model.
    for key in ["space", ".", "backspace", "t", "g", "f", "end", "f1", "escape", command!("f")] {
        window.key(key);
    }
    window.key("f1");
    window.show("help");
    window
        .update(|studio, _, _| assert!(studio.document().is_none() && studio.problem().is_none()));
}

fn mistakes_are_explained(window: &mut Window) {
    let folder = std::env::temp_dir().join(format!("rustaerial-window-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let path = folder.join("broken.xml");
    std::fs::write(&path, "<mujoco><worldbody><bodi/></worldbody></mujoco>").unwrap();
    window.update(|studio, window, cx| studio.open_paths(&[path], window, cx));
    window.wait("the message", |studio| studio.problem().is_some());
    std::fs::remove_dir_all(&folder).unwrap();
    let problem = |window: &mut Window| {
        window.update(|studio, _, _| studio.problem().unwrap_or_default().to_owned())
    };
    let text = problem(window);
    assert!(text.contains("broken.xml:1") && text.contains("bodi"), "{text}");
    window.show("mistake");
    window.update(|studio, window, cx| studio.open_paths(&["flight.csv".into()], window, cx));
    let text = problem(window);
    assert!(text.contains("Open the model"), "{text}");
    // A model that is right takes the message away.
    window.example();
    assert_eq!(problem(window), "");
}

/// Each picture is newer than the last, and has the same pixels as one that is drawn without
/// GPUI.
fn the_picture_is_that_of_the_renderer(window: &mut Window) {
    window.example();
    window.key("space");
    let mut last = 0.0;
    for _ in 0..5 {
        window.wait("a newer picture", |studio| studio.time().is_some_and(|time| time > last));
        last = window.update(|studio, _, _| studio.time()).unwrap();
    }
    window.key("backspace");
    window.wait("the start", |studio| studio.time() == Some(0.0));
    // It may still show the picture of a smaller view.
    for _ in 0..5 {
        window.app.run_until_parked();
        window.app.capture_screenshot(window.handle).unwrap();
        sleep(Duration::from_millis(50));
    }
    let shown = window.app.capture_screenshot(window.handle).unwrap();

    let path = Path::new(EXAMPLES).join("quadrotor.xml");
    let session = Session::load(&LoadRequest::file(path)).unwrap();
    let world = World::new(Arc::clone(session.model()), session.scene()).unwrap();
    let (center, radius) = world.focus();
    let camera: Camera = Orbit::around(center, radius).camera(None);
    let place = window.update(|studio, _, _| studio.picture_place());
    let scale = shown.width() / 1200;
    let [x, y, width, height] = place.map(|length| length * scale);
    let mut renderer = Renderer::new(Gpu::open(Driver::Best).unwrap()).unwrap();
    let mut expected = Image::default();
    let order = PixelOrder::Rgba;
    let overlay = Overlay::new();
    renderer.draw(&world, &camera, &overlay, [width, height], order, &mut expected).unwrap();
    // Around it is the mark of the keyboard, and below are words.
    let mut different = 0;
    for row in 4..height * 4 / 5 {
        for column in 4..width - 4 {
            let shown = shown.get_pixel(x + column, y + row).0;
            let expected = expected.pixel(column, row).unwrap();
            different += u32::from(shown.iter().zip(expected).any(|(a, b)| a.abs_diff(b) > 2));
        }
    }
    assert_eq!(different, 0, "of {width} x {height}");
}

fn the_mouse_chooses_and_turns(window: &mut Window) {
    window.example();
    let [x, y, width, height] = window.update(|studio, _, _| studio.picture_place());
    #[allow(clippy::cast_precision_loss, reason = "a place on the screen")]
    let middle = [(x + width / 2) as f32, (y + height / 2) as f32];
    window.drag(middle, middle);
    assert_eq!(window.document(|document| document.chosen()), Some(1));
    let before = window.document(|document| *document.orbit());
    window.drag(middle, [middle[0] + 60.0, middle[1] + 20.0]);
    let after = window.document(|document| *document.orbit());
    assert!(after.around != before.around && after.above > before.above);
    // A drag is no click.
    assert_eq!(window.document(|document| document.chosen()), Some(1));
    window.wait("the colour", |_| true);
    window.show("chosen");
    window.key("f");
    assert_eq!(window.document(|document| document.orbit().follows), Some(1));
    window.key("left");
    assert_ne!(window.document(|document| document.orbit().around), after.around);
    window.key("escape");
    assert_eq!(window.document(|document| document.chosen()), None);
}

/// The first and second scenario of the specification, with the mouse and with keys.
fn dragging_the_time_bar_shows_that_moment(window: &mut Window) {
    window.example();
    window.document(|document| {
        for value in ["body/chassis/position", "rotor/front_left/speed", "rotor/rear_left/speed"] {
            let value = document.search(value)[0];
            document.plot_or_not(value);
        }
        for (name, thrust) in [("m1", "2.9"), ("m2", "2.95"), ("m3", "3"), ("m4", "2.97")] {
            let value = document.search(&format!("actuator/{name}/control"))[0];
            document.change(value, thrust);
        }
    });
    window.key("space");
    window.wait("a run", |studio| studio.document().unwrap().timeline().end() > 1.5);
    let [x, y, width, height] = window.update(|studio, _, _| studio.time_place());
    #[allow(clippy::cast_precision_loss, reason = "a place on the screen")]
    let [x, y, width, height] = [x, y, width, height].map(|length| length as f32);
    let y = y + height / 2.0;
    window.drag([x + width - 3.0, y], [x + width / 4.0, y]);
    let time = window.document(|document| document.timeline().shown().time());
    let end = window.document(|document| document.timeline().end());
    assert!(time > 0.2 && time < 0.35 * end, "{time} of {end}");
    window.wait("the earlier picture", |studio| studio.time() == Some(time));
    window.show("earlier");
    window.key("right");
    let next = window.document(|document| document.timeline().shown().time());
    assert!(next > time && next < time + 0.05, "{time} {next}");
    window.key("end");
    window.wait("the present", |studio| {
        studio.document().unwrap().timeline().is_live() && studio.time() > Some(1.5)
    });
    window.show("running");
    // The pointer over a plot shows the values there.
    let [x, y, width, _] = window.update(|studio, _, _| studio.plot_place());
    let time = window.document(|document| document.timeline().shown().time());
    #[allow(clippy::cast_precision_loss, reason = "a place on the screen")]
    let place = [(x + width / 20) as f32, y as f32 + 10.0];
    window.send(PlatformInput::MouseMove(MouseMoveEvent {
        position: point(px(place[0]), px(place[1])),
        pressed_button: None,
        modifiers: Modifiers::default(),
    }));
    window.show("pointed");
    // It does not go there until it is pressed.
    assert!(window.document(|document| document.timeline().shown().time()) >= time);
    window.drag(place, place);
    let time = window.document(|document| document.timeline().shown().time());
    assert!((time - 0.5).abs() < 0.05, "{time}");
}

/// The scenario of the arrows, with keys.
fn forces_and_more_are_shown_on_request(window: &mut Window) {
    window.open(&[Path::new(EXAMPLES).join("race.xml")]);
    window.document(|document| {
        for name in ["m1", "m2", "m3", "m4"] {
            let value = document.search(&format!("actuator/drone_{name}/control"))[0];
            document.change(value, "2.943");
        }
        let value = document.search("air/wind")[0];
        document.change(value, "2 1 0");
        document.plot_or_not(document.search("rotor/drone_front_left/speed")[0]);
        document.orbit_mut().zoom(0.9);
    });
    window.key("space");
    window.wait("hovering", |studio| studio.time() > Some(1.0));
    window.key("space");
    window.wait("a pause", |studio| {
        let document = studio.document().unwrap();
        !document.is_running() && studio.time() == Some(document.timeline().end())
    });
    // Two pictures of the same moment, which differ in the middle of the view.
    let [x, y, width, height] = window.update(|studio, _, _| studio.picture_place());
    let middle = |window: &mut Window| {
        for _ in 0..5 {
            window.app.run_until_parked();
            window.app.capture_screenshot(window.handle).unwrap();
            sleep(Duration::from_millis(50));
        }
        let shown = window.app.capture_screenshot(window.handle).unwrap();
        let scale = shown.width() / 1200;
        let pixels = (y..y + height * 3 / 4).flat_map(|row| (x..x + width).map(move |x| [x, row]));
        pixels.map(|[x, y]| shown.get_pixel(x * scale, y * scale).0).collect::<Vec<_>>()
    };
    let is_force = |[red, green, blue, _]: &[u8; 4]| *red > 200 && *green < 110 && *blue < 80;
    assert_eq!(middle(window).iter().filter(|pixel| is_force(pixel)).count(), 0);
    window.key("1");
    assert!(window.document(|document| document.marks.has(Mark::Forces)));
    assert_eq!(window.document(|document| document.legend().len()), 1);
    let count = middle(window).iter().filter(|pixel| is_force(pixel)).count();
    assert!(count > 100, "{count}");
    for key in ["2", "3", "4", "6", "8"] {
        window.key(key);
    }
    middle(window);
    window.show("marks");
    window.key("1");
    assert!(!window.document(|document| document.marks.has(Mark::Forces)));
}

/// The third scenario of the specification, with the keyboard.
fn keys_fly_the_vehicle(window: &mut Window) {
    window.example();
    window.key("t");
    assert_eq!(window.document(|document| document.level()), Some(Level::Velocity));
    window.key("space");
    window.key("w");
    window.wait("climbing", |studio| {
        studio.document_mut().unwrap().number("body/chassis/velocity/z").unwrap() > 0.5
    });
    window.show("flying");
    let keystroke = Keystroke::parse("w").unwrap();
    window.send(PlatformInput::KeyUp(KeyUpEvent { keystroke }));
    window.wait("hovering", |studio| {
        let document = studio.document_mut().unwrap();
        document.number("body/chassis/velocity/z").unwrap().abs() < 0.05
    });
    window.key("g");
    assert_eq!(window.document(|document| document.level()), Some(Level::Attitude));
    window.key("t");
    assert_eq!(window.document(|document| document.level()), None);
}

/// The third scenario of the specification, with a gamepad that a program holds: everything
/// but the driver of a real one.
fn the_sticks_of_a_gamepad_fly_the_vehicle(window: &mut Window) {
    window.example();
    // So high that it does not meet the ground while it is tilted, however slow the machine is.
    window.document(|document| {
        let position = document.search("body/chassis/position")[0];
        document.change(position, "0 0 2000");
    });
    let (gamepads, holder) = Gamepads::held_by_program();
    window.update(|studio, window, cx| {
        studio.use_gamepads(gamepads);
        studio.fly(Level::Rates, window, cx);
    });
    let rate = |studio: &mut Studio, axis: &str| {
        let path = format!("body/chassis/angular_velocity/{axis}");
        studio.document_mut().unwrap().number(&path).unwrap()
    };
    holder.press(PadButton::Run);
    // A little more thrust than it needs, and the right stick to the right: it rolls about x.
    holder.move_sticks([0.0, 0.2], [0.5, 0.0]);
    window.wait("a roll to the right", |studio| rate(studio, "x") > 0.5);
    // The left stick to the left: it turns about z, against the clock.
    holder.move_sticks([-0.8, 0.2], [0.0, 0.0]);
    window.wait("a turn to the left", |studio| {
        rate(studio, "z") > 0.3 && rate(studio, "x").abs() < 0.1
    });
    window.show("gamepad");
    holder.press(PadButton::NextLevel);
    window.wait("the next level", |studio| {
        studio.document().unwrap().level() == Some(Level::Velocity)
    });
    holder.press(PadButton::Run);
    window.wait("a pause", |studio| !studio.document().unwrap().is_running());
}

/// Files that are dropped together: the model and its recording.
fn a_dropped_recording_is_shown(window: &mut Window) {
    let folder = std::env::temp_dir().join(format!("rustaerial-dropped-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let model = Path::new(EXAMPLES).join("quadrotor.xml");
    let path = folder.join("flight.csv");
    let mut session = Session::load(&LoadRequest::file(&model)).unwrap();
    let request = RecordRequest {
        path: path.clone(),
        format: None,
        values: Vec::new(),
        rate: RecordRate::EverySteps(5),
        copies: None,
        overwrite: false,
    };
    session.start_recording(&request).unwrap();
    session.step(200).unwrap();
    session.finish_recording().unwrap();

    let position = point(px(400.0), px(400.0));
    let paths = ExternalPaths([path, model].into_iter().collect());
    window.send(PlatformInput::FileDrop(FileDropEvent::Entered { position, paths }));
    window.send(PlatformInput::FileDrop(FileDropEvent::Submit { position }));
    window.wait("the recording", |studio| {
        studio.document().is_some_and(|document| document.recording_name() == Some("flight.csv"))
            && studio.time() == Some(0.0)
    });
    std::fs::remove_dir_all(&folder).unwrap();
    window.show("recording");
    // It plays to its end, and stops there.
    window.key("space");
    window.wait("the end", |studio| {
        studio.time() == Some(0.4) && !studio.document().unwrap().is_running()
    });
}

/// As `rustaerial-studio MODEL START` does.
fn a_model_opens_in_a_steady_flight(window: &mut Window) {
    let folder = std::env::temp_dir().join(format!("rustaerial-steady-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let model = Path::new(EXAMPLES).join("quadrotor.xml");
    let path = folder.join("cruise.json");
    let session = Session::load(&LoadRequest::file(&model)).unwrap();
    let analysis = Analysis::default();
    let request = TrimRequest::flight([("speed", Wanted::Given(5.0))]);
    let file = FileRequest { path: path.clone(), overwrite: false };
    session.trim(&request, &analysis).unwrap().start.write(&file, &analysis).unwrap();
    window.open(&[model, path]);
    let speed = window.document(|document| document.number("body/chassis/velocity/x"));
    assert_eq!(speed, Some(5.0));
    std::fs::remove_dir_all(folder).unwrap();
}

/// As in docs/viewer.md: somebody edits the model, records it with the command line, and opens the
/// recording in the app that is still open.
fn a_recording_of_an_edited_model_opens_both(window: &mut Window) {
    const MODEL: &str = "<mujoco><worldbody><body name='b' pos='0 0 1'><freejoint/>
        <geom type='box' size='.1 .1 .1'/></body></worldbody></mujoco>";
    let folder = std::env::temp_dir().join(format!("rustaerial-edited-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let [model, path] = ["box.xml", "box.csv"].map(|name| folder.join(name));
    std::fs::write(&model, MODEL).unwrap();
    window.open(std::slice::from_ref(&model));
    std::fs::write(&model, MODEL.replace(".1 .1 .1", ".3 .02 .02")).unwrap();
    let mut session = Session::load(&LoadRequest::file(&model)).unwrap();
    let request = RecordRequest {
        path: path.clone(),
        format: None,
        values: Vec::new(),
        rate: RecordRate::EverySteps(5),
        copies: None,
        overwrite: false,
    };
    session.start_recording(&request).unwrap();
    session.step(20).unwrap();
    session.finish_recording().unwrap();
    for is_first in [true, false] {
        window.update(|studio, window, cx| {
            studio.open_paths(std::slice::from_ref(&path), window, cx);
        });
        window.wait("the recording", |studio| {
            studio.document().unwrap().recording_name() == Some("box.csv")
        });
        let is_told = window.document(|document| {
            assert_eq!(document.problem(), None);
            assert_eq!(document.origin(), Recording::read(&model, &path).unwrap().origin());
            let is_told = document.warnings().iter().any(|text| text.contains("has changed"));
            document.close_recording();
            document.forget_warnings();
            is_told
        });
        // The second time, the model is the right one already.
        assert_eq!(is_told, is_first);
    }
    std::fs::remove_dir_all(&folder).unwrap();
}

/// A Parquet file without its end cannot be read at all.
fn the_end_of_the_app_finishes_the_recording(window: &mut Window) {
    let folder = std::env::temp_dir().join(format!("rustaerial-quit-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let path = folder.join("flight.parquet");
    window.example();
    window.document(|document| document.start_recording(path.clone()));
    window.key("space");
    window.wait("a run", |studio| studio.time() > Some(0.3));
    window.app.update(gpui::App::shutdown);
    let recording = Recording::read(&Path::new(EXAMPLES).join("quadrotor.xml"), &path);
    std::fs::remove_dir_all(&folder).unwrap();
    recording.unwrap();
}

/// From the 3D view through all buttons and lists, and back to it.
fn tab_reaches_everything(window: &mut Window) {
    window.example();
    let focused = |window: &mut Window| window.update(|_, window, cx| window.focused(cx));
    let first = focused(window);
    let mut seen = vec![first.clone()];
    loop {
        window.key("tab");
        let now = focused(window);
        if now == first {
            break;
        }
        assert!(now.is_some() && !seen.contains(&now), "after {}", seen.len());
        seen.push(now);
    }
    // Eight buttons, the choices of speed and of what is shown, the tree, the view, the time
    // bar, the search and the values. "Now" has nothing to do in the present.
    assert!(seen.len() >= 15, "{}", seen.len());
    // And the other way, where nothing is a trap either.
    for expected in seen.iter().skip(1).rev().chain([&first]) {
        window.key("shift-tab");
        assert_eq!(focused(window), *expected);
    }
}

fn values_are_found_and_changed_with_keys(window: &mut Window) {
    window.example();
    window.key(command!("f"));
    window.type_text("chassis/mass");
    window.key("enter");
    window.key("enter");
    window.show("values");
    window.key(command!("a"));
    window.type_text("2.5");
    window.key("enter");
    window.wait("the new mass", |studio| {
        studio.document_mut().unwrap().number("body/chassis/mass") == Some(2.5)
    });
}

/// The complete way in the app: a STEP file is dropped, everything is agreed with, one axis is
/// corrected with the keyboard, and the model is written and opened. The model that was open
/// before waits, and comes back when an import is closed.
fn a_dropped_drawing_becomes_a_model(window: &mut Window) {
    let folder = std::env::temp_dir().join(format!("rustaerial-import-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    window.example();
    let drop = |window: &mut Window| {
        let position = point(px(400.0), px(400.0));
        let drawing = Path::new(EXAMPLES).join("cad/quadcopter.step");
        let paths = ExternalPaths([drawing].into_iter().collect());
        window.send(PlatformInput::FileDrop(FileDropEvent::Entered { position, paths }));
        window.send(PlatformInput::FileDrop(FileDropEvent::Submit { position }));
        window.wait("the parts", |studio| studio.importing().is_some_and(Importing::is_ready));
    };
    let import = |window: &mut Window, change: &dyn Fn(&mut Importing)| {
        window.update(|studio, _, cx| {
            change(studio.importing_mut().unwrap());
            cx.notify();
        });
        window.wait("the draft", |studio| studio.importing().unwrap().is_ready());
    };
    drop(window);
    window.show("import-size");
    window.update(Studio::close_import);
    assert!(window.update(|studio, _, _| studio.importing().is_none()));
    window.wait("the model from before", |studio| studio.time() == Some(0.0));

    drop(window);
    import(window, &|importing| {
        importing.set_folder(folder.clone());
        importing.accept(Page::Parts);
        importing.accept(Page::Things);
        importing.go_to(Page::Parts);
        importing.choose_part(Some(2));
    });
    window.show("import-parts");
    import(window, &|importing| {
        importing.go_to(Page::Things);
        importing.choose_part(None);
        importing.choose_thing(Some(Thing::Rotor(0)));
    });
    // Tab goes to the field of the axis, and the number is typed there.
    let mut tabs = 0;
    loop {
        window.key("tab");
        window.key("x");
        if window.update(|studio, _, _| studio.importing().unwrap().wrong(Key::Axis(1)).is_some()) {
            break;
        }
        window.key("backspace");
        tabs += 1;
        assert!(tabs < 100, "no way to the axis");
    }
    window.key(command!("a"));
    window.type_text("0.75");
    window.wait("the draft", |studio| studio.importing().unwrap().is_ready());
    let axis = window.update(|studio, _, _| studio.importing().unwrap().settings().rotors[0].axis);
    assert_eq!(axis, [0.0, 0.75, 1.0]);
    window.show("import-rotors");
    import(window, &|importing| importing.go_to(Page::Drive));
    window.show("import-drive");
    import(window, &|importing| importing.go_to(Page::Finish));
    window.show("import-model");
    window.update(|studio, _, cx| {
        studio.importing_mut().unwrap().write();
        cx.notify();
    });
    window.wait("the model", |studio| {
        studio.importing().is_none()
            && studio.time().is_some()
            && studio.document().unwrap().title == "quadcopter.xml"
    });
    window.show("imported");
    let model = std::fs::read_to_string(folder.join("quadcopter.xml")).unwrap();
    std::fs::remove_dir_all(&folder).unwrap();
    assert!(model.contains("zaxis=\"0 0.6 0.8\""), "{model}");
}
