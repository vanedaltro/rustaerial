//! The desktop app of rustaerial.

use std::path::PathBuf;
use std::process::ExitCode;

use gpui::{App, AppContext as _, WindowBounds, WindowOptions, px, size};
use gpui_component::Root;
use rustaerial_studio::{OpenRequest, Studio};

const HELP: &str = "\
Shows a model while it is simulated: watch, inspect and fly it. Makes a model of a CAD file.

Usage: rustaerial-studio [MODEL] [RECORDING | START]
       rustaerial-studio CAD-FILE

MODEL is an MJCF or URDF file. RECORDING is a CSV or Parquet file that was recorded with it.
START is a JSON file of `rustaerial trim --output`, with which the model begins.
CAD-FILE is a STEP, glTF, STL or OBJ file, or the settings of an earlier import.
Without a file, the window asks for one. F1 shows all keys.

Examples:
  rustaerial-studio examples/race.xml
  rustaerial-studio examples/cad/quadcopter.step
";

fn main() -> ExitCode {
    let paths: Vec<PathBuf> = std::env::args_os().skip(1).map(PathBuf::from).collect();
    if paths.iter().any(|path| path.as_os_str() == "--help" || path.as_os_str() == "-h") {
        print!("{HELP}");
        return ExitCode::SUCCESS;
    }
    let wrong = |problem: &str| {
        eprint!("error: {problem}\n\n{HELP}");
        ExitCode::from(2)
    };
    if let Some(option) = paths.iter().find(|path| path.to_string_lossy().starts_with('-')) {
        return wrong(&format!("there is no option '{}'", option.display()));
    }
    let request = match OpenRequest::from_paths(&paths) {
        _ if paths.is_empty() => None,
        Ok(request) => Some(request),
        Err(problem) => return wrong(&problem),
    };
    if !has_display() {
        eprintln!(
            "error: there is no display. `rustaerial render` draws a model into a file without one"
        );
        return ExitCode::FAILURE;
    }
    explain_panics();
    let app = gpui_platform::application().with_assets(gpui_kit_assets::Assets);
    app.run(move |cx| open(request, cx));
    ExitCode::SUCCESS
}

/// Where GPUI finds no display or no graphics card, it panics on some systems. Until the
/// window is there, that is told like every other error.
fn explain_panics() {
    std::panic::set_hook(Box::new(|panic| {
        let words = panic.payload_as_str().unwrap_or("something unexpected happened");
        fail(words)
    }));
}

/// Ends the app, because GPUI has no way to end with an exit code.
fn fail(problem: &str) -> ! {
    eprintln!(
        "error: the window cannot be opened: {problem}\n\
         It needs a display, and a graphics card or a driver that draws with the processor. \
         `rustaerial render` draws without a display"
    );
    std::process::exit(1)
}

/// On Linux, GPUI would go on without a window. Other systems always have a display.
fn has_display() -> bool {
    let is_set = |name| std::env::var_os(name).is_some_and(|value| !value.is_empty());
    !cfg!(any(target_os = "linux", target_os = "freebsd"))
        || is_set("WAYLAND_DISPLAY")
        || is_set("WAYLAND_SOCKET")
        || is_set("DISPLAY")
}

fn open(request: Option<OpenRequest>, cx: &mut App) {
    rustaerial_studio::window::init(cx);
    let options = WindowOptions {
        window_bounds: Some(WindowBounds::centered(None, size(px(1440.0), px(900.0)), cx)),
        window_min_size: Some(size(px(900.0), px(560.0))),
        ..WindowOptions::default()
    };
    let window = cx.open_window(options, move |window, cx| {
        window.set_window_title("rustaerial");
        let studio = cx.new(|cx| {
            let mut studio = Studio::new(window, cx);
            if let Some(request) = request {
                studio.open(request, window, cx);
            }
            studio
        });
        cx.new(|cx| Root::new(studio, window, cx))
    });
    cx.spawn(async move |_| match window.await {
        Ok(_) => drop(std::panic::take_hook()),
        Err(error) => fail(&format!("{error:#}")),
    })
    .detach();
    // macOS keeps programs without a window otherwise.
    cx.on_window_closed(|cx, _| cx.quit()).detach();
    cx.activate(true);
}
