//! The whole screen, with the keys as a person uses them.

use std::path::{Path, PathBuf};
use std::time::Instant;

use rustaerial_live::Recording;
use rustaerial_session::{LoadRequest, RecordRate, RecordRequest, Session};

use super::*;
use crate::scene;
use crate::shell::COMMON;
use crate::testing::{LARGE, compare, lines, theme};

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

/// An example, after this many steps.
fn flight(name: &str, steps: u32) -> Flight {
    let mut flight = Flight::new(Document::open(&example(name), || {}).unwrap());
    flight.document.steps(steps);
    wait(&mut flight, |flight| steps_of(flight) == u64::from(steps));
    flight
}

fn of_text(model: &str) -> Flight {
    let session = Session::load(&LoadRequest::text(model)).unwrap();
    Flight::new(Document::new(session, "a model".into(), || {}).unwrap())
}

fn steps_of(flight: &Flight) -> u64 {
    flight.document.timeline().shown().steps()
}

fn wait(flight: &mut Flight, is_so: impl Fn(&Flight) -> bool) {
    let started = Instant::now();
    while !is_so(flight) {
        assert!(started.elapsed() < Duration::from_secs(20), "{:?}", flight.document.problem());
        std::thread::sleep(Duration::from_millis(2));
        flight.update(Duration::from_millis(2));
    }
}

/// Types a text, and Enter.
fn enter(flight: &mut Flight, text: &str) {
    for letter in text.chars() {
        assert!(flight.press(Key::Char(letter)));
    }
    flight.press(Key::Enter);
    flight.update(Duration::ZERO);
}

fn shown(flight: &mut Flight, size: Size) -> String {
    flight.update(Duration::ZERO);
    lines(flight.node(size, &theme()), size).join("\n")
}

/// Goes to a value in the list by searching its path.
fn choose(flight: &mut Flight, path: &str) {
    flight.press(Key::Char('/'));
    flight.press(Key::Ctrl('u'));
    enter(flight, path);
    let chosen = flight.values.chosen(&flight.document).unwrap();
    assert_eq!(flight.document.info(chosen).unwrap().path, path);
}

#[track_caller]
fn stored(flight: &mut Flight, name: &str, size: Size) {
    flight.update(Duration::ZERO);
    compare(name, flight.node(size, &theme()), size);
}

#[test]
fn screens_are_as_stored() {
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Char('s'));
    enter(&mut flight, "actuator/*/control=3.1");
    wait(&mut flight, |flight| flight.document.done().is_some());
    flight.press(Key::Char('>'));
    wait(&mut flight, |flight| steps_of(flight) == 100);
    flight.press(Key::Escape);
    stored(&mut flight, "flight-small", SMALLEST);
    // The details have all digits, and the last ones can be others on another processor. At
    // the start they are what the file says.
    flight.press(Key::Home);
    flight.press(Key::Tab);
    for _ in 0..3 {
        flight.press(Key::Down);
    }
    stored(&mut flight, "flight-parts", SMALLEST);
    flight.press(Key::Tab);
    flight.press(Key::Char('p'));
    flight.press(Key::Down);
    stored(&mut flight, "flight-values", SMALLEST);
    flight.press(Key::End);
    flight.press(Key::Tab);
    stored(&mut flight, "flight-sensors", SMALLEST);
    flight.press(Key::Char('w'));
    stored(&mut flight, "flight-typing", SMALLEST);
    for key in [Key::Escape, Key::Escape, Key::BackTab] {
        flight.press(key);
    }
    for _ in 0..10 {
        flight.press(Key::Char(','));
    }
    stored(&mut flight, "flight-large", LARGE);
}

/// What the control system of an aircraft shall do is a value as any other.
#[test]
fn an_aircraft_gets_commands() {
    let mut flight = flight("aircraft/courier/courier.xml", 0);
    flight.press(Key::Char('s'));
    enter(&mut flight, "hold/roll-rad=0.3");
    wait(&mut flight, |flight| flight.document.done().is_some());
    flight.press(Key::Char('>'));
    wait(&mut flight, |flight| steps_of(flight) == 100);
    let angle = flight.document.number("fcs/left-aileron-pos-rad").unwrap();
    assert!(angle.abs() > 0.01, "{angle}");
}

/// As it opens, and with the autopilot.
#[test]
fn screens_of_a_beginner_are_as_stored() {
    let mut flight = flight("quadrotor.xml", 0);
    stored(&mut flight, "flight-start", SMALLEST);
    for key in "F88u99".chars() {
        flight.press(Key::Char(key));
    }
    go_on(&mut flight, 500);
    stored(&mut flight, "flight-autopilot", SMALLEST);
}

/// The scenario of the specification.
#[test]
fn a_small_terminal_shows_what_matters_most() {
    let mut flight = flight("quadrotor.xml", 100);
    let text = shown(&mut flight, SMALLEST);
    for needed in ["Height", "Roll", "Pitch", "Heading", "front_right", "% left", "position/z"] {
        assert!(text.contains(needed), "{needed} in\n{text}");
    }
}

#[test]
fn keys_run_pause_step_and_reset() {
    let mut flight = flight("quadrotor.xml", 0);
    assert!(flight.press(Key::Char('.')));
    wait(&mut flight, |flight| steps_of(flight) == 1);
    assert!(!flight.is_moving());
    flight.press(Key::Char('>'));
    wait(&mut flight, |flight| steps_of(flight) == 101);
    flight.press(Key::Char(' '));
    assert!(flight.is_moving());
    wait(&mut flight, |flight| steps_of(flight) > 120);
    flight.press(Key::Char(' '));
    flight.press(Key::Char('r'));
    wait(&mut flight, |flight| steps_of(flight) == 0 && !flight.is_moving());
    assert!(!flight.press(Key::Char('q')));
    let screen: Box<dyn Screen> = Box::new(flight);
    assert_eq!(screen.close(), Ok(()));
}

#[test]
fn the_speed_has_steps_and_limits() {
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Char('+'));
    assert_eq!(flight.document.speed(), 2.0);
    for _ in 0..20 {
        flight.press(Key::Char('='));
    }
    assert_eq!(flight.document.speed(), 16.0);
    for _ in 0..20 {
        flight.press(Key::Char('-'));
    }
    assert!(shown(&mut flight, SMALLEST).contains("0.00 s  x0.1"));
}

/// The second scenario of the specification. Whatever is done with keys gives the same as
/// the operations of the session, to the last bit, and somebody who looks around meanwhile
/// changes nothing.
#[test]
fn a_run_with_keys_is_the_same_as_without() {
    let mut flight = flight("quadrotor.xml", 0);
    let mut session = Session::load(&LoadRequest::file(example("quadrotor.xml"))).unwrap();
    let change = |session: &mut Session, text: &str| {
        session.change(&[Change::from_text(text).unwrap()]).unwrap();
    };

    flight.press(Key::Char('s'));
    enter(&mut flight, "actuator/*/control=3.1");
    change(&mut session, "actuator/*/control=3.1");
    choose(&mut flight, "body/chassis/mass");
    flight.press(Key::Enter);
    flight.press(Key::Ctrl('u'));
    enter(&mut flight, "1.25");
    change(&mut session, "body/chassis/mass=1.25");

    // Now it runs by itself, while somebody looks around.
    for key in "++++ ".chars() {
        flight.press(Key::Char(key));
    }
    let mut sizes = [SMALLEST, LARGE].into_iter().cycle();
    let mut keys = [Key::Left, Key::Tab, Key::Char('p'), Key::Down, Key::End].iter().cycle();
    while flight.document.timeline().end() < 1.0 {
        flight.press(*keys.next().unwrap());
        shown(&mut flight, sizes.next().unwrap());
    }
    flight.press(Key::Char(' '));
    flight.press(Key::Char('w'));
    flight.press(Key::Ctrl('u'));
    enter(&mut flight, "5 0 0");
    wait(&mut flight, |flight| flight.document.done().is_some());
    let steps = steps_of(&flight);
    assert!(steps > 400);
    session.step(steps).unwrap();
    change(&mut session, "air/wind=5 0 0");
    assert!(shown(&mut flight, SMALLEST).contains("Set air/wind to 5 0 0"));

    for _ in 0..3 {
        flight.press(Key::Char('>'));
    }
    wait(&mut flight, |flight| steps_of(flight) == steps + 300);
    // And on by itself.
    flight.press(Key::Char(' '));
    wait(&mut flight, |flight| steps_of(flight) > steps + 400);
    flight.press(Key::Char(' '));
    wait(&mut flight, |flight| !flight.document.is_running());
    session.step(steps_of(&flight) - steps).unwrap();
    assert!(session.read("body/chassis/position/x", 0).unwrap().numbers().unwrap()[0] > 0.001);

    let mut count = 0;
    for reading in session.read_all("*", 0).unwrap() {
        let path = &reading.info.path;
        let value = flight.document.find(path).unwrap();
        let there = flight.document.exact_text(value).unwrap();
        // Numbers are written so that no other one has the same text.
        let here = match &reading.data {
            Data::Number(_) | Data::Integer(_) | Data::Vector(_) => {
                let numbers = reading.data.numbers().unwrap();
                numbers.iter().map(f64::to_string).collect::<Vec<_>>().join(" ")
            }
            _ => continue,
        };
        assert_eq!(there, here, "{path}");
        count += 1;
    }
    assert!(count > 100);
}

#[test]
fn mistakes_are_said_as_on_the_command_line_and_change_nothing() {
    let mut flight = flight("quadrotor.xml", 1);
    let mut session = Session::load(&LoadRequest::file(example("quadrotor.xml"))).unwrap();
    session.step(1).unwrap();
    for text in [
        "air/wind=5",
        "air/wnd=1 2 3",
        "body/chassis/mass=-1",
        "nothing",
        "simulation/timestep=0.1",
        "body/chassis/mass=1 kg",
    ] {
        let change = Change::from_text(text).and_then(|change| session.change(&[change]));
        let wanted = change.unwrap_err().to_string();
        flight.press(Key::Char('s'));
        enter(&mut flight, text);
        wait(&mut flight, |flight| flight.document.problem().is_some());
        assert_eq!(flight.document.problem(), Some(&*wanted));
        let words = |text: &str| text.split_whitespace().collect::<Vec<_>>().join(" ");
        let start = wanted.split_whitespace().take(5).collect::<Vec<_>>().join(" ");
        assert!(words(&shown(&mut flight, SMALLEST)).contains(&start));
        flight.press(Key::Escape);
        wait(&mut flight, |flight| flight.document.problem().is_none());
    }
    choose(&mut flight, "simulation/steps");
    flight.press(Key::Enter);
    assert!(flight.prompt.is_none());
    assert!(shown(&mut flight, SMALLEST).contains("follows from other values"));
    choose(&mut flight, "simulation/timestep");
    flight.press(Key::Enter);
    assert!(shown(&mut flight, SMALLEST).contains("only be changed before the first step"));
    // Nothing typed is nothing wanted.
    flight.press(Key::Escape);
    flight.press(Key::Char('s'));
    enter(&mut flight, " ");
    assert_eq!(flight.document.problem(), None);
}

#[test]
fn a_failure_is_shown_and_told_at_the_end() {
    let model = r#"<mujoco><option timestep="0.1" gravity="0 0 -1.7e308"/><worldbody><body><freejoint/>
        <geom size="1" mass="1"/></body></worldbody></mujoco>"#;
    let mut flight = of_text(model);
    flight.press(Key::Char(' '));
    wait(&mut flight, |flight| flight.document.failure().is_some());
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("a model  failed"), "{text}");
    assert!(text.contains("The simulation failed after"), "{text}");
    // The message can be hidden, but it is still told at the end.
    flight.press(Key::Escape);
    flight.update(Duration::ZERO);
    std::thread::sleep(Duration::from_millis(100));
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("failed") && !text.contains("The simulation"), "{text}");
    let screen: Box<dyn Screen> = Box::new(flight);
    let Err(TuiError::Simulation(text)) = screen.close() else { panic!() };
    assert!(text.contains("The simulation failed after"), "{text}");
}

#[test]
fn earlier_moments_are_shown_everywhere() {
    let mut flight = flight("quadrotor.xml", 500);
    assert!(shown(&mut flight, LARGE).contains("chassis"));
    flight.press(Key::Home);
    let text = shown(&mut flight, LARGE);
    assert!(text.contains("0.00 of 1.00 s") && text.contains("Height           1.00 m"));
    assert!(text.contains("Nothing touches"), "{text}");
    flight.press(Key::Right);
    assert!((flight.document.timeline().shown().time() - 0.2).abs() < 1e-9);
    flight.press(Key::Char(','));
    assert!((flight.document.timeline().shown().time() - 0.19).abs() < 1e-9);
    flight.press(Key::Char('.'));
    flight.press(Key::Char('.'));
    assert!((flight.document.timeline().shown().time() - 0.21).abs() < 1e-9);
    flight.press(Key::End);
    let text = shown(&mut flight, LARGE);
    assert!(text.contains(" 1.00 s  x1") && text.contains("world - chassis"), "{text}");
    assert_eq!(steps_of(&flight), 500);
}

#[test]
fn a_recording_is_played_and_cannot_be_changed() {
    let folder = std::env::temp_dir().join(format!("rustaerial-tui-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let path = folder.join("flight.csv");
    let mut session = Session::load(&LoadRequest::file(example("quadrotor.xml"))).unwrap();
    let request = RecordRequest {
        path: path.clone(),
        format: None,
        values: Vec::new(),
        rate: RecordRate::EverySteps(5),
        copies: None,
        overwrite: true,
    };
    session.start_recording(&request).unwrap();
    session.step(200).unwrap();
    session.finish_recording().unwrap();
    let recording = Recording::read(&example("quadrotor.xml"), &path).unwrap();
    std::fs::remove_dir_all(&folder).unwrap();

    let mut flight = flight("quadrotor.xml", 0);
    flight.document.show_recording(recording);
    let text = shown(&mut flight, LARGE);
    assert!(text.contains("flight.csv of quadrotor.xml  paused"), "{text}");
    assert!(text.contains("0.00 of 0.40 s") && text.contains("A recording has none"), "{text}");
    flight.press(Key::Char(' '));
    assert!(flight.is_moving());
    flight.update(Duration::from_millis(100));
    assert!((flight.document.timeline().shown().time() - 0.1).abs() < 1e-9);
    flight.press(Key::End);
    let Data::Number(height) = session.read("body/chassis/position/z", 0).unwrap() else {
        panic!()
    };
    assert_eq!(flight.document.number("body/chassis/position/z"), Some(height));
    for key in ['w', 's', 'F', '8', '5'] {
        flight.press(Key::Char(key));
        assert!(flight.prompt.is_none());
        assert_eq!(flight.document.problem(), Some("Nothing in a recording can be changed."));
        flight.press(Key::Escape);
    }
    // Only what is in it is in the list.
    choose(&mut flight, "body/chassis/position");
    flight.press(Key::Char('/'));
    flight.press(Key::Ctrl('u'));
    enter(&mut flight, "chassis/mass");
    assert!(shown(&mut flight, SMALLEST).contains("None has all these words"));
}

#[test]
fn parts_open_close_and_are_found() {
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Tab);
    for _ in 0..3 {
        flight.press(Key::Down);
    }
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("- chassis") && text.contains("of chassis"), "{text}");
    flight.press(Key::Enter);
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("+ chassis") && !text.contains("actuator"), "{text}");
    // Found although it is hidden.
    flight.press(Key::Char('/'));
    enter(&mut flight, "ROTOR rear");
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("Parts: ROTOR rear") && text.contains("of rear_left"), "{text}");
    flight.press(Key::Down);
    assert!(shown(&mut flight, SMALLEST).contains("of rear_right"));
    flight.press(Key::Escape);
    assert!(shown(&mut flight, SMALLEST).contains("of rear_right"));
    flight.press(Key::Escape);
    assert!(shown(&mut flight, SMALLEST).contains("Values (307)"));
    // Chosen elsewhere, for example in the view, although it is hidden.
    flight.press(Key::Char('g'));
    let part = flight.document.parts().iter().position(|part| part.name == "gyro");
    flight.document.choose(part);
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("  gyro  ") && text.contains("of gyro"), "{text}");
}

#[test]
fn values_are_plotted_and_taken_away() {
    let mut flight = flight("quadrotor.xml", 300);
    flight.press(Key::Char('p'));
    assert!(flight.document.problem().is_some());
    choose(&mut flight, "body/chassis/velocity");
    flight.press(Key::Char('p'));
    flight.press(Key::Escape);
    flight.press(Key::BackTab);
    flight.press(Key::BackTab);
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("Plot 2 of 2") && text.contains("velocity/y"), "{text}");
    flight.press(Key::Up);
    flight.press(Key::Char('t'));
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("Plot 1 of 2, last 30 s") && text.contains("position/z"), "{text}");
    choose(&mut flight, "body/chassis/velocity");
    flight.press(Key::Char('p'));
    assert_eq!(flight.document.plots.list.len(), 1);
    choose(&mut flight, "rotor/front_left/spin");
    flight.press(Key::Char('p'));
    assert!(flight.document.problem().unwrap().contains("no curve"));
}

#[test]
fn the_mouse_does_what_keys_do() {
    let mut flight = flight("quadrotor.xml", 500);
    shown(&mut flight, LARGE);
    let place = |flight: &Flight, wanted: Place| {
        let found = flight.places.iter().find(|(place, _)| *place == wanted).unwrap().1;
        [u16::try_from(found.x).unwrap(), u16::try_from(found.y).unwrap()]
    };
    let click = |flight: &mut Flight, [x, y]: [u16; 2]| {
        flight.point([x, y], PointerKind::Down(PointerButton::Left));
        shown(flight, LARGE)
    };
    let [x, y] = place(&flight, Place::Parts);
    assert!(click(&mut flight, [x + 5, y + 3]).contains("of chassis"));
    assert!(click(&mut flight, [x + 5, y + 3]).contains("+ chassis"));
    let [x, y] = place(&flight, Place::Values);
    click(&mut flight, [x + 5, y + 3]);
    assert!(flight.prompt.is_none() && flight.page == Page::Values);
    let chosen = flight.values.chosen(&flight.document);
    flight.point([x, y], PointerKind::Wheel { x: 0, y: 1 });
    assert_ne!(flight.values.chosen(&flight.document), chosen);
    flight.point([x, y], PointerKind::Wheel { x: 0, y: -1 });
    click(&mut flight, [x + 5, y + 3]);
    assert!(flight.prompt.is_some());
    flight.press(Key::Escape);
    // A click into a curve goes to that moment.
    let [x, y] = place(&flight, Place::Plots);
    click(&mut flight, [x + 7, y + 5]);
    assert!(flight.document.timeline().shown().time() < 0.5);
    click(&mut flight, [0, 0]);
    assert!(flight.document.is_running());
    // Between and outside of all panels.
    for at in [[30, 5], [500, 500], [0, 47], [159, 47], [159, 20]] {
        click(&mut flight, at);
    }
}

/// Names come from files. Some of these letters are two columns wide, and some none.
#[test]
fn long_and_wide_names_do_not_break_the_picture() {
    let long = "無人機のプロペラ".repeat(100);
    let model = format!(
        "<mujoco><worldbody><body name='{long}' pos='0 0 1'><freejoint name='e\u{301}\u{202e}'/>
         <geom size='.1'/><body name='👩‍🚀 one'><geom size='.1'/><joint name='{}'/>
         </body></body></worldbody></mujoco>",
        "long_".repeat(100),
    );
    let mut flight = of_text(&model);
    for _ in 0..4 {
        for key in [Key::Down, Key::Down, Key::Char('p')] {
            flight.press(key);
            for size in [SMALLEST, Size::new(81, 25), LARGE] {
                let text = shown(&mut flight, size);
                assert!(text.contains("無人機"), "{text}");
                // The panels beside it are where they were.
                let line = text.lines().nth(1).unwrap();
                assert!(line.starts_with("── Flight ───") && line.contains(" ── "), "{line}");
            }
        }
        flight.press(Key::Tab);
    }
    flight.press(Key::Char('s'));
    enter(&mut flight, &format!("body/{long}/mass=2"));
    wait(&mut flight, |flight| flight.document.done().is_some());
    shown(&mut flight, SMALLEST);
}

/// Each picture has a thirtieth of a second.
#[test]
fn a_model_with_many_bodies_is_still_quick() {
    use std::fmt::Write;
    let mut bodies = String::new();
    for number in 0..3000 {
        write!(
            bodies,
            "<body name='b{number}' pos='{number} 0 1'><freejoint/>
             <geom size='.1' contype='0' conaffinity='0'/></body>"
        )
        .unwrap();
    }
    let mut flight = of_text(&format!("<mujoco><worldbody>{bodies}</worldbody></mujoco>"));
    flight.press(Key::Tab);
    shown(&mut flight, LARGE);
    let started = Instant::now();
    for _ in 0..20 {
        flight.press(Key::Down);
        shown(&mut flight, LARGE);
    }
    let each = started.elapsed() / 20;
    flight.press(Key::Char('/'));
    enter(&mut flight, "b2999");
    assert!(shown(&mut flight, LARGE).contains("of b2999"));
    // Room for a busy machine and a build without optimization.
    assert!(each < Duration::from_millis(300), "{each:?}");
}

/// A chain of bodies as deep as this would end a program that goes down by recursion.
#[test]
fn a_deep_tree_is_shown() {
    let count = 400;
    let model = format!(
        "<mujoco><worldbody>{}{}</worldbody></mujoco>",
        "<body><geom size='.1'/>".repeat(count),
        "</body>".repeat(count)
    );
    let mut flight = of_text(&model);
    flight.press(Key::Tab);
    flight.press(Key::Char('/'));
    enter(&mut flight, "@400");
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains("@400") && text.contains("of @400"), "{text}");
    flight.press(Key::Char('g'));
    flight.press(Key::Char('G'));
    shown(&mut flight, SMALLEST);
    assert!(text.contains("@400"), "{text}");
}

#[test]
fn a_model_without_anything_is_shown_too() {
    let mut flight = of_text("<mujoco><worldbody/></mujoco>");
    for size in [SMALLEST, LARGE] {
        let text = shown(&mut flight, size);
        assert!(text.contains("Nothing here moves freely"), "{text}");
        assert!(text.contains("There are none") && text.contains("Choose a value"), "{text}");
    }
    for key in [Key::Tab, Key::Enter, Key::Down, Key::Enter, Key::Tab, Key::Char('p')] {
        flight.press(key);
        shown(&mut flight, SMALLEST);
    }
}

/// Whoever leans on the keyboard changes sizes, places and texts, but nothing breaks.
#[test]
fn no_order_of_keys_breaks_it() {
    let mut keys: Vec<Key> = TABLES
        .iter()
        .flat_map(|(_, table)| *table)
        .flat_map(|binding| binding.keys)
        .copied()
        .collect();
    keys.extend(TYPING.iter().flat_map(|binding| binding.keys));
    keys.extend("a1/*=機".chars().map(Key::Char));
    let mut flight = flight("race_drone.xml", 0);
    let mut random = 1_u32;
    let mut next = |count: usize| {
        random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        usize::try_from(random >> 8).unwrap() % count
    };
    for _ in 0..1500 {
        flight.press(keys[next(keys.len())]);
        let size = Size::new(
            80 + u16::try_from(next(120)).unwrap(),
            24 + u16::try_from(next(40)).unwrap(),
        );
        shown(&mut flight, size);
        let at = [0, 1].map(|_| u16::try_from(next(200)).unwrap());
        flight.point(at, PointerKind::Down(PointerButton::Left));
    }
}

#[test]
fn numbers_can_be_read_while_they_change() {
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Char(' '));
    // Without the view, which moves with every picture.
    flight.press(Key::Tab);
    let look = |flight: &mut Flight, elapsed: u64| {
        std::thread::sleep(Duration::from_millis(30));
        flight.update(Duration::from_millis(elapsed));
        lines(flight.node(SMALLEST, &theme()), SMALLEST).join("\n")
    };
    let first = look(&mut flight, 0);
    assert_eq!(look(&mut flight, 50), first);
    let second = look(&mut flight, 50);
    assert_ne!(second, first);
    // A key shows the present at once.
    flight.press(Key::Down);
    let third = look(&mut flight, 0);
    assert_ne!(third, second);
    assert_eq!(look(&mut flight, 0), third);
}

#[test]
fn no_key_means_two_things() {
    let mut keys: Vec<Key> = COMMON.iter().flat_map(|binding| binding.keys).copied().collect();
    let own = TABLES.iter().flat_map(|(_, table)| *table);
    keys.extend(own.flat_map(|binding| binding.keys));
    keys.extend(scene::keys::KEYS.iter().flat_map(|binding| binding.keys));
    for (index, key) in keys.iter().enumerate() {
        assert!(!keys[..index].contains(key), "{key} is used twice");
    }
}

#[test]
fn the_help_has_every_key_and_fits() {
    let flight = flight("quadrotor.xml", 0);
    let help = flight.help();
    let all: Vec<&(String, &str)> = help.iter().flat_map(|section| &section.lines).collect();
    let count = TABLES.iter().map(|(_, table)| table.len()).sum::<usize>()
        + TYPING.len()
        // The mouse.
        + 4
        + scene::keys::KEYS.len();
    assert_eq!(all.len(), count);
    let indent = all.iter().map(|(keys, _)| keys.len()).max().unwrap() + 4;
    for (keys, does) in all {
        assert!(indent + does.len() <= 80, "{keys}: {does}");
    }
}

#[test]
fn the_last_line_has_room_for_its_keys() {
    for page in [Page::View, Page::Parts, Page::Values, Page::Sensors] {
        let theme = theme();
        let size = Size::new(80, 1);
        for (is_flying, are_motors_off) in [(false, false), (false, true), (true, false)] {
            let mut paper = Paper::new(size, &theme);
            message::foot(page, is_flying, are_motors_off, &mut paper);
            let text = lines(paper.node(0), size).remove(0);
            assert!(text.contains("q quit") && !text.contains('\u{2026}'), "{text}");
        }
    }
}

const EXAMPLES: [&str; 4] = ["quadrotor.xml", "race.xml", "race_drone.xml", "hexarotor.xml"];

/// The number behind a name in the panel of the flight.
fn panel(flight: &mut Flight, name: &str) -> f64 {
    let text = shown(flight, SMALLEST);
    let line = text.lines().find(|line| line.starts_with(&format!(" {name}"))).unwrap();
    line[name.len() + 1..].split_whitespace().next().unwrap().parse().unwrap()
}

/// Makes so many steps, by hundreds.
fn go_on(flight: &mut Flight, steps: u64) {
    let end = steps_of(flight) + steps;
    for _ in 0..steps / 100 {
        flight.press(Key::Char('>'));
    }
    wait(flight, |flight| steps_of(flight) == end);
}

/// The first thing that a new user wants: it does not only fall.
#[test]
fn one_key_hovers_from_the_start_and_from_the_ground() {
    for name in EXAMPLES {
        for fallen in [0, 1500] {
            let mut flight = flight(name, fallen);
            let start = panel(&mut flight, "Height");
            flight.press(Key::Char('F'));
            // From the ground it climbs a metre.
            go_on(&mut flight, 3000);
            let height = panel(&mut flight, "Height");
            let wanted = if fallen == 0 { start } else { start + 1.0 };
            assert!((height - wanted).abs() < 0.25, "{name} after {fallen}: {height}");
            for _ in 0..5 {
                go_on(&mut flight, 500);
                let now = panel(&mut flight, "Height");
                assert!((now - height).abs() < 0.05, "{name} after {fallen}: {height} to {now}");
            }
            assert!(shown(&mut flight, SMALLEST).contains("Autopilot hovers"), "{name}");
        }
    }
}

#[test]
fn keys_change_the_speed_by_steps() {
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Char('8'));
    assert!(flight.document.problem().unwrap().contains("F makes it hover"));
    flight.press(Key::Char('F'));
    let speed = |flight: &mut Flight| {
        ["velocity/x", "velocity/y", "velocity/z", "angular_velocity/z"]
            .map(|name| flight.document.number(&format!("body/chassis/{name}")).unwrap())
    };
    let half_turn = std::f64::consts::FRAC_PI_6;
    // First up, away from the ground.
    for (keys, words, wanted) in [
        ("uu", "up 1.0 m/s", [0.0, 0.0, 1.0, 0.0]),
        ("ddd", "down 0.5 m/s", [0.0, 0.0, -0.5, 0.0]),
        ("588", "ahead 1.0 m/s", [1.0, 0.0, 0.0, 0.0]),
        ("222", "back 0.5 m/s", [-0.5, 0.0, 0.0, 0.0]),
        ("54", "left 0.5 m/s", [0.0, 0.5, 0.0, 0.0]),
        ("66", "right 0.5 m/s", [0.0, -0.5, 0.0, 0.0]),
        ("57", "turn L 30 deg/s", [0.0, 0.0, 0.0, half_turn]),
        ("99", "turn R 30 deg/s", [0.0, 0.0, 0.0, -half_turn]),
        ("5", "Autopilot hovers", [0.0; 4]),
    ] {
        for key in keys.chars() {
            flight.press(Key::Char(key));
        }
        let text = shown(&mut flight, SMALLEST);
        assert!(text.contains(words), "{keys}: {text}");
        go_on(&mut flight, 1500);
        let is = speed(&mut flight);
        let is_right = is.iter().zip(wanted).all(|(is, wanted)| (is - wanted).abs() < 0.05);
        assert!(is_right, "{keys}: {is:?}");
    }
    // They end where the autopilot can still follow, and all fits in the panel.
    for key in "2222222266666666dddddddd99999999".chars() {
        flight.press(Key::Char(key));
    }
    let text = shown(&mut flight, SMALLEST);
    assert!(text.contains(" back 3.0 m/s  right 3.0 m/s"), "{text}");
    assert!(text.contains(" down 2.0 m/s  turn R 90 deg/s"), "{text}");
}

#[test]
fn it_lets_go_and_a_reset_does_not() {
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Char('F'));
    flight.press(Key::Char('u'));
    go_on(&mut flight, 100);
    flight.press(Key::Char('r'));
    wait(&mut flight, |flight| steps_of(flight) == 0);
    assert!(shown(&mut flight, SMALLEST).contains("up 0.5 m/s"));
    go_on(&mut flight, 100);
    flight.press(Key::Char('F'));
    wait(&mut flight, |flight| flight.document.flying().is_none());
    let text = shown(&mut flight, SMALLEST);
    // The motors go on as they were.
    assert!(!text.contains("Autopilot") && !text.contains("motors are off"), "{text}");
    // Pressed twice at once it is as before.
    flight.press(Key::Char('F'));
    flight.press(Key::Char('F'));
    go_on(&mut flight, 100);
    assert!(flight.document.flying().is_none());
}

#[test]
fn motors_that_are_off_are_told() {
    const HINT: &str = "motors are off: F hovers";
    for name in EXAMPLES {
        let mut flight = flight(name, 0);
        let text = shown(&mut flight, SMALLEST);
        assert!(text.contains(&format!("{name}  paused, {HINT}")), "{text}");
        assert!(text.contains("F hover "), "{text}");
        // While it falls, too.
        flight.press(Key::Char(' '));
        wait(&mut flight, |flight| steps_of(flight) > 0);
        assert!(shown(&mut flight, SMALLEST).contains(&format!("running, {HINT}")));
        flight.press(Key::Char('F'));
        wait(&mut flight, |flight| flight.document.flying().is_some());
        assert!(!shown(&mut flight, SMALLEST).contains("motors are off"));
    }
    // Somebody who gives control values knows how to fly.
    let mut flight = flight("quadrotor.xml", 0);
    flight.press(Key::Char('s'));
    enter(&mut flight, "actuator/m1/control=1");
    wait(&mut flight, |flight| flight.document.done().is_some());
    assert!(!shown(&mut flight, SMALLEST).contains("motors are off"));
    // What has no motors gets no advice, but an answer.
    let mut ball = of_text(
        "<mujoco><worldbody><body name='b'><freejoint/><geom size='.1'/></body></worldbody></mujoco>",
    );
    assert!(!shown(&mut ball, SMALLEST).contains("motors are off"));
    ball.press(Key::Char('F'));
    wait(&mut ball, |ball| ball.document.problem().is_some());
    let text = shown(&mut ball, SMALLEST);
    assert!(text.contains("it cannot be flown") && !text.contains("Autopilot"), "{text}");
}
