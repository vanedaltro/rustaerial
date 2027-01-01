//! `rustaerial tui` in a terminal.

mod common;
#[path = "../../rustaerial-tui/src/testing/pty.rs"]
#[allow(dead_code, reason = "each test program uses only some of it")]
mod pty;

use std::path::Path;
use std::thread::sleep;
use std::time::Duration;

use common::{EXAMPLE, folder, run};
use portable_pty::CommandBuilder;
use pty::Pty;

/// Everything goes to infinity after some steps.
const FAILING: &str = r#"<mujoco><option timestep="0.1" gravity="0 0 -1.7e308"/><worldbody>
    <body name="stone"><freejoint/><geom size="1" mass="1"/></body></worldbody></mujoco>"#;

fn command(folder: &Path, arguments: &[&str]) -> CommandBuilder {
    let mut command = CommandBuilder::new(env!("CARGO_BIN_EXE_rustaerial"));
    command.arg("tui");
    command.args(arguments);
    command.cwd(folder);
    command
}

/// The example, as soon as it can be seen.
fn example(folder: &Path) -> Pty {
    let pty = Pty::start(command(folder, &[EXAMPLE]), [80, 24]);
    pty.wait_for("paused");
    pty
}

#[test]
fn a_model_runs_pauses_and_ends() {
    let folder = folder();
    let mut pty = example(folder.path());
    let first = pty.text();
    assert!(
        first.contains("quadrotor.xml") && first.contains("Height           1.00 m"),
        "{first}"
    );
    assert!(!pty.is_restored());
    pty.send(" ");
    pty.wait_for("running");
    // Without thrust it falls, and lands on a box that is 2 cm high.
    pty.wait_for("Height           0.02 m");
    pty.send(" ");
    pty.wait_for("paused");
    // The word is there at once, and the last moments of the run may come after it.
    let later = |pty: &Pty| {
        sleep(Duration::from_millis(300));
        pty.text()
    };
    pty.wait("end of the run", |pty| pty.text() == later(pty));
    let paused = pty.text();
    assert_eq!(later(&pty), paused);
    pty.send("r");
    pty.wait_for("Height           1.00 m");
    pty.send("?");
    pty.wait_for("Make one step and pause");
    pty.send("\x1b");
    pty.wait_for("paused");
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
    pty.wait("restored terminal", Pty::is_restored);
}

#[test]
fn ctrl_c_ends_it() {
    let folder = folder();
    let mut pty = example(folder.path());
    pty.send("\x03");
    assert_eq!(pty.end(), Ok(0));
    pty.wait("restored terminal", Pty::is_restored);
}

#[test]
fn a_failure_can_be_read_after_the_end() {
    let folder = folder();
    std::fs::write(folder.path().join("failing.xml"), FAILING).unwrap();
    let mut pty = Pty::start(command(folder.path(), &["failing.xml"]), [80, 24]);
    pty.wait_for("paused");
    pty.send(" ");
    pty.wait_for("failed");
    pty.send("q");
    assert_eq!(pty.end(), Ok(4));
    pty.wait("restored terminal", Pty::is_restored);
    pty.wait_for("error: The simulation failed after");
}

/// The numbers behind the `=` of the value that is chosen, with all their digits. None as long as
/// the screen has no such line.
fn exact(pty: &Pty) -> Vec<f64> {
    let text = pty.text();
    let line = text.lines().find_map(|line| line.split_once(" = ")).map_or("", |(_, line)| line);
    line.split_whitespace().map_while(|word| word.parse().ok()).collect()
}

/// The numbers of a value in the output of the command line. `serde_json` reads some of them
/// into the number next to it, so they are read from the text.
fn printed(json: &str, path: &str) -> Vec<f64> {
    let (_, value) = json.split_once(&format!("\"path\": \"{path}\"")).unwrap();
    let (_, data) = value.split_once("\"data\": [").unwrap();
    let (data, _) = data.split_once(']').unwrap();
    data.split(',').map(|number| number.trim().parse().unwrap()).collect()
}

/// A person changes the wind and the controls, and gets what the command line gives, to the
/// last bit.
#[test]
fn results_are_those_of_the_command_line() {
    let folder = folder();
    let pty = Pty::start(command(folder.path(), &[EXAMPLE]), [120, 30]);
    pty.wait_for("paused");
    pty.send("sactuator/*/control=3.1\r");
    pty.wait_for("Set actuator/*/control to 3.1");
    pty.send("sactuator/m2/control=3.2\r");
    pty.wait_for("Set actuator/m2/control to 3.2");
    // The wind can also be pasted. The console of Windows has no sign for that, and a paste is
    // there the same as typing.
    pty.send("w\x15");
    pty.send(if cfg!(windows) { "5 0 0\r" } else { "\x1b[200~5 0 0\x1b[201~\r" });
    pty.wait_for("Set air/wind to 5 0 0");
    pty.send(">>>");
    pty.wait_for("0.60 s");

    let mut arguments = vec!["run", EXAMPLE, "--steps", "300", "--json"];
    for change in ["actuator/*/control=3.1", "actuator/m2/control=3.2", "air/wind=5 0 0"] {
        arguments.extend(["--set", change]);
    }
    let result = run(folder.path(), &arguments).out;
    for value in ["position", "attitude", "velocity", "angular_velocity"] {
        let path = format!("body/chassis/{value}");
        pty.send(&format!("/\x15{path}\r"));
        pty.wait_for(&format!("Values (1): {path}"));
        let wanted = printed(&result, &path);
        // The title can be on the screen before the numbers are.
        pty.wait(&format!("{path} = {wanted:?}"), |pty| exact(pty) == wanted);
        assert!(wanted.iter().any(|number| *number != 0.0));
    }

    // A mistake has the words of the command line, too.
    pty.send("sair/wind=5\r");
    let wrong = run(folder.path(), &["run", EXAMPLE, "--set", "air/wind=5"]);
    assert_eq!(wrong.code, 2);
    let told = wrong.err.lines().next().unwrap().trim_start_matches("error: ").to_owned();
    pty.wait_for(&told);
}

#[test]
fn it_starts_as_the_options_say() {
    let folder = folder();
    let hover = ["--set", "actuator/*/control=2.943", "--settle-rotors"];
    let pty = Pty::start(command(folder.path(), &[&[EXAMPLE], &hover[..]].concat()), [80, 24]);
    pty.wait_for("510 rad/s");
    pty.send(">");
    pty.wait_for("0.20 s");
    assert!(pty.text().contains("Height           1.00 m"), "{}", pty.text());

    let ends = |arguments: &[&str], text: &str| {
        let mut pty = Pty::start(command(folder.path(), arguments), [80, 24]);
        assert_eq!(pty.end(), Ok(2), "{}", pty.text());
        pty.wait_for(text);
    };
    ends(&[EXAMPLE, "--set", "air/wind=5"], "3 numbers are needed");
    let record = ["run", EXAMPLE, "--steps", "9", "--record", "flight.csv"];
    assert_eq!(run(folder.path(), &record).code, 0);
    ends(&[EXAMPLE, "flight.csv", "--seed", "1"], "shown as it was made");
}

#[test]
fn a_recording_is_looked_at_again() {
    let folder = folder();
    let record = ["run", EXAMPLE, "--seconds", "1", "--record", "flight.csv"];
    assert_eq!(run(folder.path(), &record).code, 0);
    let mut pty = Pty::start(command(folder.path(), &[EXAMPLE, "flight.csv"]), [80, 24]);
    pty.wait_for("flight.csv of quadrotor.xml  paused");
    pty.wait_for("0.00 of 1.00 s");
    pty.send(" ");
    // It stops at its end.
    pty.wait_for("Height           0.02 m");
    pty.wait_for("paused");
    pty.send("\x1b[H");
    pty.wait_for("Height           1.00 m");
    pty.send("w");
    pty.wait_for("Nothing in a recording can be changed.");
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
}

/// Somebody who opens the example and runs it sees it fall, reads what to press, and flies.
#[test]
fn one_key_lifts_what_has_fallen() {
    let folder = folder();
    let mut pty = example(folder.path());
    pty.wait_for("motors are off: F hovers");
    pty.send(" ");
    pty.wait_for("running, motors are off: F hovers");
    pty.wait_for("Height           0.02 m");
    pty.send("F");
    pty.wait_for("Autopilot takes off");
    assert!(!pty.text().contains("motors are off"));
    pty.wait_for("Autopilot hovers");
    let height = |pty: &Pty| {
        let text = pty.text();
        let (_, rest) = text.split_once("Height ")?;
        rest.split_whitespace().next()?.parse::<f64>().ok()
    };
    pty.wait("height of a metre", |pty| height(pty).is_some_and(|it| (it - 1.02).abs() < 0.1));
    pty.send("8u");
    pty.wait_for("ahead 0.5 m/s");
    pty.wait_for("Height           2.");
    pty.send("5");
    pty.wait_for("Autopilot hovers");
    pty.send("F");
    pty.wait("end of the autopilot", |pty| !pty.text().contains("Autopilot"));
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
}

/// Letters that are two columns wide do not push away what is beside them.
#[test]
fn wide_names_stay_in_their_panel() {
    const MODEL: &str = "<mujoco><worldbody><body name='無人機'><freejoint/><geom size='.1'/>\
                         </body></worldbody></mujoco>";
    let folder = folder();
    std::fs::write(folder.path().join("無人機.xml"), MODEL).unwrap();
    let pty = Pty::start(command(folder.path(), &["無人機.xml"]), [80, 24]);
    pty.wait_for("無人機.xml  paused");
    pty.send("\t\x1b[B\x1b[B");
    pty.wait_for("of 無人機");
    let rows = pty.rows();
    let text = rows.join("\n");
    let line = |number: usize| rows[number].trim_end();
    assert!(line(2).starts_with(" 無人機      ") && line(2).ends_with("body"), "{text}");
    assert!(line(3).ends_with("body"), "{text}");
    // Both end in the same column.
    let columns =
        |line: &str| line.chars().map(|c| if c > '\u{2fff}' { 2 } else { 1 }).sum::<usize>();
    assert_eq!([columns(line(2)), columns(line(3))], [79, 79], "{text}");
}

#[test]
fn a_run_goes_on_while_the_terminal_changes_its_size() {
    let folder = folder();
    let mut pty = example(folder.path());
    pty.send(" ");
    pty.wait_for("running");
    for size in [[81, 24], [200, 60], [80, 25], [130, 34], [79, 24], [100, 40]] {
        pty.resize(size);
        let wanted = if size[0] < 80 { "Needs 80 by 24" } else { "Rotors" };
        pty.wait_for(wanted);
    }
    // The last line is at the end of the new size.
    pty.wait("keys at the end", |pty| pty.rows().get(39).is_some_and(|row| row.contains("q quit")));
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
}

#[test]
fn the_mouse_chooses_and_runs() {
    let folder = folder();
    let mut pty = example(folder.path());
    // A click on the first line, as terminals tell it.
    let click = "\x1b[<0;5;1M\x1b[<0;5;1m";
    pty.send(click);
    pty.wait_for("running");
    pty.send(click);
    pty.wait_for("paused");
    pty.send("\t");
    pty.wait_for("Parts (15)");
    pty.send("\x1b[<0;40;5M\x1b[<0;40;5m");
    pty.wait_for("of chassis");
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
    pty.wait("restored terminal", Pty::is_restored);
}

/// Over a slow connection every character counts.
#[test]
fn little_is_sent_when_little_changes() {
    let folder = folder();
    let pty = example(folder.path());
    sleep(Duration::from_millis(300));
    let sent = |pty: &Pty| {
        let before = pty.bytes().len();
        sleep(Duration::from_secs(1));
        pty.bytes().len() - before
    };
    assert_eq!(sent(&pty), 0, "nothing changed");
    // The 3D view is a picture of 49 by 12 characters with 3 bytes each. While the camera
    // moves with the vehicle, most of it changes, at most 30 times in a second.
    pty.send(" ");
    pty.wait_for("running");
    let with_view = sent(&pty);
    assert!(with_view > 0 && with_view < 30 * 49 * 12 * 3 + 5000, "{with_view} bytes in a second");
    // Without it, there are only numbers.
    pty.send("r");
    pty.wait_for("Height           1.00 m");
    pty.send("\t ");
    pty.wait_for("Parts (15)");
    pty.wait_for("running");
    let numbers = sent(&pty);
    assert!(numbers > 0 && numbers < 5000, "{numbers} bytes in a second");
}

#[test]
fn a_small_terminal_says_so_and_can_grow() {
    let folder = folder();
    let mut pty = Pty::start(command(folder.path(), &[EXAMPLE]), [60, 20]);
    pty.wait_for("Needs 80 by 24");
    pty.resize([160, 48]);
    pty.wait_for("Contacts");
    pty.send("w");
    pty.wait_for("Wind along");
    pty.resize([20, 3]);
    pty.wait_for("Too small");
    // It says that this ends it, so it is no letter of the wind.
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
}

#[test]
fn colours_are_as_many_as_the_terminal_has() {
    let folder = folder();
    let sent = |variables: &[(&str, &str)], colours: &str| {
        let mut command = command(folder.path(), &[EXAMPLE, "--colours", colours]);
        for (name, value) in variables {
            command.env(name, value);
        }
        let mut pty = Pty::start(command, [80, 24]);
        pty.wait_for("paused");
        pty.send("q");
        assert_eq!(pty.end(), Ok(0));
        String::from_utf8(pty.bytes()).unwrap()
    };
    // Every colour begins with 38 or 48, or is one number from 30 to 37.
    let has_colour = |sent: &str| {
        sent.split("\x1b[").skip(1).filter_map(|code| code.split_once('m')).any(|(codes, _)| {
            let codes = codes.split(';').filter_map(|code| code.parse::<u8>().ok());
            codes.into_iter().any(|code| (30..=38).contains(&code) || (40..=48).contains(&code))
        })
    };
    let full = [("COLORTERM", "truecolor")];
    assert!(sent(&full, "dark").contains("8;2;"));
    assert!(has_colour(&sent(&full, "terminal")));
    assert!(!has_colour(&sent(&[("NO_COLOR", "1")], "dark")));
    if !cfg!(windows) {
        let many = sent(&[("COLORTERM", "")], "light");
        assert!(many.contains("8;5;") && !many.contains("8;2;"));
        let few = sent(&[("COLORTERM", ""), ("TERM", "xterm")], "dark");
        assert!(has_colour(&few) && !few.contains("8;2;"));
    }
}

#[test]
fn what_is_wrong_is_said_without_touching_the_terminal() {
    let folder = folder();
    // Here the input and output are no terminal.
    let outcome = run(folder.path(), &["tui", EXAMPLE]);
    assert_eq!(outcome.code, 1);
    assert!(outcome.err.contains("error: this needs a terminal"), "{outcome:?}");
    assert_eq!(run(folder.path(), &["tui"]).code, 2);
    let json = run(folder.path(), &["tui", EXAMPLE, "--json"]);
    assert_eq!((json.code, &json.json()["error"]["kind"]), (2, &"usage".into()));

    let ends = |arguments: &[&str], term: &str, code: u32, text: &str| {
        let mut command = command(folder.path(), arguments);
        command.env("TERM", term);
        let mut pty = Pty::start(command, [80, 24]);
        assert_eq!(pty.end(), Ok(code), "{}", pty.text());
        pty.wait_for(text);
        assert!(!pty.bytes().windows(8).any(|bytes| bytes == b"\x1b[?1049h"));
    };
    ends(&["missing.xml"], "xterm", 3, "missing.xml");
    ends(&["flight.csv"], "xterm", 2, "needs its model");
    ends(&[EXAMPLE], "dumb", 1, "TERM=dumb");
}

#[cfg(unix)]
mod unix {
    use super::*;

    #[test]
    fn signals_end_it_with_a_restored_terminal() {
        let folder = folder();
        for (name, text) in [("TERM", "Terminated"), ("HUP", "Hangup"), ("INT", "Interrupt")] {
            let mut pty = example(folder.path());
            pty.send(" ");
            pty.wait_for("running");
            pty.signal(name);
            let end = pty.end().unwrap_err();
            assert!(end.contains(text), "{end}");
            pty.wait("restored terminal", Pty::is_restored);
        }
    }

    /// Whoever makes a window larger with the mouse sends both at the same moment.
    #[test]
    fn a_new_size_and_an_input_at_once_both_count() {
        let folder = folder();
        let mut pty = example(folder.path());
        let ends_with = |pty: &Pty, size: [u16; 2], text: &str| {
            let rows = pty.rows();
            rows.get(usize::from(size[1]) - 1).is_some_and(|row| row.contains(text))
        };
        // Which of the two gets lost is chance, and seldom the input.
        for _ in 0..20 {
            for (size, input, last) in [
                ([160, 48], "\x1b[<35;5;5M", "q quit"),
                ([100, 30], "w", "Wind along"),
                ([160, 48], "\x1b[<35;5;5M", "Wind along"),
                ([80, 24], "\x1b", "q quit"),
            ] {
                pty.resize(size);
                pty.send(input);
                pty.wait("last line at the end", |pty| ends_with(pty, size, last));
            }
        }
        pty.send("q");
        assert_eq!(pty.end(), Ok(0));
    }

    #[test]
    fn it_can_be_stopped_and_goes_on() {
        let folder = folder();
        let mut pty = example(folder.path());
        for _ in 0..2 {
            pty.send("\x1a");
            pty.wait("restored terminal", Pty::is_restored);
            pty.signal("CONT");
            pty.wait_for("paused");
        }
        pty.signal("TSTP");
        pty.wait("restored terminal", Pty::is_restored);
        pty.signal("CONT");
        pty.wait_for("paused");
        pty.send("q");
        assert_eq!(pty.end(), Ok(0));
    }

    #[test]
    fn it_ends_when_the_terminal_goes_away() {
        let folder = folder();
        let mut pty = example(folder.path());
        pty.send(" ");
        pty.wait_for("running");
        pty.hang_up();
        // Which of the two it notices first is chance.
        let end = pty.end();
        assert!(end == Ok(1) || end.as_ref().is_err_and(|name| name.contains("Hangup")), "{end:?}");
    }
}
