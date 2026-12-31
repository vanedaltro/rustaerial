//! Runs `docs/tutorial.md`, so that it cannot become wrong.

mod common;

use std::fs;
use std::process::Command;

use common::{can_draw, finish, folder, repository, run, words};

/// A part of the page between two lines of three backticks.
struct Block {
    /// What stands behind the first three backticks.
    kind: String,
    text: String,
}

fn blocks() -> Vec<Block> {
    let page = fs::read_to_string(repository().join("docs/tutorial.md")).unwrap();
    let mut blocks = Vec::new();
    let mut open: Option<Block> = None;
    for line in page.lines() {
        match (line.strip_prefix("```"), &mut open) {
            (Some(kind), None) => open = Some(Block { kind: kind.into(), text: String::new() }),
            (Some(_), Some(_)) => blocks.extend(open.take()),
            (None, Some(block)) => block.text.extend([line, "\n"]),
            (None, None) => {}
        }
    }
    assert!(open.is_none(), "a block has no end");
    blocks
}

/// Whether the text is this pattern, in which `...` stands for anything.
fn matches(pattern: &str, text: &str) -> bool {
    let Some((first, rest)) = pattern.split_once("...") else { return pattern == text };
    let Some(mut text) = text.strip_prefix(first) else { return false };
    let mut parts: Vec<_> = rest.split("...").collect();
    let last = parts.pop().unwrap_or_default();
    for part in parts {
        let Some(place) = text.find(part) else { return false };
        text = &text[place + part.len()..];
    }
    text.ends_with(last)
}

#[test]
fn patterns_match_as_the_page_says() {
    assert!(matches("a ... c\n...d\n", "a b c\nx\nyd\n"));
    assert!(matches("same", "same") && !matches("same", "same "));
    assert!(!matches("a...bc", "ab") && !matches("a...c...c", "abc"));
}

#[test]
fn every_command_does_what_the_page_says() {
    let folder = folder();
    let mut last = String::new();
    let mut commands = 0;
    let mut is_left_out = false;
    for Block { kind, text } in blocks() {
        match kind.split_once(' ').map_or((&*kind, None), |(kind, file)| (kind, Some(file))) {
            ("sh", None) => {
                for line in text.lines() {
                    let words = words(line);
                    let words: Vec<_> = words.iter().map(String::as_str).collect();
                    // Without anything that draws, there is no output to compare.
                    is_left_out = words.get(1) == Some(&"render") && !can_draw(folder.path());
                    if is_left_out {
                        continue;
                    }
                    match &words[..] {
                        ["rustaerial", arguments @ ..] => {
                            let outcome = run(folder.path(), arguments);
                            // The one with a mistake is about just that.
                            let code = if line.contains("broken") { 3 } else { 0 };
                            assert_eq!(outcome.code, code, "{line}: {outcome:?}");
                            last = outcome.err + &outcome.out;
                            commands += 1;
                        }
                        // The test below runs the first one, in the folder of the second.
                        ["cargo", "install", ..] | ["cd", "rustaerial"] => {}
                        ["git", "clone", address] => {
                            assert_eq!(*address, env!("CARGO_PKG_REPOSITORY"));
                        }
                        _ => panic!("nothing checks this command: {line}"),
                    }
                }
            }
            ("text", None) if is_left_out => {}
            ("text", None) => assert!(matches(&text, &last), "expected:\n{text}\ngot:\n{last}"),
            ("xml", Some(file)) => fs::write(folder.path().join(file), text).unwrap(),
            _ => panic!("nothing checks this block: {kind}"),
        }
    }
    assert!(commands >= 9, "only {commands} commands were found");

    // What the page says without a block: with rotors that stand still at first, the
    // drone sinks, and with contacts that are only detected, the heavier one falls on.
    let flight = fs::read_to_string(folder.path().join("flight.csv")).unwrap();
    let last: Vec<f64> =
        flight.lines().last().unwrap().split(',').map(|cell| cell.parse().unwrap()).collect();
    assert!(last[0] == 2.0 && last[2] < 0.99, "{last:?}");
    let heavy = blocks().into_iter().map(|block| block.text);
    let heavy = heavy.into_iter().find(|text| text.contains("run") && text.contains("mass="));
    let mut arguments = words(heavy.unwrap().trim());
    arguments.extend(["--set", "contact/mode=detect", "--json"].map(str::to_owned));
    let arguments: Vec<_> = arguments[1..].iter().map(String::as_str).collect();
    let end = run(folder.path(), &arguments).json();
    let position = end["final_state"][0]["data"][2].as_f64().unwrap();
    // It accelerates with a fifth of gravity, so by hand 1 m - 0.2 g (2 s)^2 / 2, and a
    // little less for the drag.
    assert!((-2.93..-2.8).contains(&position), "{position}");
    assert_eq!(end["first_touch"]["bodies"][1], "body/chassis");
}

/// Builds the program once more, so this is not part of the usual tests. CI runs it.
#[test]
#[ignore = "takes minutes"]
fn the_installation_gives_the_program() {
    let commands = blocks().into_iter().filter(|block| block.kind == "sh");
    let commands =
        commands.flat_map(|block| block.text.lines().map(str::to_owned).collect::<Vec<_>>());
    let line = commands.into_iter().find(|line| line.starts_with("cargo install")).unwrap();
    let place = tempfile::tempdir().unwrap();
    let mut install = Command::new(env!("CARGO"));
    install.args(&words(&line)[1..]).current_dir(repository());
    let built = install.env("CARGO_INSTALL_ROOT", place.path()).status().unwrap();
    assert!(built.success());
    let name = format!("rustaerial{}", std::env::consts::EXE_SUFFIX);
    let program = place.path().join("bin").join(name);
    let outcome = finish(Command::new(program).arg("--version"));
    assert_eq!(
        (outcome.code, &*outcome.out),
        (0, concat!("rustaerial ", env!("CARGO_PKG_VERSION"), "\n"))
    );
}
