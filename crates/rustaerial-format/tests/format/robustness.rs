//! Files that are damaged or made to do harm.

use std::cell::Cell;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

use rustaerial_format::{LoadError, Loaded, Loader, Memory};

use crate::fuzz::Corpus;

const MASS: &str = "<inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>";

fn load(text: &str) -> Result<Loaded, LoadError> {
    Loader::new().with_files(&Memory::new()).load_text(text, "a.xml")
}

/// The same inputs each time. `examples/fuzz.rs` goes on after these.
#[test]
fn damaged_files_give_an_error_or_a_model() {
    const SEED: u64 = 1;
    let corpus = Corpus::read();
    let mut loaded = 0;
    for number in 0..10_000 {
        let input = corpus.input(SEED, number);
        let story = input.story.clone();
        let Ok(is_model) = std::panic::catch_unwind(|| input.check()) else {
            panic!("seed {SEED}, input {number}\n{story}");
        };
        loaded += u32::from(is_model);
    }
    // Otherwise the damage is too large to reach the second stage.
    assert!(loaded > 1000, "only {loaded} loaded");
}

#[test]
fn deep_nesting_does_not_need_a_deep_stack() {
    // Less than any system gives to a thread.
    let small = std::thread::Builder::new().stack_size(256 << 10);
    small.spawn(load_deep_nesting).unwrap().join().unwrap();
}

fn load_deep_nesting() {
    let nested = |open: &str, inside: &str, count: usize| {
        let name = open[1..].split([' ', '>']).next().unwrap();
        let close = format!("</{name}>").repeat(count);
        format!("<mujoco><worldbody>{}{inside}{close}</worldbody></mujoco>", open.repeat(count))
    };
    for open in ["<body>", "<frame pos='1 0 0'>"] {
        let loaded = load(&nested(open, "<site/>", 490)).unwrap();
        assert_eq!(loaded.scene.sites.len(), 1);
        for count in [600, 200_000] {
            let error = load(&nested(open, "", count)).unwrap_err().to_string();
            assert!(error.contains("500 deep"), "{error}");
        }
    }
    let (open, close) = ("<sum><value>1</value>".repeat(490), "</sum>".repeat(490));
    let aircraft = format!(
        "<fdm_config><metrics/><ground_reactions/><mass_balance><ixx>1</ixx><iyy>1</iyy>
        <izz>1</izz><emptywt>1</emptywt></mass_balance><aerodynamics><function name='deep'>
        {open}<value>1</value>{close}</function></aerodynamics></fdm_config>"
    );
    let loaded = load(&aircraft).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
    let mut defaults = "<mujoco><default>".to_owned();
    for level in 0..480 {
        write!(defaults, "<default class='{level}'><joint/>").unwrap();
    }
    defaults += &"</default>".repeat(481);
    load(&(defaults + "</mujoco>")).unwrap();
}

#[test]
fn robots_can_be_large_but_not_too_deep() {
    let start = std::time::Instant::now();
    let robot = |links: usize, parent: fn(usize) -> usize| {
        let mut text = "<robot><link name='0'/>".to_owned();
        for link in 1..=links {
            let parent = parent(link);
            write!(
                text,
                "<joint name='j{link}' type='fixed'><parent link='{parent}'/><child link='{link}'/>\
                 </joint><link name='{link}'/>"
            )
            .unwrap();
        }
        text + "</robot>"
    };
    assert_eq!(load(&robot(480, |link| link - 1)).unwrap().model.bodies().len(), 482);
    let error = load(&robot(20_000, |link| link - 1)).unwrap_err().to_string();
    assert!(error.contains("a chain of more than 500 links"), "{error}");
    assert_eq!(load(&robot(20_000, |_| 0)).unwrap().model.bodies().len(), 20_002);
    // All of them in a loop.
    assert!(load(&robot(20_000, |link| link % 20_000 + 1)).is_err());
    assert!(load(&"<robot>".repeat(100_000)).is_err());
    assert!(start.elapsed().as_secs() < 30, "{:?}", start.elapsed());
}

#[test]
fn a_chain_of_includes_has_a_limit() {
    let mut files = Memory::new();
    for file in 0..600 {
        let next = format!("<m><include file='{}.xml'/></m>", file + 1);
        files = files.with(&format!("{file}.xml"), next);
    }
    let error = Loader::new().with_files(&files).load_file("0.xml").unwrap_err();
    assert!(error.to_string().contains("more than 500 levels"), "{error}");
}

/// The time must not grow with the square of the size.
#[test]
fn large_files_load_in_reasonable_time() {
    let start = std::time::Instant::now();
    let mut bodies = String::new();
    for body in 0..20_000 {
        writeln!(bodies, "<body name='b{body}'><joint name='j{body}'/>{MASS}</body>").unwrap();
    }
    let loaded = load(&format!("<mujoco><worldbody>{bodies}</worldbody></mujoco>")).unwrap();
    assert_eq!(loaded.model.joints().len(), 20_000);

    // Mistakes everywhere, and all in one line, body or class.
    let sites = "<site class='x' pos='1' foo='2'/>".repeat(20_000);
    let report =
        load(&format!("<mujoco><worldbody>{sites}</worldbody></mujoco>")).unwrap_err().report;
    assert_eq!(report.messages().len(), 60_000);
    let joints = "<joint/>".repeat(20_000);
    let text = format!("<mujoco><worldbody><body>{joints}{MASS}</body></worldbody></mujoco>");
    assert!(load(&text).is_err());
    let defaults = "<default><joint/></default>".repeat(20_000);
    assert!(load(&format!("<mujoco>{defaults}</mujoco>")).is_err());
    let mut attributes = String::new();
    for attribute in 0..20_000 {
        write!(attributes, " a{attribute}=''").unwrap();
    }
    assert!(load(&format!("<mujoco{attributes}/>")).is_err());
    let long = "1 ".repeat(1_000_000);
    assert!(
        load(&format!("<mujoco><worldbody><site pos='{long}'/></worldbody></mujoco>")).is_err()
    );

    // About a second in a debug build.
    assert!(start.elapsed().as_secs() < 30, "{:?}", start.elapsed());
}

/// How long this machine takes now to load a file with very many usual elements.
fn usual_time() -> Duration {
    let mut bodies = String::new();
    for body in 0..20_000 {
        writeln!(bodies, "<body name='b{body}'><joint name='j{body}'/>{MASS}</body>").unwrap();
    }
    let text = format!("<mujoco><worldbody>{bodies}</worldbody></mujoco>");
    let start = Instant::now();
    load(&text).unwrap();
    start.elapsed()
}

/// Small files that ask for much more work or memory than they have letters. The
/// time must not grow with the square of a number in them.
#[test]
fn small_files_cannot_ask_for_too_much() {
    /// How many times longer than a usual large file each of these can take. Up to 36 was
    /// measured. Without the limits, or with names that are compared one by one, each takes some
    /// hundred times longer or needs all memory.
    const MOST: u32 = 120;
    let usual = Cell::new(usual_time());
    let refuse = |files: &Memory, text: &str| {
        // The speed of the machine counts on both sides. Other programs can still disturb one of
        // them, so a file that seems slow gets two more chances.
        for attempt in 1.. {
            let start = Instant::now();
            let error = Loader::new().with_files(files).load_file("a.xml").unwrap_err();
            let time = start.elapsed();
            let messages = error.report.messages();
            let is_there = messages.iter().any(|message| message.text.contains(text));
            assert!(is_there, "{text}: {:?}", messages.first());
            let now = usual_time();
            let most = usual.replace(now).max(now) * MOST;
            println!("{text}: {time:?} of {most:?}");
            if time < most {
                return messages.len();
            }
            assert!(attempt < 3, "{text}: {time:?} instead of {most:?}");
        }
        unreachable!()
    };
    let only = |text: String| Memory::new().with("a.xml", text);
    let world = |inside: &str, rest: &str| {
        only(format!("<mujoco><worldbody>{inside}</worldbody>{rest}</mujoco>"))
    };
    let many = |make: &dyn Fn(usize) -> String, count: usize| (0..count).map(make).collect();

    // Wrong names that are compared with many others.
    let motors: String = many(&|n| format!("<motor site='front_left_{n}'/>"), 2000);
    let copies = "<replicate count='450000'><site name='front_left_motor'/></replicate>";
    refuse(&world(copies, &format!("<actuator>{motors}</actuator>")), "there is no site");
    let attached: String =
        many(&|n| format!("<attach model='p' frame='front_left_{n}' prefix='{n}'/>"), 2000);
    let frames: String = many(&|n| format!("<frame name='front_left_motor{n}'/>"), 20_000);
    let files = only(format!(
        "<mujoco><asset><model name='p' file='p.xml'/></asset><worldbody>{attached}</worldbody>\
         </mujoco>"
    ));
    let files = files.with("p.xml", format!("<mujoco><worldbody>{frames}</worldbody></mujoco>"));
    refuse(&files, "there is no frame");

    // The same mistake in every copy.
    let copies = "<replicate count='200000'><site name='a'/></replicate>";
    let count = refuse(&world(&copies.repeat(2), ""), "more messages like these");
    assert!(count < 200, "{count}");

    // Names that get longer with each copy.
    let long = "n".repeat(100_000);
    let letters = "have more than 100000000 letters";
    let named = format!("<site name='{long}'/>");
    refuse(&world(&format!("<replicate count='900000'>{named}</replicate>"), ""), letters);
    let empty = format!("<replicate count='900000' sep='{long}'><site/></replicate>");
    refuse(&world(&empty, ""), letters);
    let block = format!(
        "<aerial version='1'><rotor name='{long}' site='s' diameter='1' ct='1' cp='1' spin='cw'/>\
         </aerial>"
    );
    let copies =
        format!("<replicate count='100000'><body>{MASS}<site name='s'/></body></replicate>");
    refuse(&world(&copies, &block), letters);

    // Defaults that act on every copy.
    let deep = |inside: &str| {
        let classes: String = many(&|n| format!("<default class='c{n}'><geom size='1'/>"), 480);
        format!("<default>{classes}{inside}{}</default>", "</default>".repeat(480))
    };
    let copies = "<replicate count='900000'><geom class='c479'/></replicate>";
    refuse(&world(copies, &deep("")), "defaults act on the elements");

    // XML namespaces, and a block with many attributes in an attribute.
    let spaces: String = many(&|n| format!("<a xmlns:n{n}='x'>"), 10_000);
    let more: String = many(&|n| format!("<a xmlns:n{n}='x'/>"), 10_000);
    refuse(&only(format!("<mujoco>{spaces}")), "XML namespaces");
    refuse(&only(format!("<mujoco>{more}</mujoco>")), "XML namespaces");
    let texts = "<text name='rustaerial' x='' data='&lt;a/>'/>".repeat(50_000);
    refuse(&only(format!("<mujoco><custom>{texts}</custom></mujoco>")), "an aerial block begins");
}

#[test]
fn files_that_are_not_text_are_no_problem() {
    let files = Memory::new()
        .with("latin.xml", b"<!-- caf\xe9 --><mujoco model='caf\xe9'/>".to_vec())
        .with("noise.xml", (0..=255).cycle().take(5000).collect::<Vec<u8>>());
    let loader = Loader::new().with_files(&files);
    let loaded = loader.load_file("latin.xml").unwrap();
    let expected = "latin.xml: warning: the file is not UTF-8, some letters were replaced";
    assert_eq!(loaded.warnings.to_string(), expected);
    assert_eq!(loaded.scene.name, "caf\u{fffd}");
    assert!(loader.load_file("noise.xml").is_err());
    let error = loader.load_file("missing.xml").unwrap_err();
    assert_eq!(error.to_string(), "missing.xml: error: the file cannot be read: no such file");
}
