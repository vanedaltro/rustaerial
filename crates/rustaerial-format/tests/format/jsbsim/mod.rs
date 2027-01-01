//! Aircraft of JSBSim. `conformance/references/with_jsbsim.py` compares them with JSBSim.

pub(crate) mod aerodynamics;
mod convert;
mod ground;

use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::{fs, io};

use rustaerial_format::{Files, Loaded, Loader, Memory, Severity, load_file};
use rustaerial_math::Vec3;
use rustaerial_model::JointKind;
use rustaerial_model::aircraft::Missing;

use crate::mistakes::{Example, examples};

const HERE: &str = env!("CARGO_MANIFEST_DIR");

fn brick() -> Loaded {
    let path = format!("{HERE}/../../conformance/jsbsim/aircraft/brick/brick.xml");
    load_file(path).unwrap()
}

#[test]
fn an_aircraft_is_one_free_body_around_its_centre_of_mass() {
    let Loaded { model, builder, scene, warnings, .. } = brick();
    assert!(warnings.is_empty(), "{:?}", warnings.messages());
    assert_eq!((&scene.name[..], model.bodies().len()), ("brick", 2));
    assert!(matches!(model.joints()[..], [ref joint] if joint.kind == JointKind::Free));
    let mass = &builder.bodies().last().unwrap().1.mass;
    // 360 pounds.
    assert!((mass.mass - 163.293_253_2).abs() < 1e-9 && mass.center == Vec3::ZERO);
    let geometry = builder.aircraft()[0].properties.geometry();
    let inches = geometry.body_origin * (1.0 / 0.0254);
    assert!((inches - Vec3::new(42.5, 1.0, -3.0)).norm() < 1e-12, "{inches:?}");
    assert!((geometry.span - 11.0 * 0.3048).abs() < 1e-15);
    let ahead = geometry.to_body(geometry.eye_point);
    assert!(ahead.x > 0.0 && ahead.y > 0.0 && ahead.z > 0.0, "{ahead:?}");
}

#[test]
fn mistakes_have_a_line_and_say_what_to_do() {
    let mut failures = Vec::new();
    let files = fs::read_dir(format!("{HERE}/tests/jsbsim")).unwrap();
    let texts = files.map(|file| fs::read_to_string(file.unwrap().path()).unwrap());
    let all: Vec<_> = texts.flat_map(|text| examples(&text)).collect();
    assert!(!all.is_empty());
    for Example { title, files, messages } in all {
        let memory =
            files.iter().fold(Memory::new(), |memory, (name, text)| memory.with(name, &**text));
        let report = match Loader::new().with_files(&memory).load_file("main.xml") {
            Ok(loaded) => loaded.warnings,
            Err(error) => error.report,
        };
        let found: Vec<_> = report.messages().iter().map(ToString::to_string).collect();
        if found != messages {
            failures.push(format!("# {title}\n> {}", found.join("\n> ")));
        }
    }
    assert!(failures.is_empty(), "\n{}\n", failures.join("\n"));
}

/// The start of an aircraft without its aerodynamics.
fn aircraft(rest: &str) -> String {
    format!(
        "<fdm_config name='a'><metrics/><ground_reactions/>
        <mass_balance><ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>1</emptywt></mass_balance>{rest}</fdm_config>"
    )
}

#[test]
fn an_aircraft_sets_the_properties_of_a_file_that_several_share() {
    let main = aircraft(
        "<aerodynamics file='shared'><property value='3'>aero/share</property></aerodynamics>",
    );
    let shared = "<aerodynamics><property value='1'>aero/share</property>
        <property value='2'>aero/other</property></aerodynamics>";
    let files = Memory::new().with("a.xml", main).with("shared.xml", shared);
    let loaded = Loader::new().with_files(&files).load_file("a.xml").unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
    let stored = loaded.builder.aircraft()[0].properties.stored();
    let start = |name: &str| stored.iter().find(|stored| stored.name == name).unwrap().start;
    assert_eq!((start("aero/share"), start("aero/other")), (3.0, 2.0));
}

/// Engines of one kind share a file, and thousands of parts could name a large one.
#[test]
fn a_file_is_read_once_for_all_parts_that_name_it() {
    struct Counting(Memory, Cell<usize>);
    impl Files for Counting {
        fn read(&self, path: &str) -> io::Result<Vec<u8>> {
            self.1.set(self.1.get() + 1);
            self.0.read(path)
        }
        fn exists(&self, path: &str) -> bool {
            self.0.exists(path)
        }
    }
    // The thruster has the file of its own engine, which must not put it inside of itself.
    let engine = "<engine file='both'><thruster file='both'/></engine>".repeat(50);
    let main = aircraft(&format!(
        "{}<propulsion>{engine}</propulsion>",
        "<system file='s'><property value='3'>own/x</property></system>".repeat(50)
    ));
    let files = Memory::new()
        .with("a.xml", main)
        .with("s.xml", "<system><property value='2'>own/x</property></system>")
        .with("engine/both.xml", "<turbine_engine><thruster file='both'/></turbine_engine>");
    let files = Counting(files, Cell::new(0));
    let loaded = Loader::new().with_files(&files).load_file("a.xml").unwrap();
    // The aircraft, the system, the engine and the thruster.
    assert_eq!(files.1.get(), 4);
    let stored = loaded.builder.aircraft()[0].properties.stored();
    assert_eq!(stored.iter().find(|stored| stored.name == "own/x").unwrap().start, 3.0);
}

#[test]
fn parts_of_a_control_system_give_names_that_come_later() {
    let text = aircraft(
        "<flight_control><channel name='all'><fcs_function name='Pitch Sum'>
            <output>fcs/own-output</output></fcs_function></channel></flight_control>
        <system><channel name='b'><pid name='ap/hold'/></channel></system>",
    );
    let loaded = Loader::new().load_text(&text, "a.xml").unwrap();
    let mut properties = loaded.builder.aircraft()[0].properties.clone();
    for name in ["fcs/pitch-sum", "fcs/own-output", "ap/hold", "ap/hold/kp"] {
        let found = properties.find(name, &[]);
        assert_eq!(found, Err(Missing::Later("add-flight-control")), "{name}");
    }
    assert_eq!(properties.find("ap/other", &[]), Err(Missing::Unknown));
}

/// The aircraft that JSBSim publishes. None of its files are in this repository, because of
/// its licence. `with_jsbsim.py --fetch` gets them at a fixed commit and compares their
/// checksum, and `RUSTAERIAL_JSBSIM` says where they are.
fn folder_of_published() -> Option<PathBuf> {
    let folder = std::env::var_os("RUSTAERIAL_JSBSIM").map(PathBuf::from);
    if folder.is_none() {
        println!("nothing is tested, because RUSTAERIAL_JSBSIM is not set");
    }
    folder
}

fn names_in(folder: &Path) -> Vec<String> {
    let entries = fs::read_dir(folder.join("aircraft")).unwrap();
    let names = entries.map(|entry| entry.unwrap().file_name().into_string().unwrap());
    // JSBSim itself refuses `blank`, which is of version 1.
    let is_aircraft = |name: &String| {
        name != "blank" && folder.join(format!("aircraft/{name}/{name}.xml")).exists()
    };
    let names: Vec<_> = names.filter(is_aircraft).collect();
    assert!(names.len() > 50, "only {} aircraft in {}", names.len(), folder.display());
    names
}

#[test]
fn published_aircraft_have_no_mistakes_in_their_files() {
    let Some(folder) = folder_of_published() else { return };
    let mut failures = Vec::new();
    let names = names_in(&folder);
    for name in &names {
        if let Err(error) = load_file(folder.join(format!("aircraft/{name}/{name}.xml"))) {
            let errors = error.report.messages().iter().filter(|m| m.severity == Severity::Error);
            let errors: Vec<_> = errors.map(ToString::to_string).collect();
            failures.push(format!("{name}:\n{}", errors.join("\n")));
        }
    }
    println!("{} aircraft", names.len());
    assert!(failures.is_empty(), "{} fail\n{}", failures.len(), failures.join("\n"));
}
