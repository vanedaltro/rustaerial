//! The aerial block: its three places, what it means, its schema, and writing.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use rustaerial_format::{
    Element, Form, LoadError, Loaded, Loader, Memory, Node, aerial_schema, load_file,
};
use rustaerial_model::scene::Site;
use rustaerial_model::{
    CoefficientSpec, MountSpec, RotorCommand, RotorDrive, RotorSpec, SensorSpec, Spin, TargetSpec,
};

use crate::compare;

const CRATE: &str = env!("CARGO_MANIFEST_DIR");
const QUADROTOR: &str = include_str!("../../../../examples/quadrotor.xml");

/// A body with sites, joints and actuators to refer to.
const WORLD: &str = "<worldbody><body name='hull'><freejoint/>\
    <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/><site name='nose'/><site name='tail'/>\
    </body></worldbody><actuator><motor name='m1' site='nose'/><motor name='m2' site='tail'/>\
    </actuator>";

const ROTOR: &str = "diameter='0.2' ct='0.1' cp='0.05' spin='cw'";

/// The same with an electric motor, without the end of the element.
const ELECTRIC: &str = "diameter='0.2' ct='0.1' cp='0.05' spin='cw' inertia='1e-5'>\
    <motor kv='100' resistance='0.1'/>";

fn read(path: impl AsRef<Path>) -> String {
    std::fs::read_to_string(path).unwrap()
}

fn load(files: &Memory) -> Result<Loaded, LoadError> {
    Loader::new().with_files(files).load_file("m/main.xml")
}

fn load_block(block: &str) -> Result<Loaded, LoadError> {
    load(&Memory::new().with("m/main.xml", format!("<mujoco>{block}{WORLD}</mujoco>")))
}

/// Both models are the same in every value.
fn assert_same(a: &Loaded, b: &Loaded) {
    assert_eq!(a.model, b.model);
    assert_eq!(a.scene, b.scene);
}

/// The warnings without their places, which differ between the forms.
fn warnings(loaded: &Loaded) -> Vec<String> {
    let mut all: Vec<_> =
        loaded.warnings.messages().iter().map(|m| format!("{} {}", m.element, m.text)).collect();
    all.sort();
    all
}

#[test]
fn all_places_for_the_block_give_the_same_model() {
    let block = format!(
        "<!-- a -->\n<aerial version='1'>\n<default><rotor {ROTOR}/></default>\n\
         <rotor actuator='m1'/>\n<drag body='hull' area='1 2 3' cd='1'/></aerial>"
    );
    let escaped = block.replace('&', "&amp;").replace('<', "&lt;").replace('"', "&quot;");
    let plain = load_block(&block).unwrap();
    assert_eq!((plain.model.rotors().len(), plain.model.drags().len()), (1, 1));
    let text = |inside: &str| format!("<custom><text name='rustaerial' {inside}</custom>");
    for form in [
        text(&format!("><![CDATA[\n{block}\n]]></text>")),
        text(&format!("data=\"{escaped}\"/>")),
        text(&format!("><!-- b --> <![CDATA[{block}]]><!-- c --></text>")),
        "<include file='parts/block.xml'/>".into(),
        "<include file='parts/custom.xml'/>".into(),
        text("data='file:parts/quad.aerial.xml'/>"),
        text("data='file: quad.aerial.xml '/>"),
        "<aerial version='1'><include file='parts/quad.aerial.xml'/></aerial>".into(),
    ] {
        let main = format!("<mujoco>{form}{WORLD}</mujoco>");
        let files = Memory::new()
            .with("m/main.xml", main)
            .with("m/quad.aerial.xml", block.clone())
            .with("m/parts/quad.aerial.xml", block.clone())
            .with("m/parts/block.xml", format!("<x>{block}</x>"))
            // The block is beside the file that names it, not beside the main one.
            .with("m/parts/custom.xml", format!("<x>{}</x>", text("data='file:own.xml'/>")))
            .with("m/parts/own.xml", block.clone());
        let loaded = load(&files).unwrap_or_else(|error| panic!("{form}\n{error}"));
        assert_same(&loaded, &plain);
        assert_eq!(warnings(&loaded), warnings(&plain), "{form}");
        for form in [Form::Portable, Form::Plain] {
            let mut changed = files.clone();
            for file in loaded.document.converted(form) {
                changed = changed.with(&file.path, file.text);
            }
            let again = load(&changed).unwrap_or_else(|error| panic!("{form:?}\n{error}"));
            assert_same(&again, &plain);
            assert_eq!(is_plain(&again), form == Form::Plain);
        }
    }
}

fn is_plain(loaded: &Loaded) -> bool {
    loaded.document.root().children_named("aerial").next().is_some()
}

#[test]
fn mistakes_are_shown_where_they_are_in_the_file() {
    let block = "<aerial version='1'>\n  <rotor actuator='m3'/>\n</aerial>";
    let escaped = block.replace('<', "&lt;");
    for (form, place) in [
        (block.to_owned(), "m/main.xml:2:10"),
        (
            format!("<custom>\n<text name='rustaerial'><![CDATA[\n{block}]]></text></custom>"),
            "m/main.xml:4:10",
        ),
        (
            format!("<custom>\n<text name='rustaerial' data=\"{escaped}\"/></custom>"),
            "m/main.xml:3:13",
        ),
        ("<custom><text name='rustaerial' data='file:a.xml'/></custom>".to_owned(), "m/a.xml:2:10"),
    ] {
        let main = format!("<mujoco>{form}{WORLD}</mujoco>");
        let files = Memory::new().with("m/main.xml", main).with("m/a.xml", block);
        let report = load(&files).unwrap_err().to_string();
        let expected =
            format!("{place}: error: <rotor>: there is no actuator 'm3'; did you mean 'm1'?");
        assert!(report.contains(&expected), "{report}");
    }
}

#[test]
fn values_have_their_units_and_defaults() {
    let loaded = load_file(Path::new(CRATE).join("tests/aerial/plain/tricopter.xml")).unwrap();
    let close = |a: f64, b: f64| assert!((a - b).abs() <= 1e-15 * b.abs(), "{a} {b}");
    let builder = &loaded.builder;

    let [battery] = builder.batteries() else { panic!() };
    assert_eq!(battery.name, "pack ]]> <&\"'");
    close(battery.full_voltage, 3.0 * 4.2);
    close(battery.empty_voltage, 3.0 * 3.2);
    close(battery.capacity, 2.2 * 3600.0);
    close(battery.resistance, 0.008);

    let [left, right, tail] = builder.rotors() else { panic!() };
    assert_eq!([left, right, tail].map(|rotor| rotor.actuator), [0, 1, 2]);
    // The site of the tail is on the second body. MuJoCo has no control value for it.
    let control = &builder.actuators()[2];
    assert_eq!((control.name.as_str(), &control.target), ("tail\nrotor", &TargetSpec::Nothing));
    let place = tail.place.unwrap();
    assert_eq!((loaded.model.body_number(place.body), place.position.z), (Some(2), 0.02));
    assert!(left.place.is_none() && right.place.is_none());
    let spins = [left, right, tail].map(|rotor| rotor.spin);
    assert_eq!(spins, [Spin::Clockwise, Spin::Counterclockwise, Spin::Counterclockwise]);
    assert_eq!((left.command, tail.command), (RotorCommand::Thrust, RotorCommand::Speed));
    assert_eq!(tail.name, "tail\nrotor");
    assert_eq!(left.thrust, CoefficientSpec::Constant(0.1));
    assert_eq!(tail.power, CoefficientSpec::Constant(0.04));
    close(left.diameter, 0.254);
    close(tail.diameter, 0.2);
    close(right.inertia, 2.5e-5);
    // 900 turns per minute are 15 per second.
    for (rotor, no_load_current, limit) in [(left, 0.0, None), (right, 0.4, Some(30.0))] {
        let RotorDrive::Motor { motor, battery: 0 } = rotor.drive else { panic!("{rotor:?}") };
        close(motor.speed_constant, 15.0 * std::f64::consts::TAU);
        assert_eq!((motor.resistance, motor.current_limit), (0.1, limit));
        close(motor.no_load_current, no_load_current);
    }
    // The time constant of its class replaces the electric motor of the class around.
    assert_eq!(tail.drive, RotorDrive::Lag(0.05));

    let [drag] = loaded.model.drags() else { panic!() };
    assert_eq!(drag.body, 1);
    let area = drag.area.to_array().into_iter().zip([0.015, 0.015, 0.04]);
    area.for_each(|(a, b)| close(a, b * 1.1));
}

#[test]
fn tables_are_found_beside_the_block_and_stay_found() {
    let block = "<aerial version='1'><default><rotor spin='cw' diameter='1' ct='1'>\
        <table name='C_POWER' file='cp.csv'/></rotor></default><include file='more.xml'/>\
        <rotor site='nose'><table name='C_THRUST' file='../ct.csv'/></rotor></aerial>";
    let main = "<custom><text name='rustaerial' data='file:parts/a.xml'/></custom>";
    let main = format!("<mujoco>{main}{WORLD}</mujoco>");
    let more = "<x><rotor site='tail'><table name='C_THRUST' file='own.csv'/></rotor></x>";
    let files = Memory::new()
        .with("m/main.xml", main)
        .with("m/parts/a.xml", block)
        .with("m/parts/more.xml", more)
        .with("m/parts/own.csv", "0 0.1");
    let error = load(&files).unwrap_err().to_string();
    assert!(error.contains("there is no file 'm/ct.csv'"), "{error}");
    let files = files.with("m/ct.csv", "0 0.2").with("m/parts/cp.csv", "J CP\n0 0.05\n1 0.03");
    let loaded = load(&files).unwrap();
    let table = |points: &[[f64; 2]]| CoefficientSpec::Table(points.to_vec());
    let thrusts: Vec<_> =
        loaded.builder.rotors().iter().map(|rotor| rotor.thrust.clone()).collect();
    assert_eq!(thrusts, [table(&[[0.0, 0.1]]), table(&[[0.0, 0.2]])]);
    assert_eq!(loaded.builder.rotors()[0].power, table(&[[0.0, 0.05], [1.0, 0.03]]));

    // In the plain form the block is in another folder than before.
    let [plain] = &loaded.document.converted(Form::Plain)[..] else { panic!() };
    assert!(plain.text.contains("file=\"parts/cp.csv\""), "{}", plain.text);
    let plain = load(&files.clone().with("m/main.xml", plain.text.clone())).unwrap();
    assert_same(&plain, &loaded);

    // What the rotor says itself is stronger than a table of its defaults.
    let files = files.with("m/parts/a.xml", block.replace("site='nose'", "site='nose' cp='2'"));
    let loaded = load(&files).unwrap();
    assert_eq!(loaded.builder.rotors()[1].power, CoefficientSpec::Constant(2.0));
}

/// Copies of a part of the model bring their own rotors and batteries.
#[test]
fn copies_of_a_vehicle_have_their_own_rotors() {
    // Two vehicles with two arms each.
    let mass = "<inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>";
    let vehicles = format!(
        "<replicate count='2' offset='5 0 0' sep='_v'><body name='hull'><freejoint/>{mass}\
         <replicate count='2' offset='1 0 0' sep='_a'><site name='arm'/></replicate>\
         </body></replicate>"
    );
    let block = |battery: &str| {
        format!(
            "<aerial version='1'><default><rotor {ELECTRIC}</rotor></default>\
             <battery name='pack' cells='1' capacity='1' {battery}/>\
             <rotor name='r' site='arm' battery='pack'/>\
             <drag name='d' body='hull' area='1 1 1' cd='1'/></aerial>"
        )
    };
    let model = |block: &str| format!("<mujoco>{block}<worldbody>{vehicles}</worldbody></mujoco>");
    let names = |loaded: &Loaded| {
        let rotors = loaded.builder.rotors().iter().map(|rotor| {
            let RotorDrive::Motor { battery, .. } = rotor.drive else { panic!("{rotor:?}") };
            let MountSpec { body, position, .. } = rotor.place.unwrap();
            let body = loaded.model.body_number(body);
            let is_here = |site: &&Site| Some(site.body) == body && site.position == position;
            let site = loaded.scene.sites.iter().find(is_here).unwrap();
            let battery = &loaded.builder.batteries()[battery].name;
            format!("{} {} {battery}", rotor.name, site.name)
        });
        let bodies = loaded.model.drags().iter().map(|drag| drag.body);
        let bodies = bodies.map(|body| loaded.model.body_name(body).to_owned());
        rotors.chain(bodies).collect::<Vec<_>>()
    };

    let loaded = load(&Memory::new().with("m/main.xml", model(&block("body='hull'")))).unwrap();
    let expected = [
        "r_a0_v0 arm_a0_v0 pack_v0",
        "r_a1_v0 arm_a1_v0 pack_v0",
        "r_a0_v1 arm_a0_v1 pack_v1",
        "r_a1_v1 arm_a1_v1 pack_v1",
        "hull_v0",
        "hull_v1",
    ];
    assert_eq!(names(&loaded), expected);
    let loaded = load(&Memory::new().with("m/main.xml", model(&block("")))).unwrap();
    assert_eq!(loaded.model.batteries().len(), 1);

    // A model with a block, attached twice. Only the hull is taken, so the drag
    // of the other body is left out.
    let part = format!(
        "<mujoco><aerial version='1'><default><rotor {ELECTRIC}</rotor></default>\
         <battery name='pack' cells='1' capacity='1'/>\
         <rotor name='r' site='arm' battery='pack'/>\
         <drag name='d' body='rest' area='1 1 1' cd='1'/></aerial><worldbody>\
         <body name='hull'>{mass}<site name='arm'/></body><body name='rest'>{mass}</body>\
         </worldbody></mujoco>"
    );
    let main = "<mujoco><asset><model name='part' file='part.xml'/></asset><worldbody>\
        <attach model='part' body='hull' prefix='x_'/><attach model='part' body='hull' \
        prefix='y_'/></worldbody></mujoco>";
    let files = Memory::new().with("m/main.xml", main).with("m/part.xml", part);
    let loaded = load(&files).unwrap();
    assert_eq!(names(&loaded), ["x_r x_arm x_pack", "y_r y_arm y_pack"]);
}

/// What MuJoCo compiles from files that our writer made in the portable form.
#[test]
fn portable_files_are_the_same_in_mujoco() {
    compare::folder("aerial");
}

/// The stored portable files, which MuJoCo reads in `compile.py` and `saved.py`,
/// are what the writer makes. To write them again, set `UPDATE`.
#[test]
fn both_forms_can_be_converted_without_loss() {
    let folder = Path::new(CRATE).join("tests");
    for name in ["tricopter.xml", "quadrotor.xml"] {
        let path = folder.join("aerial/plain").join(name);
        let plain = load_file(&path).unwrap();
        let text = read(&path);
        let [portable] = &plain.document.converted(Form::Portable)[..] else { panic!("{name}") };
        let stored = folder.join("models/aerial").join(name);
        if std::env::var_os("UPDATE").is_some() {
            std::fs::write(&stored, &portable.text).unwrap();
        }
        assert_eq!(portable.text, read(&stored), "{name}");
        let portable = load_file(&stored).unwrap();
        assert_same(&portable, &plain);

        // Back again. Only the end of CDATA in comments had to change.
        let [back] = &portable.document.converted(Form::Plain)[..] else { panic!("{name}") };
        let back = Loader::new().load_text(&back.text, "").unwrap();
        assert_same(&back, &plain);
        let mut expected = parts(plain.document.root());
        for part in &mut expected {
            if part.starts_with("<!-- in the block") {
                *part = part.replace("]]>", "]] >");
            }
        }
        assert_eq!(parts(back.document.root()), expected);
        for comment in ["<!-- after everything -->", "<!-- Comments with -- and ]]>"] {
            assert_eq!(text.contains(comment), back.document.to_xml().contains(comment));
        }

        // Writing without a change of form keeps even the text of the block.
        let same = Loader::new().load_text(&portable.document.to_xml(), "").unwrap();
        assert_eq!(parts(same.document.root()), parts(portable.document.root()));
        assert_eq!(same.document.to_xml(), portable.document.to_xml());
        let converted = &portable.document.converted(Form::Portable)[0].text;
        assert_eq!(*converted, portable.document.to_xml());
    }
}

/// Everything in an element in one list, with all that must not be lost.
fn parts(element: Element<'_>) -> Vec<String> {
    let mut parts = Vec::new();
    let mut waiting = vec![Node::Element(element)];
    while let Some(node) = waiting.pop() {
        match node {
            Node::Element(element) => {
                let attributes: Vec<_> =
                    element.attributes().iter().map(|a| (&a.name, &a.value)).collect();
                parts.push(format!("<{} {attributes:?}", element.name()));
                parts.push("end".into());
                waiting.extend(element.nodes().collect::<Vec<_>>().into_iter().rev());
            }
            Node::Text { text, is_cdata, .. } => parts.push(format!("{is_cdata} {text}")),
            Node::Comment(text) => parts.push(format!("<!--{text}-->")),
        }
    }
    parts
}

#[test]
fn the_example_loads_and_converts() {
    let example = Loader::new().load_text(QUADROTOR, "quadrotor.xml").unwrap();
    let model = &example.model;
    assert_eq!((model.rotors().len(), model.batteries().len(), model.drags().len()), (4, 1, 1));
    assert_eq!(model.batteries()[0].capacity, 5400.0);
    assert_eq!(model.options().air_density, 1.225);
    assert!(example.warnings.is_empty(), "{}", example.warnings);
    let [plain] = &example.document.converted(Form::Plain)[..] else { panic!() };
    // The section had nothing else.
    assert!(!plain.text.contains("custom"), "{}", plain.text);
    let plain = Loader::new().load_text(&plain.text, "quadrotor.xml").unwrap();
    assert_same(&plain, &example);
    let [portable] = &plain.document.converted(Form::Portable)[..] else { panic!() };
    assert_same(&Loader::new().load_text(&portable.text, "").unwrap(), &example);
}

/// `tests/data/saved.py` lets MuJoCo load the portable files and save them again.
#[test]
fn the_block_survives_saving_in_mujoco() {
    let folder = Path::new(CRATE).join("tests");
    for name in ["tricopter.xml", "quadrotor.xml"] {
        let original = load_file(folder.join("models/aerial").join(name)).unwrap();
        let saved = load_file(folder.join("aerial/saved").join(name)).unwrap();
        let (saved, original) = (&saved.builder, &original.builder);
        assert!(original.rotors().len() > 2);
        assert_eq!(saved.rotors().len(), original.rotors().len(), "{name}");
        for (saved, original) in saved.rotors().iter().zip(original.rotors()) {
            // MuJoCo rounds the places of sites.
            assert_eq!(RotorSpec { place: original.place, ..saved.clone() }, *original, "{name}");
        }
        assert_eq!(saved.batteries(), original.batteries(), "{name}");
        assert_eq!(saved.options.place, original.options.place, "{name}");
        assert!(original.sensors().len() > 2);
        assert_eq!(saved.sensors().len(), original.sensors().len(), "{name}");
        for (saved, original) in saved.sensors().iter().zip(original.sensors()) {
            // The places of sites again.
            let target = original.target;
            assert_eq!(SensorSpec { target, ..saved.clone() }, *original, "{name}");
        }
    }
}

/// All models of the other tests, with and without an aerial block.
#[test]
fn every_model_can_be_written() {
    let mut count = 0;
    for folder in std::fs::read_dir(Path::new(CRATE).join("tests/models")).unwrap() {
        for file in std::fs::read_dir(folder.unwrap().path()).unwrap() {
            let path = file.unwrap().path();
            if path.extension().is_none_or(|extension| extension != "xml") {
                continue;
            }
            // Others tests say what is wrong with these.
            let Ok(original) = load_file(&path) else { continue };
            count += 1;
            let path = path.to_str().unwrap();
            let mut texts = vec![original.document.to_xml()];
            for form in [Form::Portable, Form::Plain] {
                texts.push(original.document.converted(form).remove(0).text);
            }
            for text in texts {
                assert_same(&Loader::new().load_text(&text, path).unwrap(), &original);
            }
        }
    }
    assert!(count > 5, "only {count} loaded");
}

/// The time must not grow with the square of the size.
#[test]
fn large_blocks_load_in_reasonable_time() {
    let start = std::time::Instant::now();
    let comments = "<!-- a -->".repeat(20_000);
    let tables = "<table name='C_THRUST' file='a'/>".repeat(20_000);
    let (mut sites, mut rotors, mut batteries) = (String::new(), String::new(), String::new());
    for i in 0..20_000 {
        write!(sites, "<site name='s{i}'/>").unwrap();
        write!(rotors, "<rotor site='s{i}' battery='b{i}'/>").unwrap();
        write!(batteries, "<battery name='b{i}' cells='1' capacity='1'/>").unwrap();
    }
    for (inside, is_good) in [(&comments, true), (&tables, false)] {
        let block = format!(
            "<aerial version='1'>{batteries}<default><rotor {ELECTRIC}{inside}</rotor></default>\
             {rotors}</aerial>"
        );
        let text = format!("<mujoco>{block}<worldbody>{sites}</worldbody></mujoco>");
        let loaded = Loader::new().with_files(&Memory::new()).load_text(&text, "");
        assert_eq!(loaded.is_ok(), is_good);
        if let Ok(loaded) = loaded {
            let drive = loaded.model.rotors()[19_999].drive;
            assert!(matches!(drive, RotorDrive::Motor { battery: 19_999, .. }), "{drive:?}");
            assert_eq!(loaded.document.converted(Form::Portable).len(), 1);
        }
    }
    let texts = "<text name='rustaerial' data='&lt;aerial version=\"1\"/&gt;'/>".repeat(20_000);
    let text = format!("<mujoco><custom>{texts}</custom></mujoco>");
    let error = Loader::new().load_text(&text, "").unwrap_err();
    assert_eq!(error.report.messages().len(), 19_999);
    let words = "1 ".repeat(1_000_000);
    assert!(
        load_block(&format!("<aerial version='1'><rotor diameter='{words}'/></aerial>")).is_err()
    );
    // About a second in a debug build.
    assert!(start.elapsed().as_secs() < 30, "{:?}", start.elapsed());
}

/// Moving a block into CDATA must not lose what its prefixes mean, wherever that
/// was said.
#[test]
fn a_moved_block_keeps_its_xml_prefixes() {
    let xsi = "xmlns:xsi='http://www.w3.org/2001/XMLSchema-instance'";
    let other = "xmlns:o='urn:o'";
    let block = |spaces: &str| {
        format!(
            "<aerial version='1' xsi:noNamespaceSchemaLocation='aerial.xsd' o:a='1' {spaces}>\
             <rotor {ROTOR} actuator='m1'/></aerial>"
        )
    };
    let file = |spaces: &str, inside: &str| {
        let unused = "xmlns:unused='urn:unused'";
        format!("<mujoco {unused} {spaces}>{inside}{WORLD}</mujoco>")
    };
    let both = format!("{xsi} {other}");
    let include = "<include file='block.xml'/>";
    let main = |text: String| Memory::new().with("m/main.xml", text);
    let part = |spaces: &str, block: &str| format!("<mujoco {spaces}>{block}</mujoco>");
    for files in [
        main(file("", &block(&both))),
        main(file(&both, &block(""))),
        main(file(xsi, &block(other))),
        // The nearer one counts.
        main(file(&format!("{xsi} xmlns:o='urn:far'"), &block(other))),
        main(file("", include)).with("m/block.xml", part(&both, &block(""))),
        main(file("", include)).with("m/block.xml", part(xsi, &block(other))),
    ] {
        let plain = load(&files).unwrap();
        let mut moved = files.clone();
        for file in plain.document.converted(Form::Portable) {
            if let Some((_, inside)) = file.text.split_once("<![CDATA[") {
                assert!(!inside.contains("urn:unused") && !inside.contains("urn:far"), "{inside}");
            }
            moved = moved.with(&file.path, file.text);
        }
        let portable = load(&moved).unwrap_or_else(|error| panic!("{error}"));
        assert_same(&portable, &plain);
        for file in portable.document.converted(Form::Plain) {
            moved = moved.with(&file.path, file.text);
        }
        assert_same(&load(&moved).unwrap(), &plain);
    }
}

/// Models that the main one attaches have blocks of their own.
#[test]
fn attached_models_are_converted_too() {
    let block = format!("<aerial version='1'><rotor {ROTOR} actuator='m1'/></aerial>");
    let attach = |file: &str| {
        format!(
            "<asset><model name='a' file='{file}'/><model name='b' file='{file}'/></asset>\
             <worldbody><attach model='a' body='hull' prefix='a_'/>\
             <attach model='b' body='hull' prefix='b_'/></worldbody>"
        )
    };
    let quad = format!("<mujoco>{block}{WORLD}</mujoco>").replace("<freejoint/>", "");
    let files = Memory::new()
        .with("m/main.xml", format!("<mujoco>{}</mujoco>", attach("parts/fleet.xml")))
        .with(
            "m/parts/fleet.xml",
            "<mujoco><asset><model name='q' file='quad.xml'/><model name='r' file='r.urdf'/>\
             </asset><worldbody><body name='hull'><attach model='q' body='hull' prefix='q_'/>\
             <attach model='r' prefix='r_'/></body></worldbody></mujoco>",
        )
        .with("m/parts/quad.xml", quad)
        .with("m/parts/r.urdf", "<robot name='r'><link name='l'/></robot>");
    let plain = load(&files).unwrap();
    assert_eq!(plain.model.rotors().len(), 2);

    let convert = |files: &Memory, form| {
        let (written, _) =
            Loader::new().with_files(files).convert_file("m/main.xml", form).unwrap();
        let paths: Vec<_> = written.iter().map(|file| file.path.clone()).collect();
        assert_eq!(paths, ["m/main.xml", "m/parts/quad.xml"]);
        let all = written.iter().fold(files.clone(), |all, file| all.with(&file.path, &*file.text));
        (all, written[1].text.clone())
    };
    let (portable, text) = convert(&files, Form::Portable);
    assert!(text.contains("<![CDATA["), "{text}");
    assert_same(&load(&portable).unwrap(), &plain);
    let (back, text) = convert(&portable, Form::Plain);
    assert!(!text.contains("<![CDATA["), "{text}");
    assert_same(&load(&back).unwrap(), &plain);
    // Nothing is left to do.
    let again = Loader::new().with_files(&portable).convert_file("m/main.xml", Form::Portable);
    assert_eq!(again.unwrap().0.len(), 1);
}

#[test]
fn an_include_that_becomes_empty_is_left_out() {
    let block = "<aerial version='1'/>";
    let text = format!("<text name='rustaerial'><![CDATA[{block}]]></text>");
    let files = Memory::new()
        .with("m/main.xml", "<mujoco><custom><include file='a.xml'/></custom></mujoco>")
        .with("m/a.xml", format!("<x><!-- a -->{text}</x>"));
    let loaded = load(&files).unwrap();
    let [main] = &loaded.document.converted(Form::Plain)[..] else { panic!() };
    assert_eq!(main.path, "m/main.xml");
    assert_eq!(main.text, "<mujoco>\n  <aerial version=\"1\"/>\n</mujoco>\n");

    let files =
        files.with("m/a.xml", format!("<!-- a --><x y='1'><text name='b' data='b'/>{text}</x>"));
    let [main, part] = &load(&files).unwrap().document.converted(Form::Plain)[..] else { panic!() };
    let expected = "<mujoco>\n  <custom>\n    <include file=\"a.xml\"/>\n  </custom>\n  \
                    <aerial version=\"1\"/>\n</mujoco>\n";
    assert_eq!(main.text, expected);
    let expected = "<!-- a -->\n<x y=\"1\">\n  <text name=\"b\" data=\"b\"/>\n</x>\n";
    assert_eq!((part.path.as_str(), part.text.as_str()), ("m/a.xml", expected));
}

#[test]
fn the_published_schema_is_that_of_the_reader() {
    let stored = read(Path::new(CRATE).join("../../schema/aerial.xsd"));
    assert_eq!(aerial_schema(), stored, "see crates/rustaerial-format/examples/schema.rs");
}

/// Insides of blocks, and whether the schema and the reader accept them.
fn insides() -> Vec<(String, bool, bool)> {
    let rotor = |inside: &str| format!("<rotor actuator='m1' ct='1' cp='1' spin='cw' {inside}");
    vec![
        ("<rotor actuator='m1'/>".into(), true, false),
        (rotor("diameter='1'/>"), true, true),
        (rotor("diameter=' +1.5E0  inch '/>"), true, true),
        (rotor("diameter='5. mm'/>"), true, true),
        (rotor("diameter='.5'/>"), true, true),
        (rotor("diameter='1e999'/>"), true, false),
        (rotor("diameter='-1'/>"), true, false),
        (rotor("diameter='1 kg'/>"), false, false),
        (rotor("diameter='1 Inch'/>"), false, false),
        (rotor("diameter='1inch'/>"), false, false),
        (rotor("diameter='1 m m'/>"), false, false),
        (rotor("diameter='1 1'/>"), false, false),
        (rotor("diameter='inf'/>"), false, false),
        (rotor("diameter='.'/>"), false, false),
        (rotor("diameter=''/>"), false, false),
        (rotor("diameter='1' command='speed' inertia='1 kg*m2'/>"), true, true),
        (rotor("diameter='1' command='Speed'/>"), false, false),
        (rotor("diameter='1' colour='red'/>"), false, false),
        (rotor("diameter='1'><motor kv='1 rad/s/V' resistance='1'/></rotor>"), true, false),
        (rotor("diameter='1'><motor time_constant='50 ms'/></rotor>"), true, true),
        (rotor("diameter='1'><motor time_constant='50 A'/></rotor>"), false, false),
        (rotor("diameter='1'><motor/></rotor>"), true, false),
        (
            rotor("diameter='1' inertia='1' battery='b'><motor kv='1' resistance='1' ")
                + "current_limit='30 A'/></rotor><battery name='b' cells='1' capacity='1'/>",
            true,
            true,
        ),
        (rotor("diameter='1'><table name='C_POWER' file='p.csv'/></rotor>"), true, true),
        (
            rotor("diameter='1'><table name='C_POWER' file='p.csv' speed='1 rpm'/></rotor>"),
            true,
            false,
        ),
        (rotor("diameter='1'><motor name='a' kv='1' resistance='1'/></rotor>"), false, false),
        (rotor("diameter='1'><battery/></rotor>"), false, false),
        (rotor("diameter='1'>a</rotor>"), false, false),
        (rotor("diameter='1'><table name='C_THRUST'/></rotor>"), false, false),
        (rotor("diameter='1'><table name='CT' file='a'/></rotor>"), false, false),
        ("<battery cells='4' capacity='1 Ah'/><!-- a -->".into(), true, true),
        ("<battery cells='0' capacity='1 Ah'/>".into(), false, false),
        ("<battery cells='1001' capacity='1 Ah'/>".into(), false, false),
        ("<battery cells='4.0' capacity='1 Ah'/>".into(), false, false),
        ("<battery cells=' +04 ' capacity='1 Ah'/>".into(), true, true),
        ("<default><battery cells='4'/></default><battery capacity='1'/>".into(), true, true),
        ("<default><battery name='a'/></default>".into(), false, false),
        ("<default><drag body='hull'/></default>".into(), false, false),
        (
            "<default><default class='a'><rotor><motor kv='1 rpm/V'/></rotor></default></default>"
                .into(),
            true,
            true,
        ),
        ("<default><rotor><motor kv='1 rpm'/></rotor></default>".into(), false, false),
        ("<default><rotor><motor kv='1'/><motor kv='1'/></rotor></default>".into(), true, false),
        ("<drag body='hull' area='1 2 3 cm2' cd='1'/>".into(), true, true),
        ("<drag body='hull' area='1 2' cd='1'/>".into(), false, false),
        ("<drag area='1 2 3' cd='1'/>".into(), false, false),
        ("<drag body='hull' area='1 2 3 4' cd='1'/>".into(), false, false),
        ("<wing/>".into(), false, false),
        ("<include file='part.xml'/>".into(), true, true),
        ("<include/>".into(), false, false),
        ("<include file='part.xml' prefix='a'/>".into(), false, false),
    ]
}

/// The schema cannot say everything, but it must never refuse what the reader
/// accepts.
#[test]
fn the_schema_and_the_reader_agree() {
    let folder = tempfile::tempdir().unwrap();
    let mut command = Command::new("xmllint");
    command.args(["--noout", "--schema"]).arg(Path::new(CRATE).join("../../schema/aerial.xsd"));
    let mut expected = Vec::new();
    let files = Memory::new()
        .with("m/part.xml", "<x><battery cells='1' capacity='1'/></x>")
        .with("m/p.csv", "0 0.1");
    let versions = [
        ("1", true),
        ("1.7", true),
        ("01", true),
        ("2", false),
        ("0", false),
        ("+1", false),
        ("", false),
    ];
    let versions = versions
        .map(|(version, is_good)| (format!("<aerial version='{version}'/>"), is_good, is_good));
    let blocks = insides().into_iter().map(|(block, schema, reader)| {
        (format!("<aerial version='1'>{block}</aerial>"), schema, reader)
    });
    let more = [
        ("<aerial/>", false, false),
        ("<aerial version='1' xmlns:o='urn:o' o:a='1'/>", true, true),
        ("<aerial version='1' xmlns='urn:o'/>", false, false),
        ("<aerial version='1' xmlns=''/>", true, true),
    ];
    let more = more.map(|(block, schema, reader)| (block.to_owned(), schema, reader));
    for (block, by_schema, by_reader) in blocks.chain(versions).chain(more) {
        let files = files.clone().with("m/main.xml", format!("<mujoco>{block}{WORLD}</mujoco>"));
        assert_eq!(load(&files).is_ok(), by_reader, "{block}");
        assert!(by_schema || !by_reader);
        let path = folder.path().join(format!("{}.xml", expected.len()));
        std::fs::write(&path, &block).unwrap();
        command.arg(&path);
        expected.push((path, by_schema, block));
    }
    compare_with_xmllint(command, expected);
}

/// Each file with whether it should fit the schema, and its text. `command` names
/// them all.
fn compare_with_xmllint(mut command: Command, expected: Vec<(PathBuf, bool, String)>) {
    // An independent program that knows schemas. CI has it on Linux.
    let output = match command.stdout(Stdio::null()).output() {
        Ok(output) => output,
        Err(error) if std::env::var_os("REQUIRE_XMLLINT").is_some() => panic!("xmllint: {error}"),
        Err(error) => {
            eprintln!("the schema was not compared with the reader, xmllint is missing: {error}");
            return;
        }
    };
    let said = String::from_utf8(output.stderr).unwrap();
    for (path, is_good, block) in expected {
        let verdict = format!(
            "{} {}",
            path.display(),
            if is_good { "validates" } else { "fails to validate" }
        );
        assert!(said.lines().any(|line| line == verdict), "{block}\n{said}");
    }
}
