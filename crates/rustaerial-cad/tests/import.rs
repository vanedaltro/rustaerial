//! From CAD files to models: numbers against closed forms, and what must be refused.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use rustaerial_cad::{
    CadError, FeatureKind, ModelFiles, Settings, Source, Suggestion, Unit, UnitChoice, UnitSource,
    Watch, draft, import, joint_at, plan, read, read_bytes, rotor_at, sensor_at, suggest,
};
use rustaerial_math::{Frame, SymMat3, Vec3};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/cad").join(name)
}

fn settings() -> Result<Settings, Box<dyn std::error::Error>> {
    Ok(Settings::from_toml(&std::fs::read_to_string(example("quadcopter.import.toml"))?)?)
}

fn assert_close(found: f64, expected: f64, tolerance: f64, what: &str) {
    let error = (found - expected).abs();
    assert!(error <= tolerance, "{what} is {found} instead of {expected}");
}

/// A block of 200 x 100 x 50 in STL as text, with one corner at the origin.
fn block() -> String {
    let corner = |n: usize| {
        let side = |bit: usize, length: i32| if n >> bit & 1 == 1 { length } else { 0 };
        format!("vertex {} {} {}", side(0, 200), side(1, 100), side(2, 50))
    };
    let sides =
        [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let mut text = String::from("solid block\n");
    for [a, b, c, d] in sides {
        for [a, b, c] in [[a, b, c], [a, c, d]] {
            let _ = write!(text, "facet normal 0 0 0\nouter loop\n");
            let _ =
                write!(text, "{}\n{}\n{}\nendloop\nendfacet\n", corner(a), corner(b), corner(c));
        }
    }
    text + "endsolid block\n"
}

fn in_unit(length: Unit) -> Settings {
    let unit = UnitChoice { length, confirmed: true, reason: String::new() };
    Settings { unit: Some(unit), ..Settings::default() }
}

fn refused(name: &str, bytes: &[u8], settings: &Settings) -> CadError {
    read_bytes(name, bytes, settings, &Watch::default()).expect_err(name)
}

#[test]
fn a_step_assembly_has_its_parts() -> TestResult {
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    assert_eq!(assembly.unit, UnitSource::File);
    assert!(assembly.notes.is_empty(), "{:?}", assembly.notes);
    assert_eq!(assembly.parts.len(), 11);
    assert_eq!(assembly.shapes.len(), 5, "copies share a shape");

    // In mm3, as `make_quadcopter.py --volumes` prints them for the frame and propeller.
    // The motor is two cylinders.
    let motor = PI * (14.0_f64.powi(2) * 16.0 + 2.5_f64.powi(2) * 14.0);
    let expected = [
        ("frame", 51_768.212_482_427_894),
        ("battery", 75.0 * 36.0 * 30.0),
        ("motor rear left", motor),
        ("propeller rear left", 3_037.187_478_097_940_6),
    ];
    for (path, volume) in expected {
        let index = assembly.find(path).ok_or(path)?;
        let found = assembly.shape_of(index).and_then(|shape| shape.volume).ok_or(path)?;
        assert_close(found.mass * 1e9 / volume, 1.0, 1e-8, path);
    }
    let motor = assembly.find("motor rear left").ok_or("no motor")?;
    let place = assembly.parts[motor].frame.position;
    assert!((place - Vec3::new(-0.08, 0.08, 0.004)).norm() < 1e-12);
    let color = assembly.shape_of(motor).and_then(|shape| shape.color).ok_or("no colour")?;
    assert_close(color[0], 0.7, 1e-6, "red");
    let features = &assembly.parts[motor].features;
    assert!(features.iter().any(|feature| matches!(feature.kind, FeatureKind::Pin)));
    assert_eq!(assembly.joints.len(), 4, "each propeller sits on a shaft");
    Ok(())
}

#[test]
fn the_example_becomes_a_model() -> TestResult {
    let import = import(example("quadcopter.step"), &settings()?, &Watch::default())?;
    // Four motors, four propellers, the battery, and the frame by its density.
    let frame = 1600.0 * 51_768.212_482_427_894e-9;
    let mass = 4.0 * 0.032 + 4.0 * 0.004 + 0.19 + frame;
    let body = &import.plan.bodies[0].mass;
    assert_close(body.mass, mass, 1e-9, "the mass");

    // The heights of the centres above the bottom of the frame, in mm.
    let (bell, shaft) = (14.0_f64.powi(2) * 16.0, 2.5_f64.powi(2) * 14.0);
    let motor = 4.0 + (bell * 8.0 + shaft * 23.0) / (bell + shaft);
    let height = (0.128 * motor + 0.016 * 25.0 + 0.19 * 19.0 + frame * 2.0) / mass;
    assert_close(body.center.z * 1e3, height, 1e-6, "the height of the centre");
    assert!(body.center.x.abs() < 1e-9 && body.center.y.abs() < 1e-9);

    let folder = tempfile::tempdir()?;
    let model = import.files.save(folder.path(), false)?;
    let loaded = rustaerial_format::load_file(&model)?;
    let text = std::fs::read_to_string(&model)?;
    assert_eq!(text, import.files.model());
    assert!(!text.contains('\\') && !text.contains(&*folder.path().to_string_lossy()));
    assert_close(loaded.model.bodies().iter().map(|body| body.mass.mass).sum(), mass, 1e-8, "it");

    // Nothing is replaced without being asked, also if only a mesh is left.
    let error = import.files.save(folder.path(), false).expect_err("it is there");
    assert!(error.to_string().contains("is already there"), "{error}");
    std::fs::remove_file(&model)?;
    assert!(import.files.save(folder.path(), false).is_err());
    assert!(!model.exists());
    import.files.save(folder.path(), true)?;
    Ok(())
}

#[test]
fn an_unknown_surface_is_named_with_its_part() -> TestResult {
    let step = std::fs::read_to_string(example("quadcopter.step"))?;
    let changed = step.replacen("CYLINDRICAL_SURFACE", "WAVY_SURFACE", 1);
    let error = refused("a.step", changed.as_bytes(), &Settings::default()).to_string();
    assert!(error.starts_with("a.step: ") && error.contains("part `frame`"), "{error}");
    assert!(error.contains("surface #") && error.contains("WAVY_SURFACE"), "{error}");
    Ok(())
}

#[test]
fn a_part_that_is_there_twice_is_noted() -> TestResult {
    // The second motor where the first one is, as a wrong copy in a CAD program.
    let step = std::fs::read_to_string(example("quadcopter.step"))?;
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    let own = "CARTESIAN_POINT('',(-80.0,80.0,4.0))";
    // The first one with these numbers is a corner of the frame.
    let (before, after) = step.rsplit_once(own).ok_or("the place is not there")?;
    let changed = format!("{before}CARTESIAN_POINT('',(80.0,80.0,4.0)){after}");
    let twice = read_bytes("a.step", changed.as_bytes(), &Settings::default(), &Watch::default())?;
    assert_eq!(twice.parts.len(), assembly.parts.len());
    let [note] = &*twice.notes else { return Err(format!("{:?}", twice.notes).into()) };
    assert!(note.text.contains("mass counts twice"), "{note}");
    assert!(note.part.as_ref().is_some_and(|part| part.starts_with("motor")), "{note}");
    Ok(())
}

/// Two motors that tilt together with their propellers, on an arm that folds.
const JOINTS: &str = r#"
[[joint]]
name = "tilt"
kind = "hinge"
parts = ["propeller front left", "motor front left"]
position = [0.08, 0.08, 0.004]
axis = [0, 2, 0]
range = [-0.5, 1.5]

[[joint]]
name = "fold"
kind = "slide"
parts = ["motor front left", "propeller front left", "motor rear left"]
position = [0, 0.05, 0]
axis = [1, 0, 0]
"#;

#[test]
fn joints_make_bodies() -> TestResult {
    let mut settings = settings()?;
    let still = import(example("quadcopter.step"), &settings, &Watch::default())?.plan;
    settings.joints = Settings::from_toml(JOINTS)?.joints;
    // The front of the vehicle is to the left of the drawing.
    settings.axes = Settings::from_toml("axes = { front = \"+y\" }")?.axes;
    let import = import(example("quadcopter.step"), &settings, &Watch::default())?;
    let plan = &import.plan;
    let tree: Vec<_> = plan.bodies.iter().map(|own| (&*own.name, own.parent)).collect();
    assert_eq!(tree, [("quadcopter", None), ("fold", Some(0)), ("tilt", Some(1))]);
    assert_close(plan.mass(), still.mass(), 1e-12, "the mass");
    assert_close(plan.bodies[2].mass.mass, 0.036, 1e-12, "a motor and its propeller");
    assert_close(plan.bodies[1].mass.mass, 0.032, 1e-12, "the other motor");
    // In the vehicle, x is y of the drawing, and y is -x.
    assert!((plan.bodies[2].origin - Vec3::new(0.08, -0.08, 0.004)).norm() < 1e-15);
    let joint = plan.bodies[2].joint.as_ref().ok_or("no joint")?;
    assert!((Vec3::from_array(joint.axis) - Vec3::new(1.0, 0.0, 0.0)).norm() < 1e-15);
    assert_eq!(plan.bodies[2].rotors.len(), 1, "it moves with its rotor");
    assert_eq!(plan.bodies[0].rotors.len(), 3);

    // All together they weigh and turn as the vehicle without joints.
    let whole = plan.bodies.iter().fold(rustaerial_cad::Mass::default(), |sum, body| {
        let place = Frame { position: body.origin, ..Frame::IDENTITY };
        sum.joined(&body.mass.placed(&place))
    });
    let one = still.bodies[0].mass;
    assert!((whole.center.z - one.center.z).abs() < 1e-12);
    assert_close(whole.inertia.xx, one.inertia.yy, 1e-14, "xx");
    assert_close(whole.inertia.yy, one.inertia.xx, 1e-14, "yy");
    assert_close(whole.inertia.zz, one.inertia.zz, 1e-14, "zz");

    // The model says the same: two joints, and the rotor on the last body.
    let folder = tempfile::tempdir()?;
    let loaded = rustaerial_format::load_file(import.files.save(folder.path(), false)?)?;
    let mass: f64 = loaded.model.bodies().iter().map(|body| body.mass.mass).sum();
    assert_close(mass, still.mass(), 1e-8, "the mass");
    let text = import.files.model();
    assert!(
        text.contains("<joint name=\"tilt\" type=\"hinge\" axis=\"1 0 0\" range=\"-0.5 1.5\"/>")
    );
    assert!(text.contains("<body name=\"tilt\" pos=\"0.03 -0.08 0.004\">"), "{text}");
    Ok(())
}

#[test]
fn impossible_joints_are_refused() -> TestResult {
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    let refused = |change: [&str; 2], expected: &str| {
        assert!(JOINTS.contains(change[0]));
        let settings = Settings::from_toml(&JOINTS.replace(change[0], change[1])).expect(expected);
        let error = plan(&assembly, &settings).expect_err(expected).to_string();
        assert!(error.contains(expected), "{error}");
    };
    refused([", \"motor front left\"]", ", \"battery\"]"], "move some of the same parts");
    refused([", \"motor rear left\"]", "]"], "move all the same parts");
    refused(["\"motor rear left\"", "\"wing\""], "no part 'wing'");
    refused(["\"motor rear left\"", "\"quadcopter\""], "no main body");
    refused(["\"propeller front left\", \"motor front left\"]", "]"], "nothing with a mass");
    let ignored = format!("{JOINTS}\n[[rotor]]\nname = \"a\"\npart = \"wing\"\n");
    let rotor = "position = [0, 0, 0]\naxis = [0, 0, 1]\nspin = \"cw\"\ndiameter = 0.1";
    let settings = Settings::from_toml(&format!("{ignored}{rotor}"))?;
    let error = plan(&assembly, &settings).expect_err("no wing").to_string();
    assert!(error.contains("no part 'wing', on which"), "{error}");
    Ok(())
}

#[test]
fn a_strange_size_is_noted() -> TestResult {
    let note = |unit| -> Result<String, Box<dyn std::error::Error>> {
        let settings = in_unit(unit);
        let read = read_bytes("a.stl", block().as_bytes(), &settings, &Watch::default())?;
        let notes = plan(&read, &settings)?.notes;
        Ok(notes.iter().map(ToString::to_string).collect::<Vec<_>>().join("\n"))
    };
    assert!(note(Unit::Metre)?.contains("200 m x 100 m x 50 m, which is unusual"));
    assert!(!note(Unit::Millimetre)?.contains("unusual"));
    Ok(())
}

#[test]
fn a_second_import_gives_the_same() -> TestResult {
    let first = settings()?;
    let second = Settings::from_toml(&first.to_toml()?)?;
    assert_eq!(first, second);
    let run = |settings| import(example("quadcopter.step"), settings, &Watch::default());
    assert_eq!(run(&first)?.files, run(&second)?.files);
    Ok(())
}

/// Makes the model of a source and saves it with its settings.
fn run(source: &Source, folder: &Path, replace: bool) -> Result<ModelFiles, CadError> {
    let made = import(&source.path, &source.settings, &Watch::default())?;
    let files = made.files.with_settings(&source.settings, &source.path, folder)?;
    files.save(folder, replace)?;
    Ok(files)
}

#[test]
fn saved_settings_repeat_the_import() -> TestResult {
    let folder = tempfile::tempdir()?;
    let cad = folder.path().join("drawings/quad copter.step");
    std::fs::create_dir(folder.path().join("drawings"))?;
    std::fs::copy(example("quadcopter.step"), &cad)?;
    let mut first = Source::open(&cad)?;
    assert_eq!(first.settings, Settings::default());
    let assembly = read(&cad, &first.settings, &Watch::default())?;
    assert!(plan(&assembly, &first.settings)?.rotors.is_empty(), "nobody agreed yet");
    first.settings.accept(&assembly);
    assert!(suggest(&assembly, &first.settings).is_empty(), "nothing is left to say");
    let models = folder.path().join("models/new");
    let files = run(&first, &models, false)?;

    // The settings are beside the model and name the CAD file as seen from there.
    let path = models.join("quad_copter.import.toml");
    let second = Source::open(&path)?;
    assert_eq!(second.settings.file, "../../drawings/quad copter.step");
    assert_eq!(second.path.canonicalize()?, cad.canonicalize()?);
    assert_eq!(run(&second, &folder.path().join("again/new"), false)?, files);

    // Settings that say the same stay as they are, with the comments in them.
    let text = format!("# mine\n{}", std::fs::read_to_string(&path)?);
    std::fs::write(&path, &text)?;
    assert_eq!(files.existing(&models).len(), files.files.len() - 1);
    run(&second, &models, true)?;
    assert_eq!(std::fs::read_to_string(&path)?, text);
    let mut other = second.clone();
    other.settings.mass.weighed = Some(0.5);
    assert!(run(&other, &models, false).is_err());
    run(&other, &models, true)?;
    assert_eq!(Source::open(&path)?.settings.mass.weighed, Some(0.5));
    Ok(())
}

#[test]
fn settings_that_cannot_be_opened_are_named() -> TestResult {
    let folder = tempfile::tempdir()?;
    let path = folder.path().join("a.import.toml");
    let refused = |text: &[u8]| {
        std::fs::write(&path, text).expect("a file");
        let error = Source::open(&path).expect_err("wrong").to_string();
        assert!(error.starts_with(&path.display().to_string()), "{error}");
        error
    };
    assert!(refused(b"name = \"a\"").contains("does not name the CAD file"));
    assert!(refused(b"file = 3").contains("line 1"));
    assert!(refused(b"\xff").contains("UTF-8"));
    assert!(Source::open(folder.path().join("none.toml")).is_err());
    Ok(())
}

#[test]
fn a_draft_has_the_mass_of_the_plan() -> TestResult {
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    let settings = settings()?;
    let [quick, whole] = [draft(&assembly, &settings)?, plan(&assembly, &settings)?];
    assert_eq!(quick.bodies[0].mass, whole.bodies[0].mass);
    assert_eq!(quick.rotors, whole.rotors);
    assert!(quick.bodies[0].drag.is_none() && whole.bodies[0].drag.is_some());
    Ok(())
}

#[test]
fn an_uneven_load_is_noted() -> TestResult {
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    let mut settings = settings()?;
    let even = draft(&assembly, &settings)?;
    let [front, left] = even.balance().ok_or("no rotors")?;
    assert!(front.abs() < 1e-9 && left.abs() < 1e-9);
    assert!(!even.notes.iter().any(|note| note.text.contains("unequal")));
    // One motor of 0.4 kg at (-80, 80) mm more, against the rest around the middle.
    let motor = settings.parts.iter_mut().find(|part| part.path == "motor rear left");
    motor.ok_or("no motor")?.mass = Some(0.432);
    let uneven = draft(&assembly, &settings)?;
    let way = 0.08 * 0.4 / uneven.mass();
    let [front, left] = uneven.balance().ok_or("no rotors")?;
    assert_close(front, -way, 1e-9, "the way to the front");
    assert_close(left, way, 1e-9, "the way to the left");
    let note = uneven.notes.iter().find(|note| note.text.contains("unequal")).ok_or("no note")?;
    assert!(note.text.contains("mm behind") && note.text.contains("mm to the left"), "{note}");
    Ok(())
}

/// A model whose shapes would lie where the drawing is replaced it, when it was allowed to
/// replace files.
#[test]
fn a_model_never_replaces_its_drawing() -> TestResult {
    let folder = tempfile::tempdir()?;
    std::fs::create_dir(folder.path().join("body_meshes"))?;
    let cad = folder.path().join("body_meshes/body.stl");
    std::fs::write(&cad, block())?;
    let source = Source { settings: in_unit(Unit::Millimetre), ..Source::open(&cad)? };
    let error = run(&source, folder.path(), true).expect_err("it is the drawing").to_string();
    assert!(error.contains("is the drawing itself"), "{error}");
    assert_eq!(std::fs::read_to_string(&cad)?, block());
    assert!(!folder.path().join("body.xml").exists());
    // Elsewhere it is no problem.
    run(&source, &folder.path().join("new"), true)?;
    assert_eq!(std::fs::read_to_string(&cad)?, block());
    Ok(())
}

/// The name of the file stands in a comment of the model.
#[test]
fn any_name_of_a_file_gives_a_model_that_loads() -> TestResult {
    let settings = in_unit(Unit::Millimetre);
    for name in ["a---b.stl", "a--.stl", "-->.stl", "a]]>b.stl", "esc\u{1b}x.stl", "\u{ffff}.stl"] {
        let assembly = read_bytes(name, block().as_bytes(), &settings, &Watch::default())?;
        let folder = tempfile::tempdir()?;
        let path = plan(&assembly, &settings)?.files()?.save(folder.path(), false)?;
        let loaded = rustaerial_format::load_file(path);
        assert!(loaded.is_ok(), "{name:?}: {:?}", loaded.err());
    }
    Ok(())
}

/// In the wrong unit a drone is as small as dust. The model could not be loaded, and the message
/// spoke only of an inertia.
#[test]
fn a_vehicle_that_is_too_small_is_refused_with_its_size() -> TestResult {
    let settings = Settings::from_toml("unit = { length = \"mm\" }")?;
    // It was in metres: 0.2 m x 0.1 m x 0.05 m.
    let text: Vec<String> = block()
        .lines()
        .map(|line| match line.strip_prefix("vertex ") {
            Some(corner) => {
                let sides = corner.split(' ').map(|own| own.parse::<f64>().unwrap_or(0.0) / 1e3);
                sides.fold(String::from("vertex"), |line, own| format!("{line} {own}"))
            }
            None => line.to_owned(),
        })
        .collect();
    let assembly = read_bytes("a.stl", text.join("\n").as_bytes(), &settings, &Watch::default())?;
    for error in [draft(&assembly, &settings).err(), plan(&assembly, &settings).err()] {
        let error = error.ok_or("it is too small")?.to_string();
        assert!(error.contains("too small and light"), "{error}");
        assert!(error.contains("0.0002 m x 0.0001 m x 0.00005 m"), "{error}");
        assert!(error.contains("'unit'"), "{error}");
    }
    Ok(())
}

/// The scenario of the specification. That the distance is right is tested in `geometry.rs`.
#[test]
fn a_frame_has_at_most_so_many_pieces() -> TestResult {
    let mut settings = settings()?;
    // Sixteen pieces cannot follow the round corners of the frame so closely.
    (settings.collision.pieces, settings.collision.error) = (16, 0.000_01);
    let assembly = read(example("quadcopter.step"), &settings, &Watch::default())?;
    let plan = plan(&assembly, &settings)?;
    let frame = plan.bodies[0].looks.iter().find(|look| look.name == "frame").ok_or("no frame")?;
    let count = frame.collision.pieces.len();
    assert!(count > 1 && count <= 16, "{count}");
    let error = frame.collision.error.ok_or("no error")?;
    assert!(error > 0.000_01 && error < 0.003, "{error}");
    let note = plan.notes.iter().find(|note| note.text.contains("more than the 0.01 mm"));
    assert!(note.is_some(), "{:?}", plan.notes);

    // More pieces can only help if all that were allowed are used.
    for allowed in [2, 16, 64] {
        let mut settings = self::settings()?;
        settings.collision.pieces = allowed;
        let plan = rustaerial_cad::plan(&assembly, &settings)?;
        let looks = &plan.bodies[0].looks;
        let frame = looks.iter().find(|look| look.name == "frame").ok_or("no frame")?;
        let note = plan.notes.iter().find(|note| note.text.contains("'frame' are up to"));
        let note = note.ok_or("a hole of 3 mm is filled")?;
        let can_help = note.text.contains("more 'pieces' may bring them nearer");
        assert_eq!(can_help, frame.collision.pieces.len() == allowed, "{note}");
    }
    Ok(())
}

/// More shapes than an engine takes are never made, however many parts a file has.
#[test]
fn a_vehicle_with_many_parts_has_few_shapes_for_contact() -> TestResult {
    for (count, expected, says) in [
        (300_usize, 300_usize, "has at most 6 shapes"),
        (2100, 2048, "the smallest parts touch nothing"),
    ] {
        let mut text = String::new();
        for number in 0..count {
            #[allow(clippy::cast_precision_loss, reason = "a small number")]
            let (x, side) = (number as f64 * 0.002, 0.001 + number as f64 * 1e-7);
            writeln!(text, "o block{number}")?;
            for corner in 0..8 {
                let at = |bit: usize| if corner >> bit & 1 == 1 { side } else { 0.0 };
                writeln!(text, "v {} {} {}", x + at(0), at(1), at(2))?;
            }
            for face in ["1 3 4 2", "5 6 8 7", "1 2 6 5", "3 7 8 4", "1 5 7 3", "2 4 8 6"] {
                let corners = face.split(' ').map(str::parse::<usize>);
                let corners: Vec<usize> = corners.collect::<Result<_, _>>()?;
                let corners = corners.iter().map(|corner| (corner + 8 * number).to_string());
                writeln!(text, "f {}", corners.collect::<Vec<_>>().join(" "))?;
            }
        }
        let settings = in_unit(Unit::Metre);
        let assembly = read_bytes("blocks.obj", text.as_bytes(), &settings, &Watch::default())?;
        let plan = plan(&assembly, &settings)?;
        let looks = &plan.bodies[0].looks;
        assert_eq!(looks.len(), count);
        let pieces: usize = looks.iter().map(|look| look.collision.pieces.len()).sum();
        assert_eq!(pieces, expected);
        // The first are the smallest.
        assert_eq!(looks[0].collision.pieces.is_empty(), expected < count);
        assert!(plan.notes.iter().any(|note| note.text.contains(says)), "{:?}", plan.notes);
        plan.files()?;
    }
    Ok(())
}

#[test]
fn things_can_be_put_at_a_part() -> TestResult {
    let mut settings = Settings::default();
    let assembly = read(example("quadcopter.step"), &settings, &Watch::default())?;
    let part = |path| assembly.find(path).ok_or(path);
    let near = |a: [f64; 3], b: [f64; 3]| {
        assert!((Vec3::from_array(a) - Vec3::from_array(b)).norm() < 1e-4, "{a:?} {b:?}");
    };
    let rotor = rotor_at(&assembly, part("propeller front left")?, &settings).ok_or("none")?;
    near(rotor.position, [0.08, 0.08, 0.025]);
    near(rotor.axis, [0.0, 0.0, 1.0]);
    assert_close(rotor.diameter, 0.127, 1e-4, "the diameter");
    assert_eq!((&*rotor.name, rotor.confirmed), ("rotor_1", true));
    settings.rotors.push(rotor);
    let motor = rotor_at(&assembly, part("motor rear left")?, &settings).ok_or("none")?;
    assert_eq!(motor.name, "rotor_2");
    near([motor.position[0], motor.position[1], 0.0], [-0.08, 0.08, 0.0]);

    // The bell of the motor is its largest pin.
    let joint = joint_at(&assembly, part("motor rear left")?, &settings).ok_or("none")?;
    near([joint.position[0], joint.position[1], 0.0], [-0.08, 0.08, 0.0]);
    assert_close(joint.axis[2].abs(), 1.0, 1e-9, "the axis");
    let sensor = sensor_at(&assembly, part("battery")?, &settings).ok_or("none")?;
    near(sensor.position, [0.0, 0.0, 0.019]);
    assert!(rotor_at(&assembly, 99, &settings).is_none());
    Ok(())
}

#[test]
fn a_motor_needs_a_battery_and_an_inertia() -> TestResult {
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    let mut settings = settings()?;
    for rotor in &mut settings.rotors {
        rotor.inertia = None;
    }
    let found = draft(&assembly, &settings)?;
    // `make_quadcopter.py --volumes` prints both integrals. The propeller weighs 4 g.
    let expected = 0.004 * 3_393_185.491_099_066 / 3_037.187_478_097_940_6 * 1e-6;
    for rotor in &found.rotors {
        let inertia = rotor.inertia.ok_or("no inertia")?;
        // Three digits are kept.
        assert_close(inertia / expected, 1.0, 2e-3, "the inertia");
    }
    assert!(found.notes.iter().any(|note| note.text.contains("propeller alone")));

    settings.parts.retain(|part| part.path != "propeller rear left");
    let error = draft(&assembly, &settings).expect_err("no propeller").to_string();
    assert!(error.contains("'rear_left' has no 'inertia'"), "{error}");
    settings.battery = None;
    let error = draft(&assembly, &settings).expect_err("no battery").to_string();
    assert!(error.contains("needs a 'battery'"), "{error}");
    Ok(())
}

#[test]
fn a_weighed_mass_changes_only_what_was_guessed() -> TestResult {
    let mut settings = settings()?;
    settings.mass.weighed = Some(0.45);
    let import = import(example("quadcopter.step"), &settings, &Watch::default())?;
    assert_close(import.plan.mass(), 0.45, 1e-12, "the mass");

    settings.mass.weighed = Some(0.3);
    let assembly = read(example("quadcopter.step"), &settings, &Watch::default())?;
    let error = plan(&assembly, &settings).expect_err("the parts weigh more");
    assert!(error.to_string().contains("only 0.3 kg"), "{error}");
    Ok(())
}

#[test]
fn an_stl_file_needs_a_unit() -> TestResult {
    let folder = tempfile::tempdir()?;
    let path = folder.path().join("block.stl");
    std::fs::write(&path, block())?;
    let mut settings = Settings::default();
    let assembly = read(&path, &settings, &Watch::default())?;
    let found = suggest(&assembly, &settings);
    let [guess @ Suggestion::Unit(_)] = &*found else { return Err("no unit".into()) };
    assert!(guess.reason().contains("200 mm x 100 mm x 50 mm"), "{}", guess.reason());

    // A guess alone has no effect.
    assert!(settings.add(guess.clone()) && !settings.add(guess.clone()));
    let error = import(&path, &settings, &Watch::default()).expect_err("nobody agreed");
    assert!(error.to_string().contains("does not say its unit"), "{error}");
    settings.unit.as_mut().ok_or("no unit")?.confirmed = true;
    settings.mass.density = Some(1000.0);

    // A block of water with a litre. Its corners are exact in mm.
    let import = import(&path, &settings, &Watch::default())?;
    let own = &import.plan.bodies[0].mass;
    assert_close(own.mass, 1.0, 1e-12, "the mass");
    assert!((own.center - Vec3::new(0.1, 0.05, 0.025)).norm() < 1e-12);
    assert_close(own.inertia.xx, (0.1_f64.powi(2) + 0.05_f64.powi(2)) / 12.0, 1e-14, "xx");
    assert_close(own.inertia.yy, (0.2_f64.powi(2) + 0.05_f64.powi(2)) / 12.0, 1e-14, "yy");
    assert_close(own.inertia.zz, (0.2_f64.powi(2) + 0.1_f64.powi(2)) / 12.0, 1e-14, "zz");
    let model = import.files.save(folder.path().join("model"), false)?;
    rustaerial_format::load_file(model)?;
    Ok(())
}

#[test]
fn an_open_mesh_has_no_volume() -> TestResult {
    let whole = block();
    let end = whole.rfind("facet normal").ok_or("no facet")?;
    let settings = in_unit(Unit::Millimetre);
    let read = read_bytes("shell.stl", &whole.as_bytes()[..end], &settings, &Watch::default())?;
    assert_eq!(read.shapes[0].volume, None);
    assert_eq!(read.notes[0].part.as_deref(), Some("shell"));
    let error = plan(&read, &settings).expect_err("it has no mass");
    assert!(error.to_string().contains("no part has a known volume"), "{error}");
    Ok(())
}

#[test]
fn broken_files_are_refused() -> TestResult {
    let step = std::fs::read(example("quadcopter.step"))?;
    let known = in_unit(Unit::Millimetre);
    let mut huge = b"huge".to_vec();
    huge.resize(80, 0);
    huge.extend(u32::MAX.to_le_bytes());
    let infinite = block().replace("200", "1e999");
    let cases: [(&str, &[u8]); 8] = [
        ("empty.step", b""),
        ("text.step", b"hello"),
        ("half.step", &step[..step.len() / 2]),
        ("empty.stl", b""),
        ("huge.stl", &huge),
        ("infinite.stl", infinite.as_bytes()),
        ("part.sldprt", b"x"),
        ("folder.d/none", b"x"),
    ];
    for (name, bytes) in cases {
        let error = refused(name, bytes, &known).to_string();
        assert!(error.starts_with(&format!("{name}: ")), "{error}");
    }

    // Damage in the middle ends in an error or a note, but never in a panic.
    for place in (0..step.len()).step_by(step.len() / 60) {
        let mut damaged = step.clone();
        damaged[place] = b'9';
        let _ = read_bytes("damaged.step", &damaged, &known, &Watch::default());
    }
    Ok(())
}

#[test]
fn limits_and_cancelling_stop_the_reader() -> TestResult {
    let step = std::fs::read(example("quadcopter.step"))?;
    let with = |change: fn(&mut Settings)| {
        let mut settings = Settings::default();
        change(&mut settings);
        refused("quadcopter.step", &step, &settings).to_string()
    };
    assert!(with(|own| own.limits.bytes = 1000).contains("1000 bytes"));
    assert!(with(|own| own.limits.parts = 5).contains("parts"));
    assert!(with(|own| own.limits.triangles = 100).contains("triangles"));

    let watch = Watch::default();
    watch.cancel();
    let error = read_bytes("quadcopter.step", &step, &Settings::default(), &watch);
    assert!(error.expect_err("it was cancelled").to_string().contains("cancelled"));
    Ok(())
}

#[test]
fn settings_that_do_not_fit_are_refused() -> TestResult {
    let assembly = read(example("quadcopter.step"), &Settings::default(), &Watch::default())?;
    let refused = |text: &str| {
        let settings = match Settings::from_toml(text) {
            Ok(settings) => settings,
            Err(error) => return error.to_string(),
        };
        plan(&assembly, &settings).expect_err(text).to_string()
    };
    assert!(refused("[[part]]\npath = \"wing\"\nmass = 1").contains("no part 'wing'"));
    assert!(refused("[mass]\nweighed = -1").contains("'weighed'"));
    assert!(refused("[mass]\nweighed = nan").contains("'weighed'"));
    assert!(
        refused("[axes]\nup = \"+x\"\nfront = \"-x\"\norigin = [0, 0, 0]").contains("same line")
    );
    assert!(refused("[drag]\narea = [1, 1, -1]\ncd = 1").contains("drag"));
    Ok(())
}

/// The lines of a model without the shapes for contact. Where several fit equally well,
/// computers can choose others. Numbers and texts are apart.
fn compared(model: &str) -> (Vec<f64>, String) {
    let (mut numbers, mut texts) = (Vec::new(), String::new());
    for line in model.lines().filter(|line| !line.contains("touch")) {
        for word in line.split_inclusive([' ', '"']) {
            match word.trim_end_matches([' ', '"']).parse() {
                Ok(number) => numbers.push(number),
                Err(_) => texts += word,
            }
        }
        texts.push('\n');
    }
    (numbers, texts)
}

/// `tests/data/hanging.py` loads the stored model in MuJoCo.
#[test]
fn mujoco_has_the_same_masses() -> TestResult {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let source = Source::open(data.join("hanging.import.toml"))?;
    let made = import(&source.path, &source.settings, &Watch::default())?;

    // The stored model is what comes out today.
    let stored = std::fs::read_to_string(data.join("hanging.xml"))?;
    let [(old, old_text), (new, new_text)] = [&*stored, made.files.model()].map(compared);
    assert_eq!(new_text, old_text);
    assert_eq!(new.len(), old.len());
    for (new, old) in new.iter().zip(old) {
        // The file has nine digits, and the last one can be rounded to either side.
        assert_close(*new, old, 2e-9 * old.abs() + 1e-15, "a number");
    }

    let mujoco = std::fs::read_to_string(data.join("hanging.json"))?;
    let mujoco: serde_json::Value = serde_json::from_str(&mujoco)?;
    let loaded = rustaerial_format::load_file(data.join("hanging.xml"))?.model;
    for name in ["hanging", "hook"] {
        let number = loaded.body_named(name).ok_or(name)?;
        let own = &loaded.bodies()[number].mass;
        let expected = &mujoco["bodies"][name];
        assert_close(own.mass, expected["mass"].as_f64().ok_or("no mass")?, 1e-15, "the mass");
        let inertia = SymMat3::diagonal(own.principal).rotated(own.attitude.to_matrix());
        let SymMat3 { xx, yy, zz, xy, xz, yz } = inertia;
        let own =
            [("center", own.center.to_array().to_vec()), ("inertia", vec![xx, yy, zz, xy, xz, yz])];
        for (key, own) in own {
            let expected: Vec<f64> = serde_json::from_value(expected[key].clone())?;
            assert_eq!(own.len(), expected.len());
            for (own, expected) in own.iter().zip(expected) {
                // Both find the main axes and go back, with some 1e-16 of the largest.
                assert_close(*own, expected, 1e-16, key);
            }
        }
    }
    Ok(())
}
