//! Copies and mesh files that are damaged or made to do harm.

use std::fmt::Write as _;

use rustaerial_format::{LoadError, Loaded, Loader, Memory};

fn load(files: &Memory) -> Result<Loaded, LoadError> {
    Loader::new().with_files(files).load_file("main.xml")
}

fn error(files: &Memory) -> String {
    load(files).unwrap_err().to_string()
}

/// MuJoCo does not end with these.
#[test]
fn copies_have_a_limit() {
    let start = std::time::Instant::now();
    let limit = "the model has more than 1000000 elements";
    let nested = |count: usize, depth: usize| {
        let open = format!("<replicate count='{count}'>").repeat(depth);
        let close = "</replicate>".repeat(depth);
        format!("<mujoco><worldbody>{open}<site/>{close}</worldbody></mujoco>")
    };
    for (count, depth) in [(i32::MAX as usize, 1), (1000, 10)] {
        let files = Memory::new().with("main.xml", nested(count, depth));
        assert!(error(&files).contains(limit));
    }
    // Each level makes the names longer.
    let files = Memory::new().with("main.xml", nested(2, 400));
    assert!(error(&files).contains("have more than 100000000 letters"));
    assert!(load(&Memory::new().with("main.xml", nested(1, 400))).is_ok());

    // Each model has the next one twice.
    let mut files = Memory::new();
    for model in 0..45 {
        let name = if model == 0 { "main.xml".into() } else { format!("{model}.xml") };
        let next = model + 1;
        let text = format!(
            "<mujoco><asset><model name='m' file='{next}.xml'/></asset><worldbody>\
             <attach model='m' prefix='a'/><attach model='m' prefix='b'/></worldbody></mujoco>"
        );
        files = files.with(&name, text);
    }
    files = files.with("45.xml", "<mujoco><worldbody><site name='s'/></worldbody></mujoco>");
    assert!(error(&files).contains(limit));
    assert!(start.elapsed().as_secs() < 60, "{:?}", start.elapsed());
}

/// MuJoCo ends with a memory error for the first of these.
#[test]
fn models_cannot_attach_themselves() {
    let attach = |file: &str| {
        format!(
            "<mujoco><asset><model name='m' file='{file}'/></asset>\
             <worldbody><attach model='m' prefix='a'/></worldbody></mujoco>"
        )
    };
    let itself = Memory::new().with("main.xml", attach("main.xml"));
    assert_eq!(
        error(&itself),
        "main.xml:1:32: error: <model>: the model 'main.xml' is attached to itself"
    );
    let each_other =
        Memory::new().with("main.xml", attach("b.xml")).with("b.xml", attach("main.xml"));
    assert!(error(&each_other).contains("b.xml:1:32: error"));

    let mut chain = Memory::new().with("main.xml", attach("0.xml"));
    for file in 0..60 {
        chain = chain.with(&format!("{file}.xml"), attach(&format!("{}.xml", file + 1)));
    }
    assert!(error(&chain).contains("levels of them are attached"), "{}", error(&chain));
}

/// The time must not grow with the square of the size.
#[test]
fn large_meshes_load_in_reasonable_time() {
    let start = std::time::Instant::now();
    let mut mesh = String::new();
    // Points on a sphere, so that each is a corner of the hull.
    let count = 40_000;
    for point in 0..count {
        let height = 2.0 * (f64::from(point) + 0.5) / f64::from(count) - 1.0;
        let (sine, cosine) = (f64::from(point) * 2.4).sin_cos();
        let radius = (1.0 - height * height).sqrt();
        writeln!(mesh, "v {} {} {height}", radius * cosine, radius * sine).unwrap();
    }
    // And one polygon with many corners.
    mesh += "f";
    for corner in 1..=2000 {
        write!(mesh, " {corner}").unwrap();
    }
    mesh.push('\n');
    let text = "<mujoco><asset><mesh name='m' file='m.obj' inertia='convex'/></asset><worldbody>\
                <body><geom type='mesh' mesh='m' density='1'/></body></worldbody></mujoco>";
    let files = Memory::new().with("main.xml", text).with("m.obj", mesh);
    let mass = load(&files).unwrap().model.bodies()[1].mass.mass;
    // A sphere without the flat parts.
    assert!((mass - 4.0 / 3.0 * std::f64::consts::PI).abs() < 1e-3, "{mass}");
    assert!(start.elapsed().as_secs() < 60, "{:?}", start.elapsed());
}

/// Every kind of file that a model can name says why it was refused, and not that it is
/// missing.
#[test]
fn files_outside_of_the_folder_are_refused_with_their_path() {
    let temporary = tempfile::tempdir().unwrap();
    let root = temporary.path().join("models");
    std::fs::create_dir(&root).unwrap();
    // There or not makes no difference, or a model could look around.
    for name in ["out.xml", "out.stl", "out.png", "out.bin", "out.csv"] {
        std::fs::write(temporary.path().join(name), "secret").unwrap();
    }
    let files = rustaerial_format::Folder::new(&root).unwrap();
    let mujoco = |content: &str| format!("<mujoco>{content}</mujoco>");
    let asset = |content: &str| {
        mujoco(&format!(
            "<asset>{content}</asset><worldbody><geom type='sphere' size='1'/></worldbody>"
        ))
    };
    let robot = |kind: &str, file: &str| {
        format!(
            "<robot name='r'><link name='l'><{kind}><geometry><mesh filename='{file}'/></geometry>\
             </{kind}></link></robot>"
        )
    };
    for folder in ["../", "sub/../../", "sub/../../missing-"] {
        let table = format!(
            "<worldbody><body name='b'><freejoint/><geom size='0.1'/><site name='s'/></body>\
             </worldbody><actuator><motor name='m' site='s' gear='0 0 1 0 0 0'/></actuator>\
             <aerial version='1'><rotor name='r' actuator='m' spin='cw' diameter='0.2' cp='0.1'>\
             <table name='C_THRUST' file='{folder}out.csv'/></rotor></aerial>"
        );
        for text in [
            mujoco(&format!("<include file='{folder}out.xml'/>")),
            asset(&format!("<model name='m' file='{folder}out.xml'/>")),
            asset(&format!("<mesh name='m' file='{folder}out.stl'/>")),
            asset(&format!("<texture name='t' type='2d' file='{folder}out.png'/>")),
            asset(&format!("<hfield name='h' size='1 1 1 1' file='{folder}out.bin'/>")),
            mujoco(&format!(
                "<custom><text name='rustaerial' data='file:{folder}out.xml'/></custom>"
            )),
            mujoco(&table),
            robot("visual", &format!("{folder}out.stl")),
            robot("collision", &format!("{folder}out.stl")),
        ] {
            let text = Loader::new().with_files(&files).load_text(&text, "main.xml");
            let text = text.map(drop).unwrap_err().to_string();
            assert!(text.contains("not inside the folder") && text.contains("out."), "{text}");
            assert!(!text.contains("there is no file"), "{text}");
        }
    }
    let package = robot("visual", "package://p/out.stl");
    let loaded = Loader::new().with_files(&files).load_text(&package, "main.xml");
    let warnings = loaded.unwrap().warnings.to_string();
    assert!(warnings.contains("not all may be read"), "{warnings}");
}
