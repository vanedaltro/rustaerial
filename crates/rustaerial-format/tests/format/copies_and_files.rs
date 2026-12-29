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
