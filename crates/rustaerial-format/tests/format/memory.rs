//! Small files that ask for much memory, and a program that gives only a little.

use std::cell::Cell;
use std::io;

use rustaerial_format::{Files, Loader, Memory};

/// Gives this much, and then nothing.
struct Little {
    files: Memory,
    left: Cell<u64>,
}

impl Files for Little {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        self.files.read(path)
    }

    fn reserve(&self, bytes: u64) -> io::Result<()> {
        let left = self.left.get().checked_sub(bytes);
        self.left.set(left.ok_or_else(|| io::Error::other("there is no more memory"))?);
        Ok(())
    }
}

const INERTIAL: &str = "<inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>";

fn world(content: &str) -> String {
    format!("<mujoco><worldbody>{content}</worldbody></mujoco>")
}

/// The first message about the model, if there is one.
fn load(model: &str, megabytes: u64) -> Option<String> {
    let files = Memory::new()
        .with("m.xml", model)
        .with("v.obj", "v 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n".repeat(200_000))
        .with("part.xml", world(&"<site/>".repeat(30_000)))
        .with("table.txt", "0.1 0.1\n".repeat(400_000));
    let files = Little { files, left: Cell::new(megabytes << 20) };
    let error = Loader::new().with_files(&files).load_file("m.xml").err()?;
    error.to_string().lines().next().map(str::to_owned)
}

#[test]
fn memory_is_asked_for_before_it_is_taken() {
    let moving = format!("<body><freejoint/>{INERTIAL}<geom size='1'/></body>");
    let chain = "<body pos='0 0 1'><joint axis='0 1 0'/><geom size='0.4'/>".repeat(300);
    let chain = world(&format!("{chain}{}", "</body>".repeat(300)));
    let asset = |asset: &str, shape: &str| {
        world(shape).replace("<worldbody>", &format!("<asset>{asset}</asset><worldbody>"))
    };
    let rotor = "<aerial version='1'><rotor site='s' spin='cw' diameter='1' cp='0.1'>\
                 <table name='C_THRUST' file='table.txt'/></rotor></aerial>";
    let models = [
        world(&"<site/>".repeat(100_000)),
        world(&format!("<replicate count='900000'>{moving}</replicate>")),
        world(&format!("<replicate count='900'>{moving}</replicate>")),
        asset("<texture name='t' type='2d' builtin='flat' width='9000' height='9000'/>", ""),
        asset("<texture name='t' type='cube' builtin='flat' width='4000'/>", ""),
        asset("<hfield name='h' nrow='3000' ncol='3000' size='1 1 1 1'/>", ""),
        asset("<mesh name='v' file='v.obj'/>", ""),
        "<mujoco><include file='part.xml'/></mujoco>".into(),
        chain.replace("<worldbody>", "<size nconmax='1000000'/><worldbody>"),
        world(&format!("<replicate count='500'>{moving}</replicate>")).replace(
            "</mujoco>",
            &format!("<keyframe>{}</keyframe></mujoco>", "<key/>".repeat(900)),
        ),
        world(&format!("<body name='b'><freejoint/>{INERTIAL}<site name='s'/></body>"))
            .replace("</mujoco>", &format!("{rotor}</mujoco>")),
    ];
    for model in models {
        let start = &model[..model.len().min(150)];
        let problem = load(&model, 40).unwrap_or_else(|| panic!("it was loaded: {start}"));
        assert!(problem.contains(".xml:"), "{problem}");
        assert!(problem.contains("there is no more memory"), "{problem}\n{start}");
    }
    // What a usual model needs is far less.
    let example = include_str!("../../../../examples/quadrotor.xml");
    assert_eq!(load(example, 5), None);
}

/// Asking for nothing is a way to stop a loading that takes long.
#[test]
fn a_loading_can_be_stopped() {
    struct Stopping(Cell<u32>);
    impl Files for Stopping {
        fn read(&self, _: &str) -> io::Result<Vec<u8>> {
            Ok(world("<replicate count='900000'><site/></replicate>").into())
        }
        fn reserve(&self, _: u64) -> io::Result<()> {
            self.0.set(self.0.get() + 1);
            if self.0.get() > 100 { Err(io::Error::other("stopped")) } else { Ok(()) }
        }
    }
    let files = Stopping(Cell::new(0));
    let error = Loader::new().with_files(&files).load_file("m.xml").unwrap_err().to_string();
    assert!(error.contains("stopped") && error.lines().count() < 5, "{error}");
    // It did not go on for long.
    assert!(files.0.get() < 200, "{}", files.0.get());
}
