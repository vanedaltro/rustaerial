//! Small files that ask for much memory, and a program that gives only a little.

use std::cell::Cell;
use std::fmt::Write as _;
use std::io;

use rustaerial_format::{Files, Loader, Memory};

use crate::jsbsim::aerodynamics::template_for;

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

fn contacts(count: usize) -> String {
    "<contact><location/></contact>".repeat(count)
}

fn world(content: &str) -> String {
    format!("<mujoco><worldbody>{content}</worldbody></mujoco>")
}

/// The first message about the model, if there is one.
fn load(model: &str, megabytes: u64) -> Option<String> {
    let files = Memory::new()
        .with("m.xml", model)
        .with("v.obj", "v 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n".repeat(200_000))
        .with("part.xml", world(&"<site/>".repeat(30_000)))
        .with("gear.xml", format!("<ground_reactions>{}</ground_reactions>", contacts(3000)))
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
    let mass = "<ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>1</emptywt>";
    let aircraft = |ground: &str, external: &str| {
        format!(
            "<fdm_config><metrics/><mass_balance>{mass}</mass_balance>
            <ground_reactions>{ground}</ground_reactions>
            <external_reactions>{external}</external_reactions></fdm_config>"
        )
    };
    // The text alone is small enough.
    let forces = "<force name='a'><location/></force>".repeat(6000);
    let in_file = aircraft("", "").replace("<ground_reactions>", "<ground_reactions file='gear'>");
    let heavy = [aircraft(&contacts(3000), ""), aircraft("", &forces), in_file];
    let models = models.into_iter().chain(heavy);
    assert_eq!(load(&aircraft(&contacts(100), &forces[..3500]), 40), None);
    for model in models {
        let start = &model[..model.len().min(150)];
        let problem = load(&model, 40).unwrap_or_else(|| panic!("it was loaded: {start}"));
        assert!(problem.contains(".xml:"), "{problem}");
        assert!(problem.contains("there is no more memory"), "{problem}\n{start}");
    }
    // Here the files are small, and what the functions become is not.
    let functions = |text: &str| {
        let text = format!("<aerodynamics>{text}</aerodynamics></fdm_config>");
        aircraft("", "").replace("</fdm_config>", &text)
    };
    let template = template_for(300, &format!("<sum>{}</sum>", "<p>#</p>".repeat(300)));
    let table = "<function><table><independentVar>aero/alpha-rad</independentVar>
        <tableData>ROWS</tableData></table></function>";
    let rows = (0..300_000).map(|row| format!("{row} 1")).collect::<Vec<_>>().join("\n");
    for model in [template, table.replace("ROWS", &rows)] {
        let model = functions(&model);
        let problem = load(&model, 20).unwrap();
        assert!(problem.contains("there is no more memory"), "{problem}");
        assert_eq!(load(&model, 200), None);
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

/// Finding out how fast rotors react takes steps of the whole model. A short timestep needs many of
/// them, but many vehicles no more than one. The reader asks before each, so that they can end.
#[test]
fn many_controllers_do_not_take_long_and_can_be_stopped() {
    /// Counts the questions that are not about memory, and says no after some.
    struct Patient(Memory, Cell<u64>);
    impl Files for Patient {
        fn read(&self, path: &str) -> io::Result<Vec<u8>> {
            self.0.read(path)
        }
        fn exists(&self, path: &str) -> bool {
            self.0.exists(path)
        }
        fn reserve(&self, bytes: u64) -> io::Result<()> {
            if bytes == 0 {
                let left = self.1.get().checked_sub(1);
                self.1.set(left.ok_or_else(|| io::Error::other("it takes too long"))?);
            }
            Ok(())
        }
    }
    let model = |count: usize| {
        let (mut bodies, mut motors, mut parts) = (String::new(), String::new(), String::new());
        for drone in 0..count {
            let mut sites = String::new();
            for (number, (x, y)) in [(1, 1), (-1, 1), (-1, -1), (1, -1)].into_iter().enumerate() {
                let name = format!("{drone}-{number}");
                let (spin, torque) = [("cw", 0.0156), ("ccw", -0.0156)][number % 2];
                write!(sites, "<site name='{name}' pos='{x} {y} 0'/>").unwrap();
                write!(
                    motors,
                    "<motor name='{name}' site='{name}' gear='0 0 1 0 0 {torque}' ctrlrange='0 8'/>"
                )
                .unwrap();
                write!(parts, "<rotor actuator='{name}' spin='{spin}'/>").unwrap();
            }
            write!(
                bodies,
                "<body name='{drone}' pos='{} 0 9'><freejoint/>{INERTIAL}{sites}</body>",
                4 * drone
            )
            .unwrap();
            write!(parts, "<controller body='{drone}' level='position'/>").unwrap();
        }
        format!(
            "<mujoco><option timestep='1e-5'/><custom><text name='rustaerial'><![CDATA[
            <aerial version='1'><default><rotor diameter='0.24' inertia='4e-5' ct='0.11' cp='0.045'>
            <motor time_constant='0.04'/></rotor></default>{parts}</aerial>]]></text></custom>
            <worldbody>{bodies}</worldbody><actuator>{motors}</actuator></mujoco>"
        )
    };
    let load = |count: usize, patience: u64| {
        let files = Patient(Memory::new().with("m.xml", model(count)), Cell::new(patience));
        let loaded = Loader::new().with_files(&files).load_file("m.xml");
        loaded.map(|_| patience - files.1.get()).map_err(|error| error.to_string())
    };
    let (one, many) = (load(1, 1_000_000).unwrap(), load(10, 1_000_000).unwrap());
    assert!(one > 1000 && many < one + 100, "{one} {many}");
    let error = load(10, one / 2).unwrap_err();
    assert!(error.contains("<controller>: it takes too long"), "{error}");
}
