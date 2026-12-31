//! Propellers that are drawn in several parts: how many rotors they are, which way these turn,
//! and what they weigh and resist, against closed forms.

use std::f64::consts::PI;
use std::fmt::Write as _;

use rustaerial_cad::{
    Assembly, PartSettings, Plan, Role, Settings, Spin, Watch, draft, read_bytes, rotor_at,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/// The sides of a blade, and how far its middle is from the axis.
const BLADE: [f64; 3] = [0.057, 0.009, 0.001];
const BESIDE: f64 = 0.0345;
/// The angle between a blade and the plane in which it turns.
const PITCH: f64 = 0.25;
/// The sides of a hub.
const HUB: [f64; 3] = [0.01, 0.01, 0.006];
/// The arms of the vehicle: where its rotors are.
const PLACES: [(&str, [f64; 2]); 4] = [
    ("front left", [0.1, 0.1]),
    ("rear left", [-0.1, 0.1]),
    ("rear right", [-0.1, -0.1]),
    ("front right", [0.1, -0.1]),
];

/// An OBJ file in the making.
#[derive(Default)]
struct Drawing {
    text: String,
    corners: usize,
}

impl Drawing {
    /// With the frame.
    fn new() -> Self {
        let mut drawing = Self::default();
        drawing.line("o frame");
        drawing.block([0.2, 0.2, 0.01], |point| point);
        drawing
    }

    fn line(&mut self, line: &str) {
        self.text += line;
        self.text.push('\n');
    }

    /// A block about the origin, whose corners are then moved.
    fn block(&mut self, sides: [f64; 3], moved: impl Fn([f64; 3]) -> [f64; 3]) {
        for corner in 0..8 {
            let side = |bit: usize| (f64::from(corner >> bit & 1) - 0.5) * sides[bit];
            let [x, y, z] = moved([side(0), side(1), side(2)]);
            let _ = writeln!(self.text, "v {x} {y} {z}");
        }
        for face in
            [[1, 3, 4, 2], [5, 6, 8, 7], [1, 2, 6, 5], [3, 7, 8, 4], [1, 5, 7, 3], [2, 4, 8, 6]]
        {
            let [a, b, c, d] = face.map(|corner| corner + self.corners);
            let _ = writeln!(self.text, "f {a} {b} {c} {d}");
        }
        self.corners += 8;
    }

    fn hub(&mut self, [x, y, z]: [f64; 3]) {
        self.block(HUB, |[u, v, w]| [x + u, y + v, z + w]);
    }

    /// One of two blades. It rises against the clock if the pitch is above zero.
    fn blade(&mut self, [x, y, z]: [f64; 3], number: u32, pitch: f64) {
        let (s, c) = (0.3 + PI * f64::from(number)).sin_cos();
        let (rise, run) = pitch.sin_cos();
        self.block(BLADE, |[u, v, w]| {
            let [u, v, w] = [u + BESIDE, v * run - w * rise, v * rise + w * run];
            [x + u * c - v * s, y + u * s + v * c, z + w]
        });
    }

    fn read(&self) -> Result<Assembly, Box<dyn std::error::Error>> {
        let watch = Watch::default();
        Ok(read_bytes("drone.obj", self.text.as_bytes(), &metres(), &watch)?)
    }
}

fn metres() -> Settings {
    Settings::from_toml("unit = { length = \"m\" }").expect("they are right")
}

/// The volume of a block, and its inertia about the axis of the rotor for a density of one.
fn hub() -> [f64; 2] {
    let volume = HUB.iter().product::<f64>();
    [volume, volume / 12.0 * (HUB[0].powi(2) + HUB[1].powi(2))]
}

/// The same for a blade: about its own middle, and then by the rule of the parallel axes.
fn blade() -> [f64; 2] {
    let volume = BLADE.iter().product::<f64>();
    let [length, width, height] = BLADE;
    let across = (width * PITCH.cos()).powi(2) + (height * PITCH.sin()).powi(2);
    [volume, volume * ((length * length + across) / 12.0 + BESIDE * BESIDE)]
}

/// Up to the three digits that an inertia is rounded to.
fn assert_near(found: f64, expected: f64, what: &str) {
    assert!((found / expected - 1.0).abs() < 5e-3, "{what} is {found} instead of {expected}");
}

/// The rotors that a user gets who agrees with everything.
fn accepted(assembly: &Assembly) -> Result<Plan, Box<dyn std::error::Error>> {
    // An inertia is only needed with motors.
    let mut settings = Settings::from_toml(
        "unit = { length = \"m\" }\nbattery = { cells = 4, capacity = 1.5, resistance = 0.012 }\n\
         motor = { kv = 2400, resistance = 0.08 }",
    )?;
    settings.accept(assembly);
    Ok(draft(assembly, &settings)?)
}

/// Rotors at the four places, which turn as their blades are twisted.
fn assert_four(plan: &Plan, what: &str) {
    assert_eq!(plan.rotors.len(), 4, "{what}: {:?}", plan.rotors);
    for (_, [x, y]) in PLACES {
        let is_here =
            |own: &&rustaerial_cad::Rotor| (own.position[0] - x).hypot(own.position[1] - y) < 1e-3;
        let rotor = plan.rotors.iter().find(is_here);
        let rotor = rotor.unwrap_or_else(|| panic!("{what}: none at {x} {y}: {:?}", plan.rotors));
        assert_eq!(rotor.spin, if x * y > 0.0 { Spin::Ccw } else { Spin::Cw }, "{what}");
        let tip = (BESIDE + 0.5 * BLADE[0]).hypot(0.5 * BLADE[1]);
        assert_near(rotor.diameter, 2.0 * tip, what);
    }
}

/// Folding propellers have a hub and two blades, each a part of its own. A blade alone looks like
/// a small propeller, and there were two rotors at half the radius for each.
#[test]
fn blades_of_their_own_are_one_propeller() -> TestResult {
    let pitch = |x: f64, y: f64| if x * y > 0.0 { PITCH } else { -PITCH };
    // In a part of their own, with the hub.
    let mut inner = Drawing::new();
    for (name, [x, y]) in PLACES {
        inner.line(&format!("o propeller {name}\ng hub"));
        inner.hub([x, y, 0.03]);
        for number in 0..2 {
            inner.line(&format!("g blade {number}"));
            inner.blade([x, y, 0.03], number, pitch(x, y));
        }
    }
    let plan = accepted(&inner.read()?)?;
    assert_four(&plan, "with a hub");
    let density = 1200.0;
    for rotor in &plan.rotors {
        let expected = density * (hub()[1] + 2.0 * blade()[1]);
        assert_near(rotor.inertia.ok_or("no inertia")?, expected, "the inertia");
    }

    // All in one list, above motors.
    let mut flat = Drawing::new();
    for (name, [x, y]) in PLACES {
        flat.line(&format!("o motor {name}"));
        flat.cylinder([x, y, 0.015], 0.012, 0.02);
        for number in 0..2 {
            flat.line(&format!("o propeller blade {name} {number}"));
            flat.blade([x, y, 0.03], number, pitch(x, y));
        }
    }
    let plan = accepted(&flat.read()?)?;
    assert_four(&plan, "above motors");
    for rotor in &plan.rotors {
        let expected = density * 2.0 * blade()[1];
        assert_near(rotor.inertia.ok_or("no inertia")?, expected, "the inertia");
    }
    Ok(())
}

impl Drawing {
    fn cylinder(&mut self, [x, y, z]: [f64; 3], radius: f64, height: f64) {
        const SIDES: usize = 32;
        for corner in 0..2 * SIDES {
            #[allow(clippy::cast_precision_loss, reason = "a small number")]
            let angle = 2.0 * PI * (corner / 2) as f64 / SIDES as f64;
            let up = if corner % 2 == 1 { 0.5 } else { -0.5 };
            let [x, y] = [x + radius * angle.cos(), y + radius * angle.sin()];
            let _ = writeln!(self.text, "v {x} {y} {}", z + up * height);
        }
        let at = |corner: usize| 1 + self.corners + corner % (2 * SIDES);
        for side in (0..2 * SIDES).step_by(2) {
            let [a, b, c, d] = [side, side + 2, side + 3, side + 1].map(at);
            let _ = writeln!(self.text, "f {a} {b} {c} {d}");
        }
        let low: Vec<String> = (0..SIDES).rev().map(|own| at(2 * own).to_string()).collect();
        let high: Vec<String> = (0..SIDES).map(|own| at(2 * own + 1).to_string()).collect();
        let _ = writeln!(self.text, "f {}\nf {}", low.join(" "), high.join(" "));
        self.corners += 2 * SIDES;
    }
}

/// Whoever clicks on a blade means its propeller.
#[test]
fn a_rotor_at_a_blade_is_in_the_middle_of_its_propeller() -> TestResult {
    for (pitch, spin) in [(PITCH, Spin::Ccw), (-PITCH, Spin::Cw)] {
        let mut drawing = Drawing::new();
        drawing.line("o propeller\ng hub");
        drawing.hub([0.1, 0.1, 0.03]);
        for number in 0..2 {
            drawing.line(&format!("g blade {number}"));
            drawing.blade([0.1, 0.1, 0.03], number, pitch);
        }
        // And one that is a single part.
        drawing.line("o other");
        drawing.blade([-0.1, 0.1, 0.03], 0, pitch);
        drawing.blade([-0.1, 0.1, 0.03], 1, pitch);
        let assembly = drawing.read()?;
        for (path, x) in [("propeller", 0.1), ("propeller/blade 1", 0.1), ("other", -0.1)] {
            let part = assembly.find(path).ok_or(path)?;
            let rotor = rotor_at(&assembly, part, &metres()).ok_or("no rotor")?;
            assert_eq!(rotor.spin, spin, "{path}");
            let gap = (rotor.position[0] - x).hypot(rotor.position[1] - 0.1);
            assert!(gap < 1e-3, "{path}: {:?}", rotor.position);
        }
    }
    Ok(())
}

/// Two propellers on one axis turn against each other. Each has only its own inertia.
#[test]
fn propellers_above_each_other_do_not_share_their_inertia() -> TestResult {
    let mut drawing = Drawing::new();
    for (name, [x, y]) in PLACES {
        for (level, z, pitch) in [("low", 0.03, PITCH), ("high", 0.05, -PITCH)] {
            drawing.line(&format!("o propeller {name} {level}"));
            drawing.hub([x, y, z]);
            drawing.blade([x, y, z], 0, pitch);
            drawing.blade([x, y, z], 1, pitch);
        }
    }
    let plan = accepted(&drawing.read()?)?;
    assert_eq!(plan.rotors.len(), 8);
    // The blades begin 1 mm beside the hub, so nothing counts twice.
    let expected = 1200.0 * (hub()[1] + 2.0 * blade()[1]);
    for rotor in &plan.rotors {
        assert_near(rotor.inertia.ok_or("no inertia")?, expected, &rotor.name);
    }
    Ok(())
}

/// A mass of something with parts is divided by their volume, also if one of them has another
/// role. It got the usual density instead, and the vehicle a wrong mass.
#[test]
fn a_mass_of_several_parts_is_divided_by_volume() -> TestResult {
    let mut drawing = Drawing::new();
    drawing.line("o propeller\ng hub");
    drawing.hub([0.1, 0.1, 0.03]);
    for number in 0..2 {
        drawing.line(&format!("g blade {number}"));
        drawing.blade([0.1, 0.1, 0.03], number, PITCH);
    }
    let assembly = drawing.read()?;
    let of = |path: &str| PartSettings { path: path.into(), confirmed: true, ..Default::default() };
    let whole = PartSettings { mass: Some(0.004), ..of("propeller") };
    let role = |path: &str, role| PartSettings { role: Some(role), ..of(path) };
    let volume = hub()[0] + 2.0 * blade()[0];
    for parts in [
        vec![whole.clone()],
        vec![whole.clone(), role("propeller/blade 0", Role::Propeller)],
        vec![role("propeller/hub", Role::Motor), whole.clone()],
    ] {
        let mut settings = metres();
        settings.parts = parts;
        let plan = draft(&assembly, &settings)?;
        for (path, own) in [("hub", hub()[0]), ("blade 0", blade()[0]), ("blade 1", blade()[0])] {
            let part = assembly.find(&format!("propeller/{path}")).ok_or(path)?;
            let mass = plan.part_masses[part];
            assert!((mass - 0.004 * own / volume).abs() < 1e-9, "{path} has {mass} kg");
        }
    }
    // One with a density of its own has nothing of the mass around it.
    let mut settings = metres();
    let dense = PartSettings { density: Some(7800.0), ..role("propeller/hub", Role::Propeller) };
    settings.parts = vec![whole, dense];
    let plan = draft(&assembly, &settings)?;
    let part = assembly.find("propeller/hub").ok_or("no hub")?;
    assert!((plan.part_masses[part] - 7800.0 * hub()[0]).abs() < 1e-9);
    Ok(())
}
