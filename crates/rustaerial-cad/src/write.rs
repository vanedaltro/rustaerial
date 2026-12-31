//! Writes the model as MuJoCo XML with an aerial block, and its meshes as STL.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::sync::Arc;

use rustaerial_format::{Loader, Memory};
use rustaerial_math::{Frame, Quat, SymMat3, Vec3};

use crate::names::{self, Names};
use crate::{
    CadError, JointKind, ModelFile, ModelFiles, Piece, Plan, PlannedBody, Sensor, SensorKind,
    Shape, Spin, Surface,
};

/// Coefficients of usual propellers of small drones, for rotors without their own.
const USUAL_CT: f64 = 0.11;
const USUAL_CP: f64 = 0.045;

const GRAVITY: f64 = 9.81;

/// The most triangles that MuJoCo reads from one STL file.
const TRIANGLES: usize = 200_000;

/// The mesh of a shape: its name, and its file.
struct Asset {
    name: String,
    file: String,
}

/// The assets by the address of their shape, and by the number of the piece if it is one
/// for contact. Copies of a part have the same pieces. A very detailed shape needs several.
type Assets = HashMap<(*const Shape, Option<usize>), Vec<Asset>>;

impl Plan {
    /// Writes the model and its meshes into memory, and loads them once to be sure that
    /// they are right.
    ///
    /// # Errors
    ///
    /// If the model cannot be loaded, for example because a part is flat.
    pub fn files(&self) -> Result<ModelFiles, CadError> {
        let stem = names::of_file(&self.name, "model");
        let folder = format!("{stem}_meshes");
        let (mut names, mut paths) = (Names::default(), Names::default());
        let (mut assets, mut meshes) = (Assets::new(), Vec::new());
        for look in self.bodies.iter().flat_map(|body| &body.looks) {
            let key = Arc::as_ptr(&look.shape);
            let whole = look.shape.surface.as_ref().map(|surface| (None, surface));
            let pieces = look.collision.pieces.iter().enumerate();
            let hulls = pieces.filter_map(|(number, piece)| match piece {
                Piece::Hull(surface) => Some((Some(number), surface)),
                _ => None,
            });
            for (piece, surface) in whole.into_iter().chain(hulls) {
                if assets.contains_key(&(key, piece)) {
                    continue;
                }
                let name = names::in_model(&look.shape.name, "mesh");
                let name = piece.map_or(name.clone(), |_| format!("{name}_touch"));
                // Files of about the same size, because one of few triangles could be refused.
                let count = surface.triangles.len().div_ceil(TRIANGLES).max(1);
                let size = surface.triangles.len().div_ceil(count).max(1);
                let parts = surface.triangles.chunks(size).map(|triangles| {
                    let name = names.once(&name, "_");
                    let file = format!("{}.stl", paths.once(&names::of_file(&name, "mesh"), "_"));
                    let content = stl(surface, triangles);
                    meshes.push(ModelFile { path: format!("{folder}/{file}"), content });
                    Asset { name, file }
                });
                assets.insert((key, piece), parts.collect());
            }
        }
        let model = format!("{stem}.xml");
        let text = self.xml(&folder, &assets);
        let mut files = vec![ModelFile { path: model.clone(), content: text.into_bytes() }];
        files.append(&mut meshes);
        let files = ModelFiles { files };

        let memory = files
            .files
            .iter()
            .fold(Memory::new(), |memory, file| memory.with(&file.path, file.content.clone()));
        let loader = Loader::new().with_files(&memory);
        // Rays that can hit a hollow part give a warning, which whoever opens the model gets.
        let has_ray = self.sensors.iter().any(|sensor| sensor.kind == SensorKind::Rangefinder);
        let loader = if has_ray { loader } else { loader.strict() };
        loader.load_file(&model).map_err(|error| {
            let text = format!("the model made of it cannot be loaded: {error}");
            let error = CadError::new(&self.file, text);
            // Something of the wrong size is the most usual reason.
            match self.size_note() {
                Some(note) => error.help(note.text),
                None => error,
            }
        })?;
        Ok(files)
    }

    fn xml(&self, folder: &str, assets: &Assets) -> String {
        let mut own = Xml::default();
        let name = &self.name;
        own.line(0, &format!("<!-- Made by `rustaerial import` from {}. -->", comment(&self.file)));
        own.line(0, &format!("<mujoco model=\"{name}\">"));
        own.line(1, &format!("<compiler angle=\"radian\" meshdir=\"{folder}\"/>"));
        own.line(1, "<option timestep=\"0.002\" integrator=\"RK4\"/>");
        own.line(1, "<custom>");
        own.line(2, "<text name=\"rustaerial\"><![CDATA[");
        self.aerial(&mut own);
        own.line(2, "]]></text>");
        own.line(1, "</custom>");
        own.line(1, "<default>");
        own.line(2, "<default class=\"look\">");
        own.line(3, "<geom type=\"mesh\" contype=\"0\" conaffinity=\"0\" group=\"2\"/>");
        own.line(2, "</default>");
        own.line(2, "<default class=\"touch\">");
        own.line(3, "<geom group=\"3\" rgba=\"0.2 0.6 0.9 0.3\"/>");
        own.line(2, "</default>");
        own.line(1, "</default>");
        let mut meshes: Vec<&Asset> = assets.values().flatten().collect();
        meshes.sort_by(|a, b| a.name.cmp(&b.name));
        if !meshes.is_empty() {
            own.line(1, "<asset>");
            for (number, color) in (1..).zip(self.colors()) {
                own.line(2, &format!("<material name=\"color_{number}\" rgba=\"{color} 1\"/>"));
            }
            // As shells, because the mass is in `inertial` and some shapes are not closed.
            for Asset { name, file } in meshes {
                let text = format!("<mesh name=\"{name}\" file=\"{file}\" inertia=\"shell\"/>");
                own.line(2, &text);
            }
            own.line(1, "</asset>");
        }
        own.line(1, "<worldbody>");
        own.line(2, "<light pos=\"0 0 3\"/>");
        own.line(2, "<geom name=\"floor\" type=\"plane\" size=\"5 5 0.1\"/>");
        self.bodies(&mut own, assets);
        own.line(1, "</worldbody>");
        self.exclusions(&mut own);
        self.actuators(&mut own);
        self.sensors(&mut own);
        own.line(0, "</mujoco>");
        own.text
    }

    fn aerial(&self, own: &mut Xml) {
        own.line(0, "<aerial version=\"1\">");
        if let Some(battery) = &self.battery {
            let [capacity, resistance] = [battery.capacity, battery.resistance].map(number);
            let cells = battery.cells;
            own.line(
                1,
                &format!(
                    "<battery name=\"battery\" cells=\"{cells}\" capacity=\"{capacity} Ah\" \
                 resistance=\"{resistance}\"/>"
                ),
            );
        }
        if self.rotors.iter().any(|rotor| rotor.ct.is_none() || rotor.cp.is_none()) {
            own.line(1, "<!-- ct and cp are those of usual propellers, not measured. -->");
        }
        for rotor in &self.rotors {
            let name = &rotor.name;
            let spin = if rotor.spin == Spin::Cw { "cw" } else { "ccw" };
            let mut text = format!(
                "<rotor name=\"{name}\" actuator=\"{name}\" spin=\"{spin}\" diameter=\"{}\" \
                 ct=\"{}\" cp=\"{}\"",
                number(rotor.diameter),
                number(rotor.ct.unwrap_or(USUAL_CT)),
                number(rotor.cp.unwrap_or(USUAL_CP)),
            );
            if let Some(inertia) = rotor.inertia {
                let _ = write!(text, " inertia=\"{}\"", number(inertia));
            }
            if self.battery.is_some() {
                text += " battery=\"battery\"";
            }
            let Some(motor) = &self.motor else {
                own.line(1, &format!("{text}/>"));
                continue;
            };
            own.line(1, &format!("{text}>"));
            own.line(
                2,
                &format!(
                    "<motor kv=\"{} rpm/V\" resistance=\"{}\" no_load_current=\"{}\"/>",
                    number(motor.kv),
                    number(motor.resistance),
                    number(motor.no_load_current)
                ),
            );
            own.line(1, "</rotor>");
        }
        for body in &self.bodies {
            let Some(drag) = &body.drag else { continue };
            if !drag.reason.is_empty() {
                own.line(1, &format!("<!-- Estimated: {} -->", comment(&drag.reason)));
            }
            let (area, cd) = (numbers(&drag.area), number(drag.cd));
            own.line(1, &format!("<drag body=\"{}\" area=\"{area}\" cd=\"{cd}\"/>", body.name));
        }
        for sensor in &self.sensors {
            let name = &sensor.name;
            match sensor.kind {
                SensorKind::Barometer => {
                    own.line(1, &format!("<barometer name=\"{name}\" site=\"{name}\"/>"));
                }
                SensorKind::Gps => {
                    let site = name;
                    own.line(
                        1,
                        &format!("<gps_position name=\"{name}_position\" site=\"{site}\"/>"),
                    );
                    own.line(
                        1,
                        &format!("<gps_velocity name=\"{name}_velocity\" site=\"{site}\"/>"),
                    );
                }
                _ => {}
            }
        }
        own.line(0, "</aerial>");
    }

    /// The different colours in the order in which parts have them.
    fn colors(&self) -> Vec<String> {
        let mut colors = Vec::new();
        for look in self.bodies.iter().flat_map(|body| &body.looks) {
            let color = color(&look.shape);
            if !colors.contains(&color) {
                colors.push(color);
            }
        }
        colors
    }

    fn bodies(&self, own: &mut Xml, assets: &Assets) {
        let colors = self.colors();
        // Each body stands behind the one that it moves on, but not always directly.
        let mut open = vec![(0, 2, false)];
        while let Some((index, depth, is_end)) = open.pop() {
            if is_end {
                own.line(depth, "</body>");
                continue;
            }
            let Some(body) = self.bodies.get(index) else { return };
            self.body(own, depth, body, assets, &colors);
            open.push((index, depth, true));
            let on_it =
                self.bodies.iter().enumerate().filter(|(_, body)| body.parent == Some(index));
            let start = open.len();
            open.extend(on_it.map(|(index, _)| (index, depth + 1, false)));
            open[start..].reverse();
        }
    }

    /// A body up to those that move on it.
    fn body(
        &self,
        own: &mut Xml,
        depth: usize,
        body: &PlannedBody,
        assets: &Assets,
        colors: &[String],
    ) {
        let place = if let Some(parent) = body.parent.and_then(|parent| self.bodies.get(parent)) {
            body.origin - parent.origin
        } else {
            // Everything stands on the floor at first.
            let lowest = self.bounds().map_or(0.0, |[low, _]| low.z);
            Vec3::new(0.0, 0.0, rounded_up(-lowest))
        };
        let place = numbers(&place.to_array());
        own.line(depth, &format!("<body name=\"{}\" pos=\"{place}\">", body.name));
        let depth = depth + 1;
        if let Some(joint) = &body.joint {
            let kind = if joint.kind == JointKind::Hinge { "hinge" } else { "slide" };
            let range =
                joint.range.map(|range| format!(" range=\"{}\"", numbers(range.as_slice())));
            own.line(
                depth,
                &format!(
                    "<joint name=\"{}\" type=\"{kind}\" axis=\"{}\"{}/>",
                    joint.name,
                    numbers(&joint.axis),
                    range.unwrap_or_default()
                ),
            );
        } else {
            own.line(depth, "<freejoint/>");
        }
        let SymMat3 { xx, yy, zz, xy, xz, yz } = body.mass.inertia;
        own.line(
            depth,
            &format!(
                "<inertial pos=\"{}\" mass=\"{}\" fullinertia=\"{}\"/>",
                numbers(&body.mass.center.to_array()),
                number(body.mass.mass),
                numbers(&[xx, yy, zz, xy, xz, yz])
            ),
        );
        for look in &body.looks {
            let key = Arc::as_ptr(&look.shape);
            for (part, asset) in assets.get(&(key, None)).into_iter().flatten().enumerate() {
                // Names cannot be there twice.
                let name =
                    if part == 0 { format!(" name=\"{}\"", look.name) } else { String::new() };
                let color = color(&look.shape);
                let material = colors.iter().position(|own| *own == color).map_or(1, |k| k + 1);
                own.line(
                    depth,
                    &format!(
                        "<geom{name} class=\"look\" mesh=\"{}\"{} material=\"color_{material}\"/>",
                        asset.name,
                        pose(&look.frame),
                    ),
                );
            }
            for (number, piece) in look.collision.pieces.iter().enumerate() {
                let hull = assets.get(&(key, Some(number))).map_or(&[][..], Vec::as_slice);
                for line in touch(piece, hull, &look.frame) {
                    own.line(depth, &line);
                }
            }
        }
        let here = |place: [f64; 3]| (Vec3::from_array(place) - body.origin).to_array();
        for rotor in body.rotors.iter().filter_map(|index| self.rotors.get(*index)) {
            site(own, depth, &rotor.name, here(rotor.position), Some(rotor.axis));
        }
        for sensor in body.sensors.iter().filter_map(|index| self.sensors.get(*index)) {
            let place = here(sensor.position);
            if sensor.kind == SensorKind::Camera {
                own.line(depth, &camera(sensor, place));
            } else {
                site(own, depth, &sensor.name, place, sensor.axis);
            }
        }
    }

    /// Parts of a drawing touch each other. Bodies that do would push each other apart.
    /// MuJoCo leaves out only those that are directly on each other.
    fn exclusions(&self, own: &mut Xml) {
        let mut lines = Vec::new();
        for (index, body) in self.bodies.iter().enumerate() {
            for (other, next) in self.bodies.iter().enumerate().skip(index + 1) {
                let is_joined = next.parent == Some(index) || body.parent == Some(other);
                let (Some([a, b]), Some([c, d])) = (body.bounds(), next.bounds()) else { continue };
                let [a, b, c, d] = [a, b, c, d].map(Vec3::to_array);
                if !is_joined && (0..3).all(|k| a[k] <= d[k] && c[k] <= b[k]) {
                    lines.push(format!(
                        "<exclude body1=\"{}\" body2=\"{}\"/>",
                        body.name, next.name
                    ));
                }
            }
        }
        if lines.is_empty() {
            return;
        }
        own.line(1, "<contact>");
        own.line(
            2,
            "<!-- Bodies that are so near to each other in the drawing that they touch. -->",
        );
        for line in &lines {
            own.line(2, line);
        }
        own.line(1, "</contact>");
    }

    fn actuators(&self, own: &mut Xml) {
        if self.rotors.is_empty() {
            return;
        }
        own.line(1, "<actuator>");
        own.line(2, "<!-- Control is thrust in newtons. -->");
        if self.rotors.iter().any(|rotor| rotor.max_thrust.is_none()) {
            let text =
                "The largest thrust is not known, so all together can lift twice the weight.";
            own.line(2, &format!("<!-- {text} -->"));
        }
        #[allow(clippy::cast_precision_loss, reason = "there are few rotors")]
        let share = self.mass() * GRAVITY / self.rotors.len() as f64;
        for rotor in &self.rotors {
            let name = &rotor.name;
            // The torque that the air gives back for each newton of thrust.
            let ratio = rotor.cp.unwrap_or(USUAL_CP) / rotor.ct.unwrap_or(USUAL_CT);
            let torque = ratio * rotor.diameter / std::f64::consts::TAU;
            let torque = if rotor.spin == Spin::Cw { torque } else { -torque };
            let most = rotor.max_thrust.unwrap_or(rounded(2.0 * share, 3));
            own.line(2, &format!(
                "<motor name=\"{name}\" site=\"{name}\" gear=\"0 0 1 0 0 {}\" ctrlrange=\"0 {}\"/>",
                number(rounded(torque, 5)),
                number(most)
            ));
        }
        own.line(1, "</actuator>");
    }

    fn sensors(&self, own: &mut Xml) {
        let mut lines = Vec::new();
        for sensor in &self.sensors {
            let site = &sensor.name;
            match sensor.kind {
                SensorKind::Imu => {
                    lines.push(format!("<accelerometer name=\"{site}_accel\" site=\"{site}\"/>"));
                    lines.push(format!("<gyro name=\"{site}_gyro\" site=\"{site}\"/>"));
                }
                SensorKind::Magnetometer => {
                    lines.push(format!("<magnetometer name=\"{site}\" site=\"{site}\"/>"));
                }
                SensorKind::Rangefinder => {
                    lines.push(format!("<rangefinder name=\"{site}\" site=\"{site}\"/>"));
                }
                SensorKind::Barometer | SensorKind::Gps | SensorKind::Camera => {}
            }
        }
        if lines.is_empty() {
            return;
        }
        own.line(1, "<sensor>");
        for line in &lines {
            own.line(2, line);
        }
        own.line(1, "</sensor>");
    }
}

/// The text of a file, line by line.
#[derive(Default)]
struct Xml {
    text: String,
}

impl Xml {
    fn line(&mut self, depth: usize, text: &str) {
        let _ = writeln!(self.text, "{:width$}{text}", "", width = 2 * depth);
    }
}

/// A text that can stand in a comment, also in one inside of `CDATA`: `--` and `]]>` would end
/// them, and XML has no place for control characters.
fn comment(text: &str) -> String {
    let mut found = String::with_capacity(text.len());
    for letter in text.chars() {
        let is_plain = !letter.is_control() && !matches!(letter, '\u{fffe}' | '\u{ffff}');
        let letter = if is_plain { letter } else { ' ' };
        if letter == '-' && found.ends_with('-') || letter == '>' && found.ends_with("]]") {
            found.push(' ');
        }
        found.push(letter);
    }
    found
}

fn color(shape: &Shape) -> String {
    numbers(&shape.color.unwrap_or([0.6; 3]).map(|part| rounded(part, 3)))
}

fn site(own: &mut Xml, depth: usize, name: &str, position: [f64; 3], axis: Option<[f64; 3]>) {
    let axis = axis.map_or(String::new(), |axis| format!(" zaxis=\"{}\"", numbers(&axis)));
    own.line(depth, &format!("<site name=\"{name}\" pos=\"{}\"{axis}/>", numbers(&position)));
}

/// The camera of MuJoCo looks against its z axis. Its picture has the top of the vehicle
/// above, or the front if it looks straight up or down.
fn camera(sensor: &Sensor, place: [f64; 3]) -> String {
    let (front, top) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
    let view = sensor.axis.map_or(top, Vec3::from_array);
    let right = view.cross(top);
    let right = if right.norm() > 1e-3 { right } else { view.cross(front) };
    let right = right * (1.0 / right.norm());
    let up = right.cross(view);
    let axes = numbers(&[right.x, right.y, right.z, up.x, up.y, up.z]);
    format!("<camera name=\"{}\" pos=\"{}\" xyaxes=\"{axes}\"/>", sensor.name, numbers(&place))
}

fn touch(piece: &Piece, hull: &[Asset], part: &Frame<f64>) -> Vec<String> {
    let geom = |kind: &str, size: &[f64], frame: &Frame<f64>| {
        let (size, pose) = (numbers(size), pose(&(*part * *frame)));
        vec![format!("<geom class=\"touch\" type=\"{kind}\" size=\"{size}\"{pose}/>")]
    };
    match piece {
        Piece::Box { frame, half_lengths } => geom("box", &half_lengths.to_array(), frame),
        Piece::Cylinder { frame, radius, half_length } => {
            geom("cylinder", &[*radius, *half_length], frame)
        }
        Piece::Capsule { frame, radius, half_length } => {
            geom("capsule", &[*radius, *half_length], frame)
        }
        Piece::Sphere { center, radius } => {
            let frame = Frame { position: *center, rotation: part.rotation.transpose() };
            geom("sphere", &[*radius], &frame)
        }
        Piece::Hull(_) => {
            let line = |asset: &Asset| {
                let (mesh, pose) = (&asset.name, pose(part));
                format!("<geom class=\"touch\" type=\"mesh\" mesh=\"{mesh}\"{pose}/>")
            };
            hull.iter().map(line).collect()
        }
    }
}

/// The attributes for a place, without those that say nothing.
fn pose(frame: &Frame<f64>) -> String {
    let mut text = String::new();
    if frame.position != Vec3::ZERO {
        let _ = write!(text, " pos=\"{}\"", numbers(&frame.position.to_array()));
    }
    let attitude = Quat::from_matrix(frame.rotation).normalized();
    if attitude.vector().norm() > 1e-12 {
        let _ = write!(text, " quat=\"{}\"", numbers(&attitude.to_array()));
    }
    text
}

fn numbers(values: &[f64]) -> String {
    values.iter().copied().map(number).collect::<Vec<_>>().join(" ")
}

/// A number with at most nine digits, which is more than any part is made to, and which
/// people can read.
fn number(value: f64) -> String {
    let value = rounded(value, 9);
    // Remains of a rotation by a quarter, such as 6e-17.
    if value.abs() < 1e-15 {
        "0".into()
    } else if (1e-4..1e9).contains(&value.abs()) {
        format!("{value}")
    } else {
        format!("{value:e}")
    }
}

/// A number with this many digits that count.
pub(crate) fn rounded(value: f64, digits: usize) -> f64 {
    format!("{value:.*e}", digits.saturating_sub(1)).parse().unwrap_or(value)
}

/// To the next tenth of a millimetre, so that nothing stands in the floor.
fn rounded_up(value: f64) -> f64 {
    rounded((value * 1e4).ceil() / 1e4, 9)
}

/// A binary STL file. The normals stay empty, because all readers find them again.
fn stl(surface: &Surface, triangles: &[[u32; 3]]) -> Vec<u8> {
    let mut content = b"made by rustaerial".to_vec();
    content.resize(80, b' ');
    let count = u32::try_from(triangles.len()).unwrap_or(u32::MAX);
    content.extend(count.to_le_bytes());
    for triangle in triangles {
        content.extend([0; 12]);
        for corner in triangle {
            let point = surface.points.get(*corner as usize).copied().unwrap_or(Vec3::ZERO);
            let point: Vec3<f32> = point.cast();
            content.extend(point.to_array().into_iter().flat_map(f32::to_le_bytes));
        }
        content.extend([0; 2]);
    }
    content
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Collision, Drag, Look, Mass, PlannedBody};

    /// A corner with three edges along the axes.
    fn corner(length: f64) -> Surface {
        let [x, y, z] = [[length, 0.0, 0.0], [0.0, length, 0.0], [0.0, 0.0, length]];
        Surface {
            points: [[0.0; 3], x, y, z].map(Vec3::from_array).to_vec(),
            triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        }
    }

    fn stand(looks: Vec<Look>) -> Plan {
        let inertia = SymMat3 { xx: 1e-3, yy: 1e-3, zz: 1e-3, ..SymMat3::ZERO };
        let body = PlannedBody {
            name: "stand".into(),
            parent: None,
            joint: None,
            origin: Vec3::ZERO,
            rotors: Vec::new(),
            sensors: Vec::new(),
            mass: Mass { mass: 1.0, center: Vec3::ZERO, inertia },
            looks,
            drag: None,
        };
        Plan {
            name: "stand".into(),
            file: "stand.stl".into(),
            bodies: vec![body],
            rotors: Vec::new(),
            sensors: Vec::new(),
            battery: None,
            motor: None,
            part_masses: Vec::new(),
            notes: Vec::new(),
        }
    }

    #[test]
    fn hulls_and_drag_are_written() {
        let shape = Arc::new(Shape {
            name: "leg".into(),
            color: None,
            surface: Some(corner(0.1)),
            volume: None,
        });
        let pieces = vec![Piece::Hull(corner(0.05)), Piece::Hull(corner(0.1))];
        let look = |name: &str, x: f64| Look {
            name: name.into(),
            shape: Arc::clone(&shape),
            frame: Frame { position: Vec3::new(x, 0.0, 0.0), ..Frame::IDENTITY },
            collision: Collision { pieces: pieces.clone(), error: None },
        };
        let mut plan = stand(vec![look("left", 0.0), look("right", 0.2)]);
        plan.file = "stand--1.stl".into();
        plan.bodies[0].drag =
            Some(Drag { area: [0.01, 0.02, 0.03], cd: 1.1, reason: "a -- b ]]>".into() });
        // It is loaded in there.
        let files = plan.files().expect("a model that loads");
        let paths: Vec<&str> = files.files.iter().map(|file| &*file.path).collect();
        let own = ["leg", "leg_touch", "leg_touch_2"].map(|n| format!("stand_meshes/{n}.stl"));
        assert_eq!(paths, ["stand.xml", &own[0], &own[1], &own[2]], "copies share their meshes");
        assert_eq!(files.model().matches("mesh=\"leg_touch_2\"").count(), 2);
        assert!(files.model().contains("area=\"0.01 0.02 0.03\" cd=\"1.1\""));
    }

    #[test]
    fn comments_end_where_they_should() {
        for (text, expected) in [
            ("a---b.obj", "a- - -b.obj"),
            ("a -- b", "a - - b"),
            ("a----", "a- - - -"),
            ("x]]>y", "x]] >y"),
            ("\u{1b}[1m\r\n\u{ffff}é", " [1m   é"),
        ] {
            assert_eq!(comment(text), expected);
        }
        // Nothing that a file can be called ends the comment or the model.
        let mut plan = stand(Vec::new());
        plan.file = "a---\u{1b}--]]>.stl".into();
        let files = plan.files().expect("a model that loads");
        let first = files.model().lines().next().unwrap_or_default();
        assert_eq!(first, "<!-- Made by `rustaerial import` from a- - - - -]] >.stl. -->");
    }

    #[test]
    fn a_detailed_mesh_is_in_several_files() {
        // A sheet with waves of 320 x 320 squares. The limit is 200,000 triangles.
        let side = 320_u32;
        let point = |k: u32| {
            let (x, y) = (f64::from(k % (side + 1)), f64::from(k / (side + 1)));
            Vec3::new(x * 1e-3, y * 1e-3, f64::from(k % 7) * 1e-3)
        };
        let square = |k: u32| {
            let a = k / side * (side + 1) + k % side;
            [[a, a + 1, a + side + 2], [a, a + side + 2, a + side + 1]]
        };
        let surface = Surface {
            points: (0..(side + 1).pow(2)).map(point).collect(),
            triangles: (0..side * side).flat_map(square).collect(),
        };
        let shape = Arc::new(Shape {
            name: "sheet".into(),
            color: None,
            surface: Some(surface),
            volume: None,
        });
        let mut plan = stand(Vec::new());
        plan.bodies[0].looks.push(Look {
            name: "sheet".into(),
            shape,
            frame: Frame::IDENTITY,
            collision: Collision::default(),
        });
        let files = plan.files().expect("a model that loads").files;
        let sizes: Vec<usize> =
            files[1..].iter().map(|file| (file.content.len() - 84) / 50).collect();
        assert_eq!(sizes, [102_400, 102_400]);
    }
}
