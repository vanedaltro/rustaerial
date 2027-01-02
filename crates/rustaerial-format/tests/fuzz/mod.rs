//! Damaged copies of our test models, and what must hold for each of them.
//!
//! The normal tests try a fixed number of them, and `examples/fuzz.rs` as many as
//! there is time for. A seed and a number always give the same files.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use rustaerial_format::{Form, LoadError, Loaded, Loader, Memory, WrittenFile};
use rustaerial_model::State;
use rustaerial_sim::Simulation;
use serde_json::Value;

/// The first model file, with all files beside it and in folders below.
#[derive(Clone)]
struct Model {
    main: String,
    /// A file with the initial conditions of an aircraft.
    start: Option<String>,
    files: Vec<(String, Vec<u8>)>,
}

/// A damaged model.
pub struct Input {
    pub main: String,
    /// The initial conditions of an aircraft.
    pub start: Option<String>,
    pub files: Vec<(String, Vec<u8>)>,
    /// What was done to it.
    pub story: String,
    is_strict: bool,
}

/// The models to damage, with what they are made of.
pub struct Corpus {
    models: Vec<Model>,
    elements: Vec<String>,
    attributes: Vec<String>,
    values: Vec<String>,
}

/// Values that are special for some reader.
const VALUES: [&str; 40] = [
    "",
    " ",
    "0",
    "-1",
    "1",
    "3",
    "1e-300",
    "1e300",
    "1e999",
    "inf",
    "-inf",
    "nan",
    "0 0 0",
    "1 1 1",
    "0 0 0 0 0 0",
    "1e10 1e10 1e10",
    "255",
    "2147483647",
    "4294967296",
    "main",
    "world",
    "true",
    "file:",
    "../x.xml",
    // For the softness of contacts and limits, and the shape of friction cones.
    "0.02 1",
    "-1000 -10",
    "0.9 0.95 0.001 0.5 2",
    "elliptic",
    // For what sensors measure, when they do, and how they err.
    "site",
    "xbody",
    "camera",
    "0.01 -0.005",
    "16777216",
    "dist dir origin point normal depth",
    "found force torque dist pos normal tangent",
    "netforce",
    "bmi088",
    "1 2 3 deg/s/sqrt(Hz)",
    "90 deg",
    "1e-9 Hz",
];

/// Pieces that mean something in one of the formats.
const PIECES: [&[u8]; 31] = [
    b"nan",
    b"1e999",
    b"-1",
    b"0",
    b"inf",
    b"\"",
    b"<",
    b">",
    b"/>",
    b"<!--",
    b"-->",
    b"<![CDATA[",
    b"]]>",
    b"&",
    b"&#0;",
    b"&lt;",
    b"<default>",
    b"<?xml ",
    b"\xc3\xa9",
    b"\xff",
    b"\0\0\0\0",
    b"\xff\xff\xff\x7f",
    b"\0\0\xc0\x7f",
    b"\nf 1 2 3 4 5\n",
    b"/",
    b"\r",
    b"\nPROP RPM = 6000\n",
    b"\nJ CT CP\n",
    b"\n0 1\n",
    b",",
    b"(",
];

/// An aircraft in our own format.
fn converted(root: &Path) -> Model {
    let path = root.join("conformance/jsbsim/aircraft/trike/trike.xml");
    let loader = Loader::new().with_start("climb");
    let (file, _) = loader.convert_aircraft(path, "converted.xml", Form::Plain).unwrap();
    let main = file.path;
    Model { files: vec![(main.clone(), file.text.into_bytes())], main, start: None }
}

/// An aircraft for each control system that is compared with JSBSim, by the name of its file.
pub fn control_systems(root: &Path) -> Vec<(String, String)> {
    let mut all = Vec::new();
    for path in in_folder(&root.join("conformance/jsbsim/controls")) {
        let text = fs::read_to_string(&path).unwrap();
        let (_, section) = text.split_once("?>").unwrap();
        let text = format!(
            "<fdm_config name='a'><metrics/><ground_reactions/>
            <mass_balance><ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>1</emptywt></mass_balance>
            {section}</fdm_config>"
        );
        all.push((path.file_name().unwrap().to_str().unwrap().to_owned(), text));
    }
    assert!(all.len() > 2, "control systems are missing");
    all
}

/// The example with the aerodynamics of an aircraft on its body.
fn winged(root: &Path) -> Model {
    let read = |path| fs::read_to_string(root.join(path)).unwrap();
    let wing = read("conformance/jsbsim/aircraft/wing/wing.xml");
    let (_, wing) = wing.split_once("<aerodynamics>").unwrap();
    let (wing, _) = wing.split_once("</aerodynamics>").unwrap();
    let element = format!("<aerodynamics body='chassis' units='jsbsim'>{wing}</aerodynamics>");
    let drone = read("examples/quadrotor.xml").replace("</aerial>", &(element + "</aerial>"));
    let main = "winged.xml".to_owned();
    Model { files: vec![(main.clone(), drone.into_bytes())], main, start: None }
}

/// The example on a hot day, with a downburst and wind from a file.
fn windy(root: &Path) -> Model {
    let drone = fs::read_to_string(root.join("examples/quadrotor.xml")).unwrap();
    let air = "<atmosphere temperature_offset='20 K' sea_level_pressure='1000 hPa' humidity='0.5'/>\
        <wind><downburst position='90 0 0' radius='800 m' speed='9' height='50 m'/>\
        <field file='jet.csv' position='0 0 1' outside='edge'/></wind>";
    let main = "windy.xml".to_owned();
    let drone = drone.replace("</aerial>", &format!("{air}</aerial>"));
    let wind = b"t, y, z, u\n0, 0, 0, 1\n0, 1, 0, 2\n0, 0, 3, 3\n0, 1, 3, 4\n\
        2, 0, 0, 5\n2, 1, 0, 6\n2, 0, 3, 7\n2, 1, 3, 8\n";
    let files = vec![(main.clone(), drone.into_bytes()), ("jet.csv".to_owned(), wind.to_vec())];
    Model { files, main, start: None }
}

/// Splitmix64 by Sebastiano Vigna, which is in the public domain.
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut value = self.0;
        value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        value ^ (value >> 31)
    }

    /// A number below this one, which must not be zero.
    fn below(&mut self, limit: usize) -> usize {
        usize::try_from(self.next() % limit as u64).unwrap()
    }

    fn one_of<'t, T>(&mut self, items: &'t [T]) -> &'t T {
        &items[self.below(items.len())]
    }
}

impl Corpus {
    /// The models that other tests compare with MuJoCo, also those with contacts and
    /// limits, and two examples. Those with an aerial block come in both forms.
    pub fn read() -> Self {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let mut models = Vec::new();
        for folder in in_folder(&root.join("tests/models")) {
            let mut files = Vec::new();
            read_files(&folder, "", &mut files);
            for (main, _) in files.iter().filter(|(name, _)| !name.contains('/')) {
                models.push(Model { main: main.clone(), start: None, files: files.clone() });
            }
        }
        for name in ["quadrotor.xml", "waypoint_drone.xml"] {
            let example = fs::read(root.join("../../examples").join(name)).unwrap();
            models.push(Model {
                files: vec![(name.to_owned(), example)],
                start: None,
                main: name.to_owned(),
            });
        }
        let own = "../../conformance/jsbsim/aircraft";
        let aircraft =
            ["brick", "functions", "glider", "mule", "trike", "wing"].map(|it| (own, it));
        for (place, name) in aircraft.into_iter().chain([("../../examples/aircraft", "courier")]) {
            let mut files = Vec::new();
            let folder = root.join(place).join(name);
            read_files(&folder, "", &mut files);
            let main = format!("{name}.xml");
            let others: Vec<_> = files.iter().filter(|(other, _)| *other != main).collect();
            for (start, _) in others {
                models.push(Model {
                    main: main.clone(),
                    start: Some(start.clone()),
                    files: files.clone(),
                });
            }
            models.push(Model { main, start: None, files });
        }
        for (main, text) in control_systems(&root.join("../..")) {
            models.push(Model {
                files: vec![(main.clone(), text.into_bytes())],
                main,
                start: None,
            });
        }
        models.push(winged(&root.join("../..")));
        models.push(converted(&root.join("../..")));
        models.push(windy(&root.join("../..")));
        for list in ["pairs", "forces", "rest", "motion"] {
            models.extend(contact_models(&root.join(format!("tests/contact/{list}.json"))));
        }
        let plain: Vec<_> = models.iter().filter_map(plain).collect();
        models.extend(plain);
        assert!(models.len() > 20, "the models are missing");

        let mut corpus =
            Self { models, elements: Vec::new(), attributes: Vec::new(), values: Vec::new() };
        for (_, content) in corpus.models.iter().flat_map(|model| &model.files) {
            let Some(tree) = as_text(content).and_then(tree) else { continue };
            for node in tree.descendants().filter(roxmltree::Node::is_element) {
                corpus.elements.push(node.tag_name().name().to_owned());
                for attribute in node.attributes() {
                    corpus.attributes.push(attribute.name().to_owned());
                    corpus.values.push(attribute.value().to_owned());
                }
            }
        }
        for words in [&mut corpus.elements, &mut corpus.attributes, &mut corpus.values] {
            words.sort_unstable();
            words.dedup();
        }
        corpus
    }

    pub fn input(&self, seed: u64, number: u64) -> Input {
        let mut random = Random(seed.rotate_left(32) ^ number);
        let Model { main, start, mut files } = random.one_of(&self.models).clone();
        let mut story = String::new();
        for _ in 0..=random.below(4) {
            // The first file leads to the others, so it matters most.
            let is_main = random.below(2) == 0;
            let other = random.below(files.len());
            let file = files.iter().position(|(name, _)| is_main && *name == main);
            let (name, content) = &mut files[file.unwrap_or(other)];
            let is_structure = random.below(3) > 0;
            let changed = is_structure.then(|| self.change_structure(content, &mut random));
            let what = if let Some((new, what)) = changed.flatten() {
                *content = new.into_bytes();
                what
            } else {
                change_bytes(content, &mut random)
            };
            writeln!(story, "{name}: {what}").unwrap();
        }
        Input { main, start, files, story, is_strict: random.below(8) == 0 }
    }

    /// Changes elements and attributes. The result is well-formed, so that it gets
    /// past the first stage. `None` if the content is no XML.
    fn change_structure(&self, content: &[u8], random: &mut Random) -> Option<(String, String)> {
        let text = as_text(content)?;
        let tree = tree(text)?;
        let elements: Vec<_> = tree.descendants().filter(roxmltree::Node::is_element).collect();
        let one = *random.one_of(&elements);
        let two = *random.one_of(&elements);
        let mut new = text.to_owned();
        let name_end = |node: roxmltree::Node<'_, '_>| {
            let start = node.range().start + 1;
            let ends = |c: char| c.is_whitespace() || c == '/' || c == '>';
            start + text[start..].find(ends).unwrap_or(0)
        };
        let value = |random: &mut Random| {
            let value = if random.below(2) == 0 {
                *random.one_of(&VALUES)
            } else {
                random.one_of(&self.values)
            };
            let value = value.replace('&', "&amp;").replace('<', "&lt;");
            value.replace('"', "&quot;")
        };
        let attributes: Vec<_> = one.attributes().collect();
        let what = match random.below(8) {
            0 => {
                new.replace_range(one.range(), "");
                format!("without {}", one.tag_name().name())
            }
            // A copy of an element stands beside it or somewhere else.
            1 => {
                let copy = &text[one.range()];
                let count = if random.below(20) == 0 { 300 } else { 1 };
                new.insert_str(one.range().end, &copy.repeat(count));
                format!("{count} more of {}", one.tag_name().name())
            }
            2 => {
                let copy = &text[one.range()];
                let end = two.range().end;
                if text[..end].ends_with("/>") {
                    new.replace_range(
                        end - 2..end,
                        &format!(">{copy}</{}>", &text[two.range().start + 1..name_end(two)]),
                    );
                } else {
                    new.insert_str(text[..end].rfind("</").unwrap_or(end), copy);
                }
                format!("{} in {}", one.tag_name().name(), two.tag_name().name())
            }
            3 => {
                let name = random.one_of(&self.elements);
                let inside = text[one.range()].trim_end_matches("/>");
                let close =
                    text[one.range()].rfind("</").filter(|_| !text[one.range()].ends_with("/>"));
                let rest =
                    &inside[name_end(one) - one.range().start..close.unwrap_or(inside.len())];
                let rest = if close.is_some() {
                    format!("<{name}{rest}</{name}>")
                } else {
                    format!("<{name}{rest}/>")
                };
                new.replace_range(one.range(), &rest);
                format!("{} becomes {name}", one.tag_name().name())
            }
            4 | 5 if !attributes.is_empty() => {
                let attribute = random.one_of(&attributes);
                let value = value(random);
                let name = attribute.name();
                new.replace_range(attribute.range(), &format!("{name}=\"{value}\""));
                format!("{name}='{value}' in {}", one.tag_name().name())
            }
            6 if !attributes.is_empty() => {
                let attribute = random.one_of(&attributes);
                new.replace_range(attribute.range(), "");
                format!("{} without {}", one.tag_name().name(), attribute.name())
            }
            _ => {
                let name = random.one_of(&self.attributes);
                let value = value(random);
                if one.has_attribute(name.as_str()) {
                    return None;
                }
                new.insert_str(name_end(one), &format!(" {name}=\"{value}\""));
                format!("{name}='{value}' added to {}", one.tag_name().name())
            }
        };
        Some((new, what))
    }
}

/// Changes a few bytes of any file.
fn change_bytes(content: &mut Vec<u8>, random: &mut Random) -> String {
    let place = random.below(content.len() + 1);
    // Mostly small damage, so that much of the file still has a meaning.
    let most = if random.below(8) == 0 { content.len() } else { 12 };
    let end = (place + random.below(most + 1)).min(content.len());
    match random.below(6) {
        0 => {
            content.truncate(place);
            format!("cut at {place}")
        }
        1 => {
            let copy = content[place..end].to_vec();
            content.splice(end..end, copy);
            format!("bytes {place}..{end} twice")
        }
        2 if place < content.len() => {
            let bit = 1 << random.below(8);
            content[place] ^= bit;
            format!("byte {place} changed by {bit}")
        }
        3 => {
            content.drain(place..end);
            format!("without bytes {place}..{end}")
        }
        kind => {
            let piece = *random.one_of(&PIECES);
            let end = if kind == 4 { place } else { (place + piece.len()).min(content.len()) };
            content.splice(place..end, piece.iter().copied());
            format!("{:?} at {place}..{end}", String::from_utf8_lossy(piece))
        }
    }
}

impl Input {
    /// Loads the model and uses it. A panic is the only failure, apart from
    /// results that contradict themselves.
    pub fn check(self) -> bool {
        let files = memory(&self.files);
        let loader = Loader::new().with_files(&files);
        let loader = match &self.start {
            Some(start) => loader.with_start(start),
            None => loader,
        };
        if let Ok((document, _)) = loader.read_document(&self.main) {
            for form in [Form::Portable, Form::Plain] {
                let mut files = self.files.clone();
                replace(&mut files, document.converted(form));
                let files = memory(&files);
                if let Err(LoadError { report }) =
                    Loader::new().with_files(&files).read_document(&self.main)
                {
                    panic!("the {form:?} form cannot be read again:\n{report}");
                }
            }
        }
        let loader = if self.is_strict { loader.strict() } else { loader };
        match loader.load_file(&self.main) {
            Ok(loaded) => {
                assert!(!self.is_strict || loaded.warnings.is_empty());
                check_model(&loaded);
                true
            }
            Err(LoadError { report }) => {
                assert!(report.has_errors() && !report.to_string().is_empty());
                false
            }
        }
    }
}

fn check_model(loaded: &Loaded) {
    let Loaded { model, builder, scene, .. } = loaded;
    assert_eq!(scene.joint_limits.len(), model.joints().len());
    assert!(model.bodies().iter().all(|body| body.mass.mass.is_finite()));
    // The numbers may be too large for 32 bit, but then it says so.
    let _ = builder.build::<f32>();
    let state = State::new(model);
    for key in &scene.keyframes {
        assert_eq!(key.positions.len(), state.positions.len());
        assert_eq!(key.velocities.len(), state.velocities.len());
    }
    // Rotors need control values to have an effect.
    let mut simulation = Simulation::new(Arc::new(model.clone()), 1).unwrap();
    let state = State { controls: vec![0.5; state.controls.len()], ..state };
    simulation.states_mut().store(0, &state).unwrap();
    simulation.settle_rotors().unwrap();
    // Hundreds of bodies in one place touch at 100 000 points and more. MuJoCo has no
    // memory for that, and here it takes minutes, which says nothing about the reader.
    let steps = if model.shape_pairs().len() <= 1000 { 2 } else { 0 };
    // It may say that the result is not finite.
    let _ = simulation.step(steps);
}

fn in_folder(folder: &Path) -> Vec<PathBuf> {
    let mut paths: Vec<_> = fs::read_dir(folder).unwrap().map(|e| e.unwrap().path()).collect();
    // Systems list files in different orders.
    paths.sort();
    paths
}

fn read_files(folder: &Path, around: &str, files: &mut Vec<(String, Vec<u8>)>) {
    for path in in_folder(folder) {
        let name = format!("{around}{}", path.file_name().unwrap().to_str().unwrap());
        if path.is_dir() {
            read_files(&path, &format!("{name}/"), files);
        } else if name != "compiled.json" {
            files.push((name, fs::read(&path).unwrap()));
        }
    }
}

/// The models of the tests with contacts, limits and friction loss.
fn contact_models(path: &Path) -> Vec<Model> {
    let cases: BTreeMap<String, Value> =
        serde_json::from_str(&fs::read_to_string(path).unwrap()).unwrap();
    // Another model attaches it.
    let part = cases.get("part.xml").and_then(Value::as_str);
    let part = part.map(|text| ("part.xml".to_owned(), text.as_bytes().to_vec()));
    let texts = cases.values().filter_map(|case| case["xml"].as_str());
    let main = "main.xml".to_owned();
    let model = |text: &str| Model {
        main: main.clone(),
        start: None,
        files: [(main.clone(), text.as_bytes().to_vec())].into_iter().chain(part.clone()).collect(),
    };
    texts.map(model).collect()
}

/// The same model with a plain aerial block, if it has one in CDATA.
fn plain(model: &Model) -> Option<Model> {
    let text = |files: &[(String, Vec<u8>)]| {
        let main = files.iter().find(|(name, _)| *name == model.main)?;
        as_text(&main.1).map(str::to_owned)
    };
    if !text(&model.files)?.contains("<![CDATA[") {
        return None;
    }
    let files = memory(&model.files);
    let (document, _) = Loader::new().with_files(&files).read_document(&model.main).ok()?;
    let mut model = model.clone();
    replace(&mut model.files, document.converted(Form::Plain));
    // With prefixes that are declared far from where they are used.
    let (_, main) = model.files.iter_mut().find(|(name, _)| *name == model.main)?;
    let changed = as_text(main)?.replacen("<mujoco", "<mujoco xmlns:o='urn:o'", 1).replacen(
        "<aerial",
        "<aerial o:a='1'",
        1,
    );
    *main = changed.into_bytes();
    Some(model)
}

fn memory(files: &[(String, Vec<u8>)]) -> Memory {
    files.iter().fold(Memory::new(), |all, (name, content)| all.with(name, content.clone()))
}

fn replace(files: &mut [(String, Vec<u8>)], written: Vec<WrittenFile>) {
    for WrittenFile { path, text } in written {
        // The same file can be there under another path, such as `./main.xml`.
        if let Some((_, content)) = files.iter_mut().find(|(name, _)| *name == path) {
            *content = text.into_bytes();
        }
    }
}

fn as_text(content: &[u8]) -> Option<&str> {
    std::str::from_utf8(content).ok().filter(|text| text.contains('<'))
}

fn tree(text: &str) -> Option<roxmltree::Document<'_>> {
    roxmltree::Document::parse(text).ok()
}
