//! Files with triangles: names, places, colours and volumes against closed forms, what is
//! repaired, and what must be refused.

use std::error::Error;
use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;

use rustaerial_cad::{
    Assembly, CadError, Mass, Settings, UnitSource, Watch, import, plan, read, read_bytes,
};
use rustaerial_math::Vec3;

type TestResult = Result<(), Box<dyn Error>>;
type Triangles = Vec<[Vec3<f64>; 3]>;

fn in_unit(unit: &str) -> Settings {
    Settings::from_toml(&format!("unit = {{ length = \"{unit}\" }}")).expect("settings")
}

fn load(name: &str, bytes: impl AsRef<[u8]>, unit: &str) -> Result<Assembly, CadError> {
    read_bytes(name, bytes.as_ref(), &in_unit(unit), &Watch::default())
}

fn assert_close(found: f64, expected: f64, tolerance: f64, what: &str) {
    let error = (found - expected).abs();
    assert!(error <= tolerance * expected.abs(), "{what} is {found} instead of {expected}");
}

fn notes(assembly: &Assembly) -> String {
    let notes: Vec<String> = assembly.notes.iter().map(ToString::to_string).collect();
    notes.join("\n")
}

/// The mass of the only shape at a density of one.
fn volume(assembly: &Assembly) -> Option<Mass> {
    assert_eq!(assembly.shapes.len(), 1);
    assembly.shapes[0].volume
}

/// A block with its lowest corner at `at`.
fn block(at: [f64; 3], size: [f64; 3]) -> Triangles {
    let corner = |n: usize| {
        let side = |k: usize| if n >> k & 1 == 1 { at[k] + size[k] } else { at[k] };
        Vec3::new(side(0), side(1), side(2))
    };
    let sides =
        [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let sides = sides.map(|side| side.map(corner));
    sides.into_iter().flat_map(|[a, b, c, d]| [[a, b, c], [a, c, d]]).collect()
}

/// A cylinder along z that stands on the origin.
fn cylinder(radius: f64, height: f64, sides: usize) -> Triangles {
    let mut found = Triangles::new();
    #[allow(clippy::cast_precision_loss)]
    let corner = |k: usize, z: f64| {
        let angle = TAU * (k % sides) as f64 / sides as f64;
        Vec3::new(radius * angle.cos(), radius * angle.sin(), z)
    };
    let (bottom, top) = (Vec3::ZERO, Vec3::new(0.0, 0.0, height));
    for k in 0..sides {
        let [a, b] = [k, k + 1].map(|k| corner(k, 0.0));
        let [c, d] = [k, k + 1].map(|k| corner(k, height));
        found.extend([[bottom, b, a], [a, b, d], [a, d, c], [top, c, d]]);
    }
    found
}

fn turned(triangles: Triangles) -> Triangles {
    triangles.into_iter().map(|[a, b, c]| [a, c, b]).collect()
}

/// A binary STL file.
fn stl(triangles: &[[Vec3<f64>; 3]]) -> Vec<u8> {
    let mut bytes = vec![b' '; 80];
    bytes.extend(u32::try_from(triangles.len()).expect("few").to_le_bytes());
    for triangle in triangles {
        bytes.extend([0; 12]);
        for corner in triangle {
            let corner: Vec3<f32> = corner.cast();
            bytes.extend(corner.to_array().into_iter().flat_map(f32::to_le_bytes));
        }
        bytes.extend([0; 2]);
    }
    bytes
}

/// Corners and faces of an OBJ file. Each face has corners of its own.
fn obj(triangles: &[[Vec3<f64>; 3]]) -> String {
    let mut text = String::new();
    for triangle in triangles {
        for corner in triangle {
            let _ = writeln!(text, "v {} {} {}", corner.x, corner.y, corner.z);
        }
        text += "f -3 -2 -1\n";
    }
    text
}

#[test]
fn a_cylinder_has_the_mass_of_its_formula() -> TestResult {
    let (radius, height) = (20.0, 50.0);
    let triangles = cylinder(radius, height, 128);
    let volume = PI * radius * radius * height * 1e-9;
    let across = volume * (3.0 * radius * radius + height * height) / 12.0 * 1e-6;
    let along = volume * radius * radius / 2.0 * 1e-6;
    for (name, bytes) in [("a.stl", stl(&triangles)), ("a.obj", obj(&triangles).into_bytes())] {
        let assembly = load(name, bytes, "mm")?;
        assert!(assembly.notes.is_empty(), "{}", notes(&assembly));
        let own = self::volume(&assembly).ok_or("no volume")?;
        // 128 sides have 0.04 percent less than a circle.
        assert_close(own.mass, volume, 5e-4, "the volume");
        assert!((own.center - Vec3::new(0.0, 0.0, 0.025)).norm() < 1e-9);
        assert_close(own.inertia.xx, across, 1e-3, "xx");
        assert_close(own.inertia.yy, across, 1e-3, "yy");
        assert_close(own.inertia.zz, along, 1e-3, "zz");
    }
    Ok(())
}

#[test]
fn a_wall_is_a_shell() -> TestResult {
    // An open pipe has only its round side: m r² along its axis, and m (r²/2 + h²/12) across.
    let (radius, height, wall) = (0.03, 0.1, 0.001);
    let pipe: Triangles = cylinder(radius, height, 256)
        .into_iter()
        .filter(|[a, ..]| a.x != 0.0 || a.y != 0.0)
        .collect();
    let bytes = obj(&pipe);
    let mut settings = in_unit("m");
    let assembly = load("pipe.obj", &bytes, "m")?;
    assert_eq!(volume(&assembly), None);
    let text = notes(&assembly);
    assert!(text.contains("not closed: 512 edges") && text.contains("'wall'"), "{text}");
    let error = plan(&assembly, &settings).expect_err("it has no mass").to_string();
    assert!(error.contains("no known volume"), "{error}");

    let set = "[[part]]\npath = \"pipe\"\nwall = 0.001\ndensity = 1000";
    settings.parts = Settings::from_toml(set)?.parts;
    let mass = plan(&assembly, &settings)?.bodies[0].mass;
    let expected = 1000.0 * TAU * radius * height * wall;
    assert_close(mass.mass, expected, 1e-4, "the mass");
    assert_close(mass.inertia.zz, expected * radius * radius, 2e-4, "zz");
    let across = expected * (radius * radius / 2.0 + height * height / 12.0);
    assert_close(mass.inertia.xx, across, 2e-4, "xx");
    assert!((mass.center.z - 0.05).abs() < 1e-12);

    // The convex hull is the full cylinder. A given mass is then spread evenly in it.
    settings.parts[0].wall = None;
    settings.parts[0].hull = true;
    settings.parts[0].mass = Some(2.0);
    let mass = plan(&assembly, &settings)?.bodies[0].mass;
    assert_close(mass.mass, 2.0, 1e-12, "the mass");
    assert_close(mass.inertia.zz, radius * radius, 2e-4, "zz");
    // One of both has to say how the mass is spread.
    settings.parts[0].hull = false;
    let error = plan(&assembly, &settings).expect_err("nobody knows where").to_string();
    assert!(error.contains("'hull' or 'wall'"), "{error}");
    settings.parts[0].hull = true;
    settings.parts[0].wall = Some(0.001);
    assert!(plan(&assembly, &settings).is_err(), "both at once");

    // Walls that would not fit into the part.
    let mut settings = in_unit("m");
    settings.parts = Settings::from_toml("[[part]]\npath = \"box\"\nwall = 0.2")?.parts;
    let solid = load("box.obj", obj(&block([0.0; 3], [1.0; 3])), "m")?;
    let error = plan(&solid, &settings).expect_err("too thick").to_string();
    assert!(error.contains("part 'box'") && error.contains("'wall'"), "{error}");
    Ok(())
}

#[test]
fn repairs_give_the_volume_again_and_are_said() -> TestResult {
    let whole = block([0.0; 3], [2.0, 1.0, 1.0]);
    let check = |triangles: Triangles, expected: f64, said: &str| -> TestResult {
        let assembly = load("part.obj", obj(&triangles), "m")?;
        let text = notes(&assembly);
        assert!(text.contains(said), "'{said}' is not in: {text}");
        let own = volume(&assembly).ok_or(text)?;
        assert_close(own.mass, expected, 1e-12, said);
        assert!(own.inertia.xx > 0.0);
        Ok(())
    };
    // Some triangles face inwards, or all of them.
    let mut some = whole.clone();
    some[3].swap(0, 1);
    some[8].swap(0, 1);
    check(some, 2.0, "had 2 triangles turned")?;
    check(turned(whole.clone()), 2.0, "had 1 closed surface turned")?;
    // Written twice, and written from both sides.
    check([whole.clone(), whole.clone()].concat(), 2.0, "had 12 triangles twice")?;
    check([whole.clone(), turned(whole.clone())].concat(), 2.0, "had 12 triangles twice")?;
    // A corner in the middle of an edge of the triangles beside it.
    let mut stepped = whole.clone();
    let [a, b, c] = stepped.remove(0);
    let middle = (a + b) * 0.5;
    stepped.extend([[a, middle, c], [middle, b, c]]);
    check(stepped, 2.0, "had 1 edge with corners of other triangles")?;
    // A corner that is almost where the others are.
    let mut near = whole.clone();
    near[0][0] += Vec3::splat(1e-8);
    let assembly = load("part.obj", obj(&near), "m")?;
    assert!(notes(&assembly).contains("had 1 corner joined"), "{}", notes(&assembly));
    assert_close(volume(&assembly).ok_or("no volume")?.mass, 2.0, 1e-7, "the volume");

    // A hollow is written with triangles that face into it.
    let inner = block([0.5, 0.25, 0.25], [1.0, 0.5, 0.5]);
    let hollow = load("part.obj", obj(&[whole.clone(), turned(inner.clone())].concat()), "m")?;
    assert!(hollow.notes.is_empty(), "{}", notes(&hollow));
    assert_close(volume(&hollow).ok_or("no volume")?.mass, 1.75, 1e-12, "a hollow block");
    // If they face out of it, it is a solid in a solid, which fills nothing more.
    check([whole.clone(), inner.clone()].concat(), 2.0, "count once")?;
    // Something loose in the hollow.
    let loose = block([0.8, 0.4, 0.4], [0.1, 0.1, 0.1]);
    let all = [whole.clone(), turned(inner), loose].concat();
    assert_close(
        volume(&load("part.obj", obj(&all), "m")?).ok_or("no volume")?.mass,
        1.751,
        1e-12,
        "a hollow block with something in it",
    );
    // Two blocks beside each other, and two that share some of their volume.
    let beside = [whole.clone(), block([2.0, 0.0, 0.0], [1.0; 3])].concat();
    let beside = load("part.obj", obj(&beside), "m")?;
    assert!(beside.notes.is_empty(), "{}", notes(&beside));
    assert_close(volume(&beside).ok_or("no volume")?.mass, 3.0, 1e-12, "two blocks");
    check([whole.clone(), block([1.5, 0.5, 0.5], [1.0; 3])].concat(), 3.0, "count twice")?;
    // A rod through the block, of which no corner is in the other.
    let rod = block([0.9, 0.4, -1.0], [0.2, 0.2, 3.0]);
    check([whole.clone(), rod].concat(), 2.12, "up to 120000 cm3 of its volume can count twice")?;
    // A pin that fits into the hole of a plate goes through nothing.
    let around = [
        block([0.0, 0.0, 0.0], [1.0, 3.0, 0.5]),
        block([2.0, 0.0, 0.0], [1.0, 3.0, 0.5]),
        block([1.0, 0.0, 0.0], [1.0, 1.0, 0.5]),
        block([1.0, 2.0, 0.0], [1.0, 1.0, 0.5]),
        block([1.0, 1.0, -1.0], [1.0, 1.0, 3.0]),
    ];
    let fitted = load("part.obj", obj(&around.concat()), "m")?;
    assert!(!notes(&fitted).contains("twice;"), "{}", notes(&fitted));

    // What has no answer is not guessed: a missing side, a band with one side, a sheet.
    let open = load("part.obj", obj(&whole[1..]), "m")?;
    assert_eq!(volume(&open), None);
    assert!(notes(&open).contains("not closed: 3 edges"), "{}", notes(&open));
    // The message for a vehicle without a mass has the reason, and not the first note.
    let text = format!("mtllib none.mtl\n{}", obj(&whole[1..]));
    let open = load("part.obj", text, "m")?;
    assert!(open.notes.len() > 1 && !open.notes[0].text.contains("volume"));
    let error = plan(&open, &in_unit("m")).expect_err("no mass").to_string();
    assert!(error.contains("part 'part'") && error.contains("not closed"), "{error}");
    let ring = |k: usize| {
        let angle = TAU * f64::from(u32::try_from(k).expect("small")) / 8.0;
        let (out, up) = ((angle / 2.0).cos() * 0.2, (angle / 2.0).sin() * 0.2);
        let at = |side: f64| {
            let radius = 1.0 + side * out;
            Vec3::new(radius * angle.cos(), radius * angle.sin(), side * up)
        };
        [at(-1.0), at(1.0)]
    };
    let mut band = Triangles::new();
    for k in 0..8 {
        let ([a, b], [mut c, mut d]) = (ring(k), ring((k + 1) % 8));
        if k == 7 {
            std::mem::swap(&mut c, &mut d);
        }
        band.extend([[a, b, c], [b, d, c]]);
    }
    let band = load("band.obj", obj(&band), "m")?;
    assert_eq!(volume(&band), None);
    let empty = load("part.obj", "v 0 0 0\nv 1 0 0\nv 2 0 0\nf 1 2 3\n", "m")?;
    assert!(empty.shapes.is_empty());
    assert!(notes(&empty).contains("without an area"), "{}", notes(&empty));
    Ok(())
}

#[test]
fn an_stl_text_can_have_several_solids() -> TestResult {
    let mut text = String::new();
    let solids = [
        ("left leg", block([0.0; 3], [10.0; 3])),
        ("nothing", Vec::new()),
        ("right leg", block([20.0, 0.0, 0.0], [10.0, 10.0, 20.0])),
        ("right leg", block([20.0, 0.0, 0.0], [10.0, 10.0, 20.0])),
    ];
    for (name, triangles) in solids {
        let _ = write!(text, "solid {name}\r\n");
        for [a, b, c] in triangles {
            text += "facet normal 0 0 0\r\nouter loop\r\n";
            for corner in [a, b, c] {
                let _ = write!(text, "vertex {} {} {:e}\r\n", corner.x, corner.y, corner.z);
            }
            text += "endloop\r\nendfacet\r\n";
        }
        let _ = write!(text, "endsolid {name}\r\n");
    }
    let assembly = load("legs.stl", &text, "cm")?;
    let paths: Vec<&str> = assembly.parts.iter().map(|part| &*part.path).collect();
    assert_eq!(paths, ["left leg", "nothing", "right leg", "right leg#2"]);
    let volumes: Vec<Option<f64>> = (0..4)
        .map(|index| assembly.shape_of(index)?.volume.map(|own| (own.mass * 1e9).round()))
        .collect();
    assert_eq!(volumes, [Some(1e6), None, Some(2e6), Some(2e6)]);
    let text = notes(&assembly);
    assert!(text.contains("part 'nothing': has no triangles"), "{text}");
    assert!(text.contains("part 'right leg#2': has the same shape at the same place"), "{text}");
    Ok(())
}

#[test]
fn an_obj_file_has_objects_groups_and_colours() -> TestResult {
    let folder = tempfile::tempdir()?;
    let mut text = String::from("mtllib my colours.mtl missing.mtl\nmtllib ../secret.mtl\n");
    let place = |at: f64| obj(&block([at, 0.0, 0.0], [1.0; 3]));
    let _ = write!(text, "o arm\nusemtl red\n{}", place(0.0));
    let _ = write!(text, "o body\ng plate\nusemtl blue\n{}", place(2.0));
    let _ = write!(text, "g screw\n{}", place(4.0));
    // Two halves with a colour each, which are only closed together.
    let halves = block([6.0, 0.0, 0.0], [1.0; 3]);
    let _ = write!(text, "g\nusemtl red\n{}", obj(&halves[..5]));
    let _ = write!(text, "g blue half\nusemtl blue\n{}", obj(&halves[5..]));
    std::fs::write(folder.path().join("a.obj"), text)?;
    std::fs::write(folder.path().join("my colours.mtl"), "newmtl other\nKd 0 1 0\n")?;
    // The line is one name with spaces, or several names.
    std::fs::write(folder.path().join("my"), "newmtl red\nKd 0.8 0.1 0 # like a rose\n")?;
    std::fs::write(folder.path().join("colours.mtl"), "newmtl blue\r\nKd 0 0.1 9\r\n")?;

    let assembly = read(folder.path().join("a.obj"), &in_unit("mm"), &Watch::default())?;
    let parts: Vec<(&str, Option<[f64; 3]>)> = (0..assembly.parts.len())
        .map(|index| {
            let shape = assembly.shape_of(index);
            (&*assembly.parts[index].path, shape.and_then(|shape| shape.color))
        })
        .collect();
    let (red, blue) = (Some([0.8, 0.1, 0.0]), Some([0.0, 0.1, 1.0]));
    let expected = [
        ("arm", red),
        ("body", None),
        ("body/plate", blue),
        ("body/screw", blue),
        ("body/body", blue),
    ];
    assert_eq!(parts, expected);
    for shape in &assembly.shapes {
        assert_close(shape.volume.ok_or("no volume")?.mass, 1e-9, 1e-9, &shape.name);
    }
    let text = notes(&assembly);
    assert!(text.contains("only closed together"), "{text}");
    assert!(text.contains("'missing.mtl'"), "{text}");
    assert!(text.contains("'../secret.mtl'") && text.contains("not inside"), "{text}");
    Ok(())
}

/// A glTF file with one block of 1 x 2 x 3 along the axes of the file, and these nodes.
fn gltf(nodes: &str, uri: Option<&str>) -> (String, Vec<u8>) {
    let mut data = Vec::new();
    let triangles = block([0.0; 3], [1.0, 2.0, 3.0]);
    for corner in triangles.iter().flatten() {
        let corner: Vec3<f32> = corner.cast();
        data.extend(corner.to_array().into_iter().flat_map(f32::to_le_bytes));
    }
    for index in 0..36_u16 {
        data.extend(index.to_le_bytes());
    }
    let uri = uri.map_or(String::new(), |uri| format!("\"uri\": \"{uri}\", "));
    let size = data.len();
    let text = format!(
        r#"{{"asset": {{"version": "2.0"}}, "scene": 0, "scenes": [{{"nodes": [0]}}],
        "nodes": [{nodes}],
        "materials": [{{"name": "paint",
            "pbrMetallicRoughness": {{"baseColorFactor": [1, 0.21404114, 0, 1]}}}}],
        "meshes": [{{"name": "block", "primitives": [
            {{"attributes": {{"POSITION": 0}}, "indices": 1, "material": 0}}]}}],
        "accessors": [
            {{"bufferView": 0, "componentType": 5126, "count": 36, "type": "VEC3"}},
            {{"bufferView": 1, "componentType": 5123, "count": 36, "type": "SCALAR"}}],
        "bufferViews": [{{"buffer": 0, "byteLength": 432}},
            {{"buffer": 0, "byteOffset": 432, "byteLength": 72}}],
        "buffers": [{{{uri}"byteLength": {size}}}]}}"#
    );
    (text, data)
}

fn glb(text: &str, data: &[u8]) -> Vec<u8> {
    let mut text = text.as_bytes().to_vec();
    text.resize(text.len().next_multiple_of(4), b' ');
    let mut bytes = b"glTF\x02\0\0\0".to_vec();
    let size = |bytes: &[u8]| u32::try_from(bytes.len()).expect("small").to_le_bytes();
    bytes.extend(u32::try_from(28 + text.len() + data.len()).expect("small").to_le_bytes());
    for (kind, part) in [(b"JSON", &text[..]), (b"BIN\0", data)] {
        bytes.extend(size(part));
        bytes.extend(kind);
        bytes.extend(part);
    }
    bytes
}

const NODES: &str = r#"
    {"name": "drone", "children": [1, 2, 3, 4, 5]},
    {"name": "leg", "mesh": 0, "translation": [10, 0, 0]},
    {"name": "leg", "mesh": 0, "translation": [0, 10, 0],
        "rotation": [0, 0.70710678, 0, 0.70710678]},
    {"name": "big", "mesh": 0, "scale": [2, 2, 2]},
    {"mesh": 0, "matrix": [-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 7, 1]},
    {"name": "camera"}"#;

#[test]
fn a_gltf_file_has_nodes_copies_and_colours() -> TestResult {
    let (text, data) = gltf(NODES, None);
    let settings = Settings::default();
    let assembly = read_bytes("drone.glb", &glb(&text, &data), &settings, &Watch::default())?;
    assert_eq!(assembly.unit, UnitSource::File);
    assert!(assembly.notes.is_empty(), "{}", notes(&assembly));
    let paths: Vec<&str> = assembly.parts.iter().map(|part| &*part.path).collect();
    // The node without a name is called as its mesh, and the camera is no part.
    assert_eq!(paths, ["drone", "leg", "leg#2", "big", "block"]);
    assert_eq!(assembly.shapes.len(), 3, "copies share a shape, and stretched ones do not");
    assert_eq!(assembly.parts[1].shape, assembly.parts[2].shape);
    // 0.214 of the light is half of the steps between black and white.
    assert_eq!(assembly.shapes[0].color, Some([1.0, 0.5, 0.0]));

    // In the file the block is 1 long, 2 high and goes 3 towards the viewer. Here z is up,
    // so its middle is at (0.5, -1.5, 1).
    let centers = [
        (1, 6.0, [10.5, -1.5, 1.0]),
        // Turned by a quarter about the axis that points up.
        (2, 6.0, [1.5, 0.5, 11.0]),
        (3, 48.0, [1.0, -3.0, 2.0]),
        (4, 6.0, [-0.5, -8.5, 1.0]),
    ];
    for (index, volume, center) in centers {
        let shape = assembly.shape_of(index).ok_or("no shape")?;
        let own = shape.volume.ok_or("no volume")?.placed(&assembly.parts[index].frame);
        assert_close(own.mass, volume, 1e-7, paths[index]);
        assert!((own.center - Vec3::from_array(center)).norm() < 1e-6, "{index}: {own:?}");
        // The side of 1 is along x, except for the one that is turned.
        let [x, y] = [own.inertia.xx, own.inertia.yy];
        assert_eq!(x > y, index != 2, "{index}: {own:?}");
        // The triangles are where the volume is, and still face outwards.
        let [low, high] =
            shape.surface.as_ref().ok_or("no surface")?.bounds(&assembly.parts[index].frame);
        assert!(((low + high) * 0.5 - own.center).norm() < 1e-6);
    }
    // The unit can be replaced, for a file that was written in mm.
    let assembly = load("drone.glb", glb(&text, &data), "mm")?;
    assert_close(assembly.shapes[0].volume.ok_or("no volume")?.mass, 6e-9, 1e-7, "mm");
    Ok(())
}

#[test]
fn a_gltf_file_finds_only_what_is_beside_it() -> TestResult {
    let folder = tempfile::tempdir()?;
    let inside = folder.path().join("in");
    std::fs::create_dir(&inside)?;
    let write = |uri: &str| {
        let (text, data) = gltf(NODES, Some(uri));
        std::fs::write(inside.join("my data.bin"), &data)?;
        std::fs::write(folder.path().join("secret.bin"), &data)?;
        std::fs::write(inside.join("a.gltf"), text)
    };
    let open = || read(inside.join("a.gltf"), &Settings::default(), &Watch::default());
    write("my%20data.bin")?;
    assert_eq!(open()?.parts.len(), 5);
    for uri in ["../secret.bin", "%2e%2e/secret.bin", "/etc/passwd", "https://a.b/c.bin", "none"] {
        write(uri)?;
        let error = open().expect_err(uri).to_string();
        assert!(error.contains("a.gltf: names the file") && error.contains("(.glb)"), "{error}");
    }
    // From memory, nothing is looked for.
    let (text, _) = gltf(NODES, Some("my%20data.bin"));
    assert!(load("a.gltf", text, "m").is_err());
    Ok(())
}

#[test]
fn impossible_gltf_files_are_refused() {
    let (text, data) = gltf(NODES, None);
    let refused = |change: [&str; 2]| {
        assert!(text.contains(change[0]), "{}", change[0]);
        let bytes = glb(&text.replace(change[0], change[1]), &data);
        load("a.glb", bytes, "m").expect_err(change[1]).to_string()
    };
    let cases = [
        (["\"2.0\"", "\"1.0\""], "glTF 2"),
        (["\"scene\": 0", "\"extensionsRequired\": [\"KHR_draco\"]"], "'KHR_draco'"),
        (["\"children\": [1", "\"children\": [0"], "in themselves"),
        (["\"children\": [1", "\"children\": [99"], "does not exist"),
        (["\"byteLength\": 432", "\"byteLength\": 431"], "beyond the end"),
        (["\"byteOffset\": 432", "\"byteOffset\": 18446744073709551615"], "beyond the end"),
        (["\"count\": 36, \"type\": \"VEC3\"", "\"count\": 1, \"type\": \"VEC3\""], "corner"),
        (["\"count\": 36, \"type\": \"SCALAR\"", "\"count\": 99999999, \"type\": \"SCALAR\""], ""),
        (["\"VEC3\"", "\"VEC2\""], "unusual"),
        (["\"mesh\": 0, \"matrix\"", "\"mesh\": 7, \"matrix\""], "mesh"),
        (["[2, 2, 2]", "[1e300, 1e300, 1e300]"], "'big'"),
        (["\"nodes\": [\n", "\"nodes\": 3, \"x\": [\n"], "not valid"),
    ];
    for (change, expected) in cases {
        let error = refused(change);
        assert!(error.starts_with("a.glb: ") && error.contains(expected), "{error}");
    }
    // Something stretched to nothing is only left out.
    let flat = glb(&text.replace("[2, 2, 2]", "[2, 2, 0]"), &data);
    let assembly = load("a.glb", flat, "m").expect("the others can be read");
    assert!(notes(&assembly).contains("part 'big': is stretched to a size of zero"));
}

#[test]
fn limits_hold_for_triangles_too() {
    let (text, data) = gltf(NODES, None);
    let files =
        [("a.glb", glb(&text, &data)), ("a.obj", obj(&block([0.0; 3], [1.0; 3])).into_bytes())];
    for (name, bytes) in &files {
        let mut settings = in_unit("m");
        settings.limits.triangles = 11;
        let error = read_bytes(name, bytes, &settings, &Watch::default()).expect_err(name);
        assert!(error.to_string().contains("11 triangles"), "{error}");
        let watch = Watch::default();
        watch.cancel();
        assert!(read_bytes(name, bytes, &in_unit("m"), &watch).is_err());
    }
    let mut settings = in_unit("m");
    settings.limits.parts = 3;
    let error = read_bytes("a.glb", &files[0].1, &settings, &Watch::default()).expect_err("parts");
    assert!(error.to_string().contains("3 parts"), "{error}");
}

/// Triangles without an area are left out of the shape, but looking at them takes time and
/// memory too. Each node that shows them again counts.
#[test]
fn copies_of_triangles_without_an_area_count_too() {
    let nodes: Vec<String> =
        (0..4).map(|own| format!("{{\"mesh\": 0, \"scale\": [{0}, {0}, {0}]}}", own + 1)).collect();
    let list = nodes.join(",");
    let (text, _) = gltf(&list, None);
    let text = text.replace("\"nodes\": [0]", "\"nodes\": [0, 1, 2, 3]");
    let nothing = glb(&text, &[0; 504]);
    let mut settings = in_unit("m");
    let read = |settings: &Settings| read_bytes("a.glb", &nothing, settings, &Watch::default());
    settings.limits.triangles = 48;
    assert!(read(&settings).is_ok(), "four times twelve");
    settings.limits.triangles = 47;
    let error = read(&settings).expect_err("one too many").to_string();
    assert!(error.contains("47 triangles"), "{error}");
}

/// A line of the file can name any number of files, and each can be large.
#[test]
fn an_obj_file_reads_its_materials_once_and_only_so_many() -> TestResult {
    let folder = tempfile::tempdir()?;
    let path = folder.path().join("a.obj");
    let shape = obj(&block([0.0; 3], [1.0; 3]));
    let mut settings = in_unit("mm");
    settings.limits.bytes = 5_000;
    let read = |head: &str| -> Result<Assembly, Box<dyn std::error::Error>> {
        std::fs::write(&path, format!("{head}\nusemtl red\n{shape}"))?;
        Ok(read(&path, &settings, &Watch::default())?)
    };
    // Together, 40 times the same file would be more than is allowed.
    let red = format!("newmtl red\nKd 1 0 0\n{}", "# red\n".repeat(100));
    std::fs::write(folder.path().join("red.mtl"), red)?;
    let assembly = read(&format!("mtllib {}", "red.mtl ".repeat(40)))?;
    assert_eq!(assembly.shapes[0].color, Some([1.0, 0.0, 0.0]));
    assert_eq!(assembly.notes, []);

    // Missing ones are one note, however many there are.
    let names: Vec<String> = (0..300).map(|own| format!("m{own}.mtl")).collect();
    let assembly = read(&format!("mtllib {}", names.join(" ")))?;
    let text = notes(&assembly);
    assert!(text.contains("'m0.mtl'") && text.contains("more"), "{text}");
    assert!(text.contains("more than 100 files with materials"), "{text}");
    assert_eq!(assembly.notes.len(), 2, "{text}");
    Ok(())
}

/// The name of a group was copied and compared for each face behind it.
#[test]
fn long_names_of_an_obj_file_take_no_time() -> TestResult {
    let name = "n".repeat(2_000_000);
    let mut text = String::from("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n");
    let _ = write!(text, "g {name}\nusemtl {name}\n");
    text += &"f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n".repeat(20_000);
    let started = std::time::Instant::now();
    let assembly = load("a.obj", text, "m")?;
    // It was more than a minute, and is much less than a second.
    assert!(started.elapsed().as_secs() < 20, "{:?}", started.elapsed());
    let longest = assembly.parts.iter().map(|part| part.path.len()).max();
    assert!(longest < Some(200), "{longest:?}");
    Ok(())
}

/// A flat outline between two heights. The outline can cross itself, and its cover is a fan.
fn prism(outline: &[[f64; 2]], height: f64) -> Triangles {
    let at = |own: usize, z: f64| {
        let [x, y] = outline[own % outline.len()];
        Vec3::new(x, y, z)
    };
    let mut triangles = Triangles::new();
    for own in 0..outline.len() {
        let [a, b] = [at(own, 0.0), at(own + 1, 0.0)];
        let [c, d] = [at(own + 1, height), at(own, height)];
        triangles.extend([[a, b, c], [a, c, d]]);
        if own > 0 && own + 1 < outline.len() {
            triangles.push([at(0, 0.0), b, a]);
            triangles.push([at(0, height), d, c]);
        }
    }
    triangles
}

/// One closed surface can count something twice too, not only several that are in each other.
#[test]
fn a_surface_that_goes_through_itself_is_noted() -> TestResult {
    let through = |triangles: Triangles| -> Result<bool, CadError> {
        let assembly = load("a.stl", stl(&triangles), "mm")?;
        Ok(notes(&assembly).contains("1 closed surface that goes through itself"))
    };
    // An arm that comes back through its beginning.
    let arm: [[f64; 2]; 10] = [
        [0.0, 0.0],
        [100.0, 0.0],
        [100.0, 60.0],
        [40.0, 60.0],
        [40.0, -40.0],
        [60.0, -40.0],
        [60.0, 40.0],
        [80.0, 40.0],
        [80.0, 20.0],
        [0.0, 20.0],
    ];
    assert!(through(prism(&arm, 20.0))?);
    // Two lobes of which one counts as less than nothing.
    assert!(through(prism(&[[0.0, 0.0], [100.0, 100.0], [100.0, 0.0], [0.0, 30.0]], 20.0))?);

    // Sharp corners, thin walls and fine meshes are no reason.
    assert!(!through(prism(&[[0.0, 0.0], [100.0, 0.0], [100.0, 1.0], [0.0, 0.5]], 20.0))?);
    assert!(!through(cylinder(30.0, 0.1, 500))?);
    assert!(!through(turned(cylinder(1.0, 200.0, 64)))?);
    Ok(())
}

#[test]
fn damaged_files_cause_no_panic() {
    let (text, data) = gltf(NODES, None);
    let arm = format!("o a\ng b\nusemtl c\n{}", obj(&cylinder(1.0, 2.0, 5)));
    let polygon = "v 0 0 0\nv 2 0 0\nv 2 2 0\nv 1 1 0\nv 0 2 0\nv 1 1 3\nf 5 4 3 2 1\nf 1 2 6\n";
    let files = [
        ("a.glb", glb(&text, &data)),
        ("a.obj", arm.into_bytes()),
        ("b.obj", polygon.as_bytes().to_vec()),
        ("a.stl", stl(&cylinder(1.0, 2.0, 5))),
    ];
    // Philox would be too much here: a simple series that is the same everywhere.
    let mut random = 1_u32;
    let mut next = |below: usize| {
        random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (random >> 8) as usize % below
    };
    for (name, bytes) in &files {
        for _ in 0..400 {
            let mut damaged = bytes.clone();
            for _ in 0..=next(3) {
                let place = next(damaged.len());
                match next(4) {
                    0 => damaged.truncate(place.max(1)),
                    1 => damaged[place] = b"0123456789-e. \n\\"[next(16)],
                    2 => damaged[place] = u8::try_from(next(256)).expect("a byte"),
                    _ => drop(damaged.drain(place..(place + 9).min(damaged.len()))),
                }
                if damaged.is_empty() {
                    break;
                }
            }
            match load(name, &damaged, "cm") {
                Ok(assembly) => {
                    for volume in assembly.shapes.iter().filter_map(|shape| shape.volume) {
                        assert!(volume.mass > 0.0 && volume.mass.is_finite());
                    }
                    let _ = plan(&assembly, &in_unit("cm"));
                }
                Err(error) => assert!(error.to_string().starts_with(name), "{error}"),
            }
        }
    }
}

#[test]
fn a_mesh_becomes_a_model_with_the_same_mass() -> TestResult {
    let folder = tempfile::tempdir()?;
    let (text, data) = gltf(NODES, None);
    std::fs::write(folder.path().join("drone.glb"), glb(&text, &data))?;
    let mut settings = in_unit("cm");
    settings.mass.density = Some(500.0);
    let import = import(folder.path().join("drone.glb"), &settings, &Watch::default())?;
    let own = import.plan.bodies[0].mass;
    assert_close(own.mass, 500.0 * 66e-6, 1e-7, "the mass");
    let model = import.files.save(folder.path().join("model"), false)?;
    let loaded = rustaerial_format::load_file(model)?;
    let body = loaded.model.bodies().iter().find(|body| body.mass.mass > 0.0).ok_or("no body")?;
    assert_close(body.mass.mass, own.mass, 1e-8, "the mass in the model");
    // One material for each colour, and one mesh for both legs.
    assert_eq!(import.files.model().matches("<material").count(), 1);
    assert!(import.files.model().contains("rgba=\"1 0.5 0 1\""));
    assert_eq!(import.files.model().matches("<mesh ").count(), 3);
    Ok(())
}
