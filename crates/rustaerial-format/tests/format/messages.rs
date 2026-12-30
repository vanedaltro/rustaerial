//! Messages for files that `tests/mistakes` cannot hold: those that are not text,
//! or too large to write down.

use std::fmt::Write as _;

use rustaerial_format::{Loader, Memory};

fn messages(files: &Memory) -> String {
    match Loader::new().with_files(files).load_file("main.xml") {
        Ok(loaded) => loaded.warnings.to_string(),
        Err(error) => error.to_string(),
    }
}

/// What is said about a mesh file.
fn about_mesh(name: &str, content: impl Into<Vec<u8>>) -> String {
    let text = format!("<mujoco><asset><mesh name='m' file='{name}'/></asset></mujoco>");
    messages(&Memory::new().with("main.xml", text).with(name, content))
}

/// An STL file with one triangle after another through these corners.
fn stl(corners: &[[f32; 3]]) -> Vec<u8> {
    let mut content = vec![0; 80];
    content.extend(u32::try_from(corners.len() / 3).unwrap().to_le_bytes());
    for triangle in corners.as_chunks::<3>().0 {
        content.extend([0; 12]);
        content.extend(triangle.as_flattened().iter().flat_map(|number| number.to_le_bytes()));
        content.extend([0; 2]);
    }
    content
}

fn msh(header: [i32; 4], numbers: &[f32]) -> Vec<u8> {
    let header = header.into_iter().flat_map(i32::to_le_bytes);
    header.chain(numbers.iter().flat_map(|number| number.to_le_bytes())).collect()
}

#[test]
fn broken_mesh_files_are_explained() {
    let far = stl(&[[2e9, 0.0, 0.0], [0.0; 3], [1.0; 3]]);
    let corners = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, f32::NAN];
    for (name, content, expected) in [
        ("a.stl", b"solid a".to_vec(), "is too short for a binary STL file"),
        ("a.stl", b"solid a\n".repeat(20), "is not a binary STL file with 1 to 200000 triangles"),
        ("a.stl", far, "has a vertex that is too far away"),
        ("a.msh", vec![1; 7], "has no valid header of an MSH file"),
        ("a.msh", msh([4, 3, 0, 0], &[]), "has numbers of vertices that do not fit together"),
        ("a.msh", msh([4, 0, 0, 0], &[0.0; 11]), "does not have the size that its header says"),
        ("a.msh", msh([4, 0, 0, 0], &corners), "has a vertex that is not finite, number 3"),
        (
            "a.obj",
            b"v 0 0 0\nv 1e-20 0 0\nv 0 1e-20 0\nv 0 0 1e-20".to_vec(),
            "its vertices are all in one place, so they have no hull",
        ),
    ] {
        let found = about_mesh(name, content);
        assert!(found.contains(expected), "{expected}: {found}");
        assert!(found.starts_with("main.xml:1:16: error: <mesh>: the mesh 'm' "), "{found}");
    }
}

#[test]
fn limits_are_explained() {
    // Each class adds to what the last one says about the same element.
    let mut defaults = "<mujoco>".to_owned();
    for _ in 0..1001 {
        defaults += "<default><joint/></default>";
    }
    defaults += "</mujoco>";
    let found = messages(&Memory::new().with("main.xml", defaults));
    assert!(found.contains("<joint>: more than 1000 defaults act on the same elements"), "{found}");

    let mut bodies = String::new();
    for body in 0..3000 {
        write!(
            bodies,
            "<body><freejoint/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>\
             <site name='{body}'/></body>"
        )
        .unwrap();
    }
    let keys = "<key/>".repeat(500);
    let motors = "<motor site='0' refsite='1'/>".repeat(500);
    for (section, content, expected) in [
        ("keyframe", keys, "<key>: the keyframes have more than 16777216 numbers"),
        (
            "actuator",
            motors,
            "<motor>: this model is too large for so many actuators between two sites",
        ),
    ] {
        let text = format!(
            "<mujoco><worldbody>{bodies}</worldbody><{section}>{content}</{section}></mujoco>"
        );
        let found = messages(&Memory::new().with("main.xml", text));
        assert!(found.ends_with(expected), "{found}");
    }
}

#[test]
fn files_that_cannot_be_read_are_explained() {
    // A sparse file takes no space, and its size is known before it is read.
    let folder = tempfile::tempdir().unwrap();
    let path = folder.path().join("a.xml");
    std::fs::File::create(&path).unwrap().set_len(rustaerial_format::MAX_FILE_SIZE + 1).unwrap();
    let error = rustaerial_format::load_file(&path).unwrap_err().to_string();
    assert!(error.ends_with("the file cannot be read: larger than 1073741824 bytes"), "{error}");
    let error = rustaerial_format::load_file(folder.path()).unwrap_err().to_string();
    assert!(error.contains("the file cannot be read: "), "{error}");
    let files = rustaerial_format::Folder::new(folder.path()).unwrap();
    let error = Loader::new().with_files(&files).load_file("../a.xml").unwrap_err().to_string();
    assert!(error.contains("not inside the folder"), "{error}");
}

#[cfg(unix)]
#[test]
fn paths_must_be_unicode() {
    use std::os::unix::ffi::OsStrExt as _;
    let path = std::ffi::OsStr::from_bytes(b"caf\xe9.xml");
    let error = rustaerial_format::load_file(path).unwrap_err().to_string();
    assert!(error.ends_with("error: the path is not valid Unicode"), "{error}");
}
