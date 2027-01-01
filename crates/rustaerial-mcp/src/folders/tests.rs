use std::fs;
use std::io::Write;

use rustaerial_session::{
    ConvertRequest, ConvertTarget, Length, LoadRequest, ModelForm, Session, SessionError,
    TableRequest, convert_with,
};
use tempfile::TempDir;

use super::*;

const INERTIAL: &str = "<inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>";
/// A pyramid with four sides.
const MESH: &str = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n";

/// A place with two folders. The server may use only `open`.
struct Place {
    here: TempDir,
    folders: Arc<Folders>,
}

impl Place {
    fn new() -> Self {
        let here = tempfile::tempdir().unwrap();
        for folder in ["open/parts", "secret"] {
            fs::create_dir_all(here.path().join(folder)).unwrap();
        }
        let place = |name: &str| here.path().join(name);
        fs::write(place("secret/mesh.obj"), MESH).unwrap();
        fs::write(place("secret/part.xml"), body("part")).unwrap();
        fs::write(place("open/parts/mesh.obj"), MESH).unwrap();
        fs::write(place("open/parts/part.xml"), body("part")).unwrap();
        let folders = Arc::new(Folders::open(&[place("open")]).unwrap());
        Self { here, folders }
    }

    fn path(&self, name: &str) -> PathBuf {
        self.here.path().join(name)
    }

    fn files(&self) -> Guarded {
        Guarded::new(Arc::clone(&self.folders), &Limits::default(), Stop::default())
    }

    fn read(&self, path: impl AsRef<Path>) -> io::Result<Vec<u8>> {
        self.files().read(path.as_ref().to_str().unwrap())
    }

    /// Loads a model with this content.
    fn load(&self, content: &str) -> Result<Session, SessionError> {
        fs::write(self.path("open/model.xml"), content).unwrap();
        Session::load_with(&LoadRequest::file("model.xml"), &self.files())
    }
}

fn body(name: &str) -> String {
    format!("<mujoco><worldbody><body name='{name}'>{INERTIAL}</body></worldbody></mujoco>")
}

fn include(file: &str) -> String {
    format!("<mujoco><include file='{file}'/></mujoco>")
}

fn mesh(file: &str) -> String {
    format!(
        "<mujoco><asset><mesh name='m' file='{file}'/></asset>\
         <worldbody><body>{INERTIAL}<geom type='mesh' mesh='m'/></body></worldbody></mujoco>"
    )
}

#[track_caller]
fn assert_refused<T>(result: io::Result<T>) {
    let error = result.err().expect("it must be refused");
    assert_eq!(error.kind(), ErrorKind::PermissionDenied, "{error}");
    assert!(error.to_string().contains("folders that this server may use"), "{error}");
}

#[test]
fn files_inside_can_be_named_in_every_way() {
    let place = Place::new();
    let real = place.path("open").canonicalize().unwrap();
    for path in [
        PathBuf::from("parts/mesh.obj"),
        PathBuf::from("./parts/../parts/mesh.obj"),
        place.path("open/parts/mesh.obj"),
        place.path("secret/../open/parts/mesh.obj"),
        real.join("parts/mesh.obj"),
    ] {
        assert_eq!(place.read(&path).unwrap(), MESH.as_bytes(), "{path:?}");
        let there = place.files().real_path(&path).unwrap();
        assert_eq!(there, real.join("parts").join("mesh.obj"));
        assert_eq!(place.read(&there).unwrap(), MESH.as_bytes());
    }
}

/// The answer is the same whether the file exists or not.
#[test]
fn files_outside_are_refused_without_a_look() {
    let place = Place::new();
    let mut answers = Vec::new();
    for name in ["mesh.obj", "nothing.obj"] {
        for path in [
            PathBuf::from("../secret").join(name),
            PathBuf::from("parts/../../secret").join(name),
            place.path("secret").join(name),
            // Begins with the same letters as the folder.
            place.path("open-not").join(name),
        ] {
            assert_refused(place.read(&path));
            let text = path.to_str().unwrap();
            assert!(!place.files().exists(text));
            answers.push(place.files().refusal(text).unwrap());
        }
    }
    answers.dedup();
    assert_eq!(answers.len(), 1, "{answers:?}");
    // A file that is only missing is not refused.
    assert_eq!(place.files().refusal("nothing.obj"), None);
    assert_eq!(place.read("nothing.obj").unwrap_err().kind(), ErrorKind::NotFound);
    assert!(place.read("").is_err() && place.read("parts").is_err() && place.read("a\0b").is_err());
}

/// Paths of a list can be used as they are, also those of another folder than the first.
#[test]
fn what_is_listed_can_be_read() {
    let place = Place::new();
    let folders = Folders::open(&[place.path("open"), place.path("secret")]).unwrap();
    let (found, has_more) = folders.list(None, || false).unwrap();
    let files = Guarded::new(Arc::new(folders), &Limits::default(), Stop::default());
    assert_eq!((found.len(), has_more), (4, false), "{found:?}");
    for Found { file, size_bytes } in found {
        assert_eq!(files.read(&file).unwrap().len() as u64, size_bytes);
    }
    assert!(place.folders.list(None, || true).unwrap().1);
    let outside = place.path("secret");
    assert_refused(place.folders.list(Some(&outside), || false));
}

#[test]
fn a_model_reaches_only_files_inside() {
    let place = Place::new();
    let secret = place.path("secret");
    let secret = secret.to_str().unwrap();
    place.load(&include("parts/part.xml")).unwrap();
    place.load(&mesh("parts/mesh.obj")).unwrap();
    for (file, make) in [("part.xml", include as fn(&str) -> String), ("mesh.obj", mesh)] {
        for path in [format!("../secret/{file}"), format!("{secret}/{file}")] {
            let error = place.load(&make(&path)).err().unwrap().to_string();
            let says_why = error.contains("outside of the folders that this server may use");
            // On Windows, the loader writes the same path with other separators.
            let names_it = error.replace('\\', "/").contains(&path.replace('\\', "/"));
            assert!(names_it && says_why, "{error}");
            assert!(error.contains("model.xml:1:"), "{error}");
        }
    }
    // A folder for meshes that is outside.
    let model = mesh("mesh.obj").replace("<asset>", "<compiler meshdir='../secret'/><asset>");
    let error = place.load(&model).err().unwrap().to_string();
    assert!(error.contains("mesh.obj") && error.contains("outside of the folders"), "{error}");
}

#[test]
fn files_are_written_only_inside() {
    let place = Place::new();
    let files = place.files();
    for access in [Access::New, Access::Write] {
        assert_refused(files.open(Path::new("../secret/new"), access));
        assert_refused(files.open(&place.path("secret/new"), access));
    }
    assert_refused(files.rename(Path::new("parts/part.xml"), Path::new("../secret/new")));
    assert_refused(files.rename(Path::new("../secret/part.xml"), Path::new("new")));
    assert_refused(files.remove(Path::new("../secret/part.xml")));
    assert_eq!(fs::read_dir(place.path("secret")).unwrap().count(), 2);

    files.open(Path::new("new"), Access::New).unwrap().write_all(b"text").unwrap();
    let again = files.open(Path::new("new"), Access::New).unwrap_err();
    assert_eq!(again.kind(), ErrorKind::AlreadyExists);
    files.rename(Path::new("new"), Path::new("parts/other")).unwrap();
    assert_eq!(place.read("parts/other").unwrap(), b"text");
    files.remove(Path::new("parts/other")).unwrap();
    assert!(!files.exists("parts/other"));
}

/// Everything that the session writes.
#[test]
fn results_and_converted_models_stay_inside() {
    let place = Place::new();
    let mut session = place.load(&body("part")).unwrap();
    let files = place.files();
    let length = Length::Steps(3);
    let values = vec!["body/*/position".into()];
    session.start_table(&TableRequest { values, rate: None, length, memory: 1 << 20 }).unwrap();
    session.step(3).unwrap();
    let table = session.finish_table().unwrap();
    let save = |path: &str| table.save_with(Path::new(path), false, &files).map(drop);
    let convert = |path: &str| {
        let target = ConvertTarget::File { path: path.into(), overwrite: false };
        let form = ModelForm::Portable;
        convert_with(
            &ConvertRequest { model: "model.xml".into(), form, target, keyframe: None },
            &files,
        )
        .map(drop)
    };
    for outside in [save("../secret/a.csv"), convert("../secret/a.xml")] {
        let error = outside.unwrap_err().to_string();
        assert!(error.contains("outside of the folders"), "{error}");
    }
    assert_eq!(fs::read_dir(place.path("secret")).unwrap().count(), 2);

    save("a.csv").unwrap();
    convert("a.xml").unwrap();
    assert!(place.path("open/a.csv").is_file() && place.path("open/a.xml").is_file());
    // What is there is not replaced, and nothing is left beside it.
    assert!(save("a.csv").is_err() && convert("a.xml").is_err());
    assert_eq!(fs::read_dir(place.path("open")).unwrap().count(), 4);
}

/// macOS shows everything on the disk of the user in a second place, which is no link.
#[cfg(target_os = "macos")]
#[test]
fn a_folder_is_known_by_its_other_name() {
    let place = Place::new();
    let other = |name: &str| {
        let real = place.path(name).canonicalize().unwrap();
        Path::new("/System/Volumes/Data").join(real.strip_prefix("/").unwrap())
    };
    let open = other("open/parts");
    assert_eq!(open.canonicalize().unwrap(), open, "it is a link now");
    assert!(
        place.folders.hold(&open.join("token")) && place.folders.hold(&other("open").join("a"))
    );
    assert!(!place.folders.hold(&other("secret").join("token")));
}

#[test]
fn files_have_a_largest_size_alone_and_together() {
    let place = Place::new();
    let limits = Limits { file_bytes: 10, call_bytes: 15, ..Limits::default() };
    let files = Guarded::new(Arc::clone(&place.folders), &limits, Stop::default());
    fs::write(place.path("open/ten"), "0123456789").unwrap();
    fs::write(place.path("open/eleven"), "0123456789a").unwrap();
    assert!(files.read("eleven").unwrap_err().to_string().contains("larger than 10 bytes"));
    assert_eq!(files.read("ten").unwrap().len(), 10);
    assert!(files.read("ten").unwrap_err().to_string().contains("15 bytes together"));
}

#[test]
fn no_file_is_read_after_the_call_has_to_stop() {
    let place = Place::new();
    let stop = Stop::default();
    let files = Guarded::new(Arc::clone(&place.folders), &Limits::default(), stop.clone());
    files.read("parts/mesh.obj").unwrap();
    stop.cancel();
    assert_eq!(files.read("parts/mesh.obj").unwrap_err().kind(), ErrorKind::TimedOut);
}

#[test]
fn a_server_needs_folders_that_exist() {
    let place = Place::new();
    assert!(Folders::open(&[]).is_err());
    let missing = Folders::open(&[place.path("nothing")]).unwrap_err().to_string();
    assert!(missing.contains("nothing"), "{missing}");
    assert!(Folders::open(&[place.path("secret/mesh.obj")]).is_err());
    let both = Folders::open(&[place.path("open"), place.path("secret")]).unwrap();
    both.open_file(&place.path("secret/mesh.obj"), Access::Read).unwrap();
}

/// The rules of Windows, which can be checked anywhere.
#[test]
fn names_with_a_meaning_on_windows_are_found() {
    let is_plain = |name: &str| is_plain_on_windows(name.as_ref());
    for name in ["model.xml", "console.xml", "com.xml", "com10", "a.con", "Größe 1", ".hidden"] {
        assert!(is_plain(name), "{name}");
    }
    for name in [
        "con",
        "CON",
        "Con.xml",
        "nul",
        "nul.tar.gz",
        "aux .xml",
        "com1",
        "COM¹",
        "lpt9.obj",
        "conin$",
        "CONOUT$",
        "a:b",
        "model.xml::$DATA",
        "C:",
        "a.",
        "a ",
        "...",
        "a?",
        "a*",
        "a\n",
        "a|b",
        "\"a",
    ] {
        assert!(!is_plain(name), "{name}");
    }
}

#[cfg(windows)]
#[test]
fn special_paths_of_windows_are_refused() {
    let place = Place::new();
    let open = place.path("open");
    let open = open.to_str().unwrap();
    for path in [
        r"\\.\pipe\name",
        r"\\.\C:\Windows\win.ini",
        r"\\?\GLOBALROOT\Device",
        r"\\localhost\c$\a",
        r"C:model.xml",
        r"\Windows\win.ini",
        "parts/mesh.obj::$DATA",
        "parts/mesh.obj.",
        "NUL",
        "parts/con.xml",
        "CONIN$",
    ] {
        assert!(place.read(path).is_err(), "{path}");
        assert!(place.files().refusal(path).is_some(), "{path}");
    }
    // Letter case does not matter, neither inside nor to get out.
    assert!(place.read(format!(r"{}\PARTS\mesh.obj", open.to_uppercase())).is_ok());
    assert_refused(place.read(r"PARTS\..\..\SECRET\mesh.obj"));
}

#[cfg(unix)]
mod links {
    use std::os::unix::fs::symlink;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::thread;

    use super::*;

    #[test]
    fn links_are_followed_only_inside() {
        let place = Place::new();
        symlink("parts/mesh.obj", place.path("open/inside.obj")).unwrap();
        symlink("parts", place.path("open/folder")).unwrap();
        assert_eq!(place.read("inside.obj").unwrap(), MESH.as_bytes());
        assert_eq!(place.read("folder/mesh.obj").unwrap(), MESH.as_bytes());
        let same = place.files();
        assert!(same.is_same_file(Path::new("inside.obj"), Path::new("folder/mesh.obj")));

        symlink("../secret/mesh.obj", place.path("open/out.obj")).unwrap();
        symlink(place.path("secret/mesh.obj"), place.path("open/far.obj")).unwrap();
        symlink("../secret", place.path("open/away")).unwrap();
        symlink("out.obj", place.path("open/twice.obj")).unwrap();
        symlink("../secret/new", place.path("open/new")).unwrap();
        for path in ["out.obj", "far.obj", "away/mesh.obj", "twice.obj", "away/nothing.obj"] {
            assert_refused(place.read(path));
            assert_refused(place.files().open(Path::new(path), Access::Write));
            assert_refused(place.files().real_path(Path::new(path)));
            assert!(!place.files().exists(path));
            let error = place.load(&mesh(path)).err().unwrap().to_string();
            assert!(error.contains(path) && error.contains("must not lead out"), "{error}");
        }
        // Writing through a link that leads to nothing would make the file.
        for access in [Access::New, Access::Write] {
            assert!(place.files().open(Path::new("new"), access).is_err());
        }
        assert_refused(place.files().rename(Path::new("inside.obj"), Path::new("away/new")));
        assert_eq!(fs::read_dir(place.path("secret")).unwrap().count(), 2);
        // Links that lead to each other have an end.
        symlink("a", place.path("open/b")).unwrap();
        symlink("b", place.path("open/a")).unwrap();
        assert!(place.read("a").is_err());
    }

    /// Another program exchanges a folder with a link to the outside, again and again. A check
    /// before the use would let some of these through.
    #[test]
    fn a_link_that_changes_at_the_same_moment_gains_nothing() {
        let place = Place::new();
        fs::write(place.path("secret/file"), "secret").unwrap();
        fs::create_dir(place.path("open/real")).unwrap();
        fs::write(place.path("open/real/file"), "open").unwrap();
        symlink("../secret", place.path("open/link")).unwrap();
        fs::create_dir(place.path("open/now")).unwrap();
        fs::write(place.path("open/now/file"), "open").unwrap();
        let is_over = AtomicBool::new(false);
        thread::scope(|scope| {
            scope.spawn(|| {
                let [now, link, aside] =
                    ["now", "link", "aside"].map(|n| place.path("open").join(n));
                while !is_over.load(Ordering::Relaxed) {
                    fs::rename(&now, &aside).unwrap();
                    fs::rename(&link, &now).unwrap();
                    fs::rename(&now, &link).unwrap();
                    fs::rename(&aside, &now).unwrap();
                }
            });
            let files = place.files();
            let mut found = 0;
            for _ in 0..5000 {
                if let Ok(content) = files.read("now/file") {
                    assert_eq!(content, b"open");
                    found += 1;
                }
                if let Ok(mut file) = files.open(Path::new("now/written"), Access::Write) {
                    file.write_all(b"x").unwrap();
                }
            }
            is_over.store(true, Ordering::Relaxed);
            assert!(found > 0);
        });
        assert!(!place.path("secret/written").exists());
    }

    /// Opening a pipe that nobody writes to would wait for ever.
    #[test]
    fn what_is_not_a_file_is_refused_at_once() {
        let place = Place::new();
        let made = std::process::Command::new("mkfifo").arg(place.path("open/pipe")).status();
        assert!(made.unwrap().success());
        for access in [Access::Read, Access::Write] {
            assert!(place.files().open(Path::new("pipe"), access).is_err());
        }
        assert!(place.read("pipe").unwrap_err().to_string().contains("not a file"));
        let all = Folders::open(&[PathBuf::from("/")]).unwrap();
        assert!(all.open_file(Path::new("/dev/zero"), Access::Read).is_err());
    }
}
