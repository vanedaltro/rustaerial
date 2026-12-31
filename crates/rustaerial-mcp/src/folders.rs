//! The only way to files. Everything that is read or written goes through [`Guarded`], and
//! stays inside the folders that were named at the start.
//!
//! There are two steps, and each alone would keep a path inside:
//!
//! 1. The path is compared with the folders as a text. One that is outside is refused before
//!    the disk is asked, so the answer does not tell whether such a file exists.
//! 2. `cap-std` opens the rest from a handle of the folder, name by name. A link is followed
//!    only while it stays inside. Because it opens what it has checked, a link that changes
//!    at the same moment gains nothing.
//!
//! What this cannot see is a file outside that has a second name inside: a hard link, or
//! another disk that is mounted there.

use std::cell::Cell;
use std::fs::{File, Permissions};
use std::io::{self, ErrorKind, Read};
use std::path::{Component, Path, PathBuf, Prefix};
use std::sync::Arc;

use cap_std::ambient_authority;
use cap_std::fs::{Dir, OpenOptions};
use rustaerial_session::{Access, Files, Storage};
use serde::Serialize;

use crate::limits::Limits;
use crate::work::Stop;

/// The folders that a server may use.
#[derive(Debug)]
pub struct Folders {
    /// At least one.
    roots: Vec<Root>,
}

#[derive(Debug)]
struct Root {
    /// The folder as a person named it, but complete. Paths may begin with it or with `real`.
    name: PathBuf,
    /// The same without links.
    real: PathBuf,
    dir: Dir,
}

/// The most files and folders that one list looks at. More than anybody has models, and few
/// enough for a moment.
const MOST_ENTRIES: usize = 20_000;

/// A file in one of the folders.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub(crate) struct Found {
    file: String,
    size_bytes: u64,
}

/// Where a path leads.
struct Spot<'f> {
    root: &'f Root,
    /// Seen from there, without `..`.
    inside: PathBuf,
}

impl Folders {
    /// Opens the folders. Paths that are not complete begin in the first one.
    ///
    /// # Errors
    ///
    /// When there is none, or one cannot be opened.
    pub fn open(paths: &[PathBuf]) -> io::Result<Self> {
        let open = |path: &PathBuf| {
            let named = |error: io::Error| {
                io::Error::new(error.kind(), format!("the folder {}: {error}", path.display()))
            };
            let real = path.canonicalize().map_err(named)?;
            let dir = Dir::open_ambient_dir(&real, ambient_authority()).map_err(named)?;
            let name = std::path::absolute(path).map_err(named)?;
            // After a link, `..` means something else than in the text.
            let is_plain = !name.components().any(|part| part == Component::ParentDir);
            let name = if is_plain { name } else { real.clone() };
            Ok(Root { name, real, dir })
        };
        let roots = paths.iter().map(open).collect::<io::Result<Vec<_>>>()?;
        if roots.is_empty() {
            return Err(io::Error::new(ErrorKind::InvalidInput, "no folder was named"));
        }
        Ok(Self { roots })
    }

    /// The folders, as they were named.
    pub fn names(&self) -> impl Iterator<Item = &Path> {
        self.roots.iter().map(|root| &*root.name)
    }

    /// Whether this complete path without links is inside one of the folders. This one asks the
    /// disk, because a folder can have two names without a link: macOS has everything once more
    /// below `/System/Volumes/Data`.
    pub(crate) fn hold(&self, real: &Path) -> bool {
        let is_root = |folder: &Path| self.roots.iter().any(|root| is_same(folder, &root.real));
        self.spot(real).is_ok() || real.ancestors().skip(1).any(is_root)
    }

    fn refusal(&self, problem: &str) -> io::Error {
        let names: Vec<_> = self.names().map(|name| name.display().to_string()).collect();
        let text = format!("{problem} the folders that this server may use: {}", names.join(", "));
        io::Error::new(ErrorKind::PermissionDenied, text)
    }

    /// The files in one folder, or in all, with everything inside, by name. Whether there are
    /// more is the second part of the answer.
    ///
    /// Links and what begins with a dot are left out.
    pub(crate) fn list(
        &self,
        folder: Option<&Path>,
        must_stop: impl Fn() -> bool,
    ) -> io::Result<(Vec<Found>, bool)> {
        let mut waiting = match folder {
            Some(folder) => vec![self.spot_or_folder(folder)?],
            None => self.roots.iter().map(|root| Spot { root, inside: PathBuf::new() }).collect(),
        };
        let is_named = folder.is_some();
        let (mut found, mut looked) = (Vec::new(), 0);
        while let Some(Spot { root, inside }) = waiting.pop() {
            let here = if inside.as_os_str().is_empty() { Path::new(".") } else { &inside };
            let entries = match root.dir.read_dir(here) {
                Ok(entries) => entries,
                Err(error) if is_named && looked == 0 => return Err(self.explain(error)),
                // Another user has it, or it has just gone away.
                Err(_) => continue,
            };
            for entry in entries.flatten() {
                looked += 1;
                if looked > MOST_ENTRIES || must_stop() {
                    found.sort();
                    return Ok((found, true));
                }
                let name = entry.file_name();
                let (Some(text), Ok(kind)) = (name.to_str(), entry.file_type()) else { continue };
                if text.starts_with('.') {
                    continue;
                }
                let path = inside.join(text);
                if kind.is_dir() {
                    waiting.push(Spot { root, inside: path });
                } else if let Some(about) = kind.is_file().then(|| entry.metadata().ok()).flatten()
                {
                    // A path that can be used as it is.
                    let is_first = std::ptr::eq(root, &raw const self.roots[0]);
                    let file = if is_first { path } else { root.name.join(path) };
                    found.push(Found { file: file.display().to_string(), size_bytes: about.len() });
                }
            }
        }
        found.sort();
        Ok((found, false))
    }

    /// As [`spot_or_folder`](Self::spot_or_folder), for a file.
    fn spot(&self, path: &Path) -> io::Result<Spot<'_>> {
        let spot = self.spot_or_folder(path)?;
        if spot.inside.as_os_str().is_empty() {
            return Err(io::Error::new(ErrorKind::IsADirectory, "it is a folder"));
        }
        Ok(spot)
    }

    /// The first step: compares texts and does not ask the disk.
    fn spot_or_folder(&self, path: &Path) -> io::Result<Spot<'_>> {
        let outside = || self.refusal("it is outside of");
        let path = if path.is_absolute() {
            path.to_owned()
        } else if path.has_root() || path.components().any(|part| is_prefix(&part)) {
            // On Windows, `\a` and `C:a` depend on the current drive and folder.
            return Err(outside());
        } else {
            self.roots[0].name.join(path)
        };
        let (start, names) = split(&path).ok_or_else(outside)?;
        for root in &self.roots {
            for own in [&root.name, &root.real] {
                let is_inside = split(own).is_some_and(|(own_start, own)| {
                    start == own_start
                        && names.len() >= own.len()
                        && names.iter().zip(&own).all(|(a, b)| is_same_name(a, b))
                });
                if is_inside {
                    let count = split(own).map_or(0, |(_, own)| own.len());
                    let inside = names[count..].iter().collect::<PathBuf>();
                    if cfg!(windows) && !names[count..].iter().all(|name| is_plain_on_windows(name))
                    {
                        return Err(self.refusal("it has a name with a special meaning in"));
                    }
                    return Ok(Spot { root, inside });
                }
            }
        }
        Err(outside())
    }

    /// The second step: does something inside a folder.
    fn within<T>(
        &self,
        path: &Path,
        action: impl FnOnce(&Dir, &Path) -> io::Result<T>,
    ) -> io::Result<T> {
        let Spot { root, inside } = self.spot(path)?;
        action(&root.dir, &inside).map_err(|error| self.explain(error))
    }

    /// `cap-std` has no error number of the system for what it refuses by itself.
    fn explain(&self, error: io::Error) -> io::Error {
        if error.kind() == ErrorKind::PermissionDenied && error.raw_os_error().is_none() {
            return self.refusal("a link must be relative and must not lead out of");
        }
        error
    }

    fn open_file(&self, path: &Path, access: Access) -> io::Result<File> {
        let mut options = OpenOptions::new();
        match access {
            Access::Read => options.read(true),
            Access::New => options.write(true).create_new(true),
            Access::Write => options.write(true).create(true),
        };
        #[cfg(unix)]
        {
            use cap_std::fs::OpenOptionsExt;
            use rustix::fs::OFlags;
            // Opening a pipe would wait until somebody uses its other end.
            let flags = (OFlags::NONBLOCK | OFlags::NOCTTY).bits();
            options.custom_flags(flags.cast_signed());
        }
        let file = self.within(path, |dir, inside| dir.open_with(inside, &options))?.into_std();
        // The question is about the open file, so nobody can put another one in its place.
        if file.metadata()?.is_file() {
            Ok(file)
        } else {
            Err(io::Error::new(ErrorKind::InvalidInput, "not a file"))
        }
    }
}

/// Whether two paths lead to the same folder.
#[cfg(unix)]
fn is_same(a: &Path, b: &Path) -> bool {
    use std::os::unix::fs::MetadataExt;
    let place = |path: &Path| path.metadata().ok().map(|about| (about.dev(), about.ino()));
    place(a).is_some_and(|a| Some(a) == place(b))
}

/// Rust cannot ask Windows for the number of a file yet. A complete path without links has one
/// form there, unless the same disk is there twice.
#[cfg(not(unix))]
fn is_same(a: &Path, b: &Path) -> bool {
    a == b
}

fn is_prefix(part: &Component<'_>) -> bool {
    matches!(part, Component::Prefix(_))
}

/// What a complete path begins with, and its names without detours. Every part of a path of
/// Windows that has another form than usual gives `None`.
fn split(path: &Path) -> Option<(String, Vec<&std::ffi::OsStr>)> {
    let mut start = String::new();
    let mut names = Vec::new();
    for part in path.components() {
        match part {
            Component::Prefix(prefix) => {
                start = match prefix.kind() {
                    Prefix::Disk(drive) | Prefix::VerbatimDisk(drive) => {
                        char::from(drive).to_ascii_lowercase().to_string()
                    }
                    Prefix::UNC(server, share) | Prefix::VerbatimUNC(server, share) => {
                        let [server, share] = [server.to_str()?, share.to_str()?];
                        format!(r"\\{server}\{share}").to_ascii_lowercase()
                    }
                    // Devices, and paths that Windows takes exactly as written.
                    Prefix::Verbatim(_) | Prefix::DeviceNS(_) => return None,
                };
            }
            Component::RootDir | Component::CurDir => {}
            Component::ParentDir => _ = names.pop(),
            Component::Normal(name) => names.push(name),
        }
    }
    Some((start, names))
}

/// Windows does not tell large letters from small ones. A folder for which that is not enough
/// is refused, which is safe.
fn is_same_name(a: &std::ffi::OsStr, b: &std::ffi::OsStr) -> bool {
    if cfg!(windows) { a.eq_ignore_ascii_case(b) } else { a == b }
}

/// Whether Windows takes this name of a file or folder as it is. It gives a meaning to colons
/// (another drive, or a second content of a file) and to the names of old devices, also with
/// an ending, and leaves out dots and spaces at the end.
fn is_plain_on_windows(name: &std::ffi::OsStr) -> bool {
    let Some(name) = name.to_str() else { return false };
    if name.ends_with(['.', ' ']) || name.contains(|c: char| c < ' ' || r#":*?"<>|"#.contains(c)) {
        return false;
    }
    let stem = name.split('.').next().unwrap_or_default().trim_end().to_ascii_uppercase();
    let is_numbered = |device: &str| {
        let number = stem.strip_prefix(device).map(str::chars);
        number.is_some_and(|mut number| {
            matches!(number.next(), Some('0'..='9' | '¹' | '²' | '³')) && number.next().is_none()
        })
    };
    let is_device = ["CON", "PRN", "AUX", "NUL", "CONIN$", "CONOUT$"].contains(&&*stem);
    !is_device && !is_numbered("COM") && !is_numbered("LPT")
}

/// The files for one call of a tool: those in the [`Folders`], up to a number of bytes, and
/// only until the call has to stop.
///
/// Give it to every operation of the session that ends with `_with`.
#[derive(Debug)]
pub struct Guarded {
    folders: Arc<Folders>,
    file_bytes: u64,
    call_bytes: u64,
    /// How many of `call_bytes` are left.
    left: Cell<u64>,
    memory_bytes: u64,
    /// How many of `memory_bytes` are left.
    memory_left: Cell<u64>,
    stop: Stop,
}

impl Guarded {
    pub(crate) fn new(folders: Arc<Folders>, limits: &Limits, stop: Stop) -> Self {
        let Limits { file_bytes, call_bytes, memory_bytes, .. } = *limits;
        let (left, memory_left) = (Cell::new(call_bytes), Cell::new(memory_bytes));
        Self { folders, file_bytes, call_bytes, left, memory_bytes, memory_left, stop }
    }

    /// How many bytes of memory were asked for.
    pub(crate) fn memory_used(&self) -> u64 {
        self.memory_bytes - self.memory_left.get()
    }

    fn go_on(&self) -> io::Result<()> {
        let why = self.stop.why();
        why.map_or(Ok(()), |why| Err(io::Error::new(ErrorKind::TimedOut, why.to_string())))
    }
}

impl Files for Guarded {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        // A model can name very many files.
        self.go_on()?;
        let file = self.folders.open_file(Path::new(path), Access::Read)?;
        let most = self.file_bytes.min(self.left.get());
        let mut content = Vec::new();
        file.take(most.saturating_add(1)).read_to_end(&mut content)?;
        let size = content.len() as u64;
        if size > most {
            let text = if most == self.file_bytes {
                format!("it is larger than {most} bytes, the most for one file")
            } else {
                format!("all files of one call may have {} bytes together", self.call_bytes)
            };
            return Err(io::Error::new(ErrorKind::FileTooLarge, text));
        }
        self.left.set(self.left.get() - size);
        Ok(content)
    }

    fn exists(&self, path: &str) -> bool {
        let found = self.folders.within(Path::new(path), |dir, inside| dir.metadata(inside));
        found.is_ok_and(|about| about.is_file())
    }

    fn refusal(&self, path: &str) -> Option<String> {
        let found = self.folders.within(Path::new(path), |dir, inside| dir.metadata(inside));
        let error = found.err()?;
        let is_ours = error.kind() == ErrorKind::PermissionDenied && error.raw_os_error().is_none();
        is_ours.then(|| error.to_string())
    }

    fn reserve(&self, bytes: u64) -> io::Result<()> {
        self.go_on()?;
        let Some(left) = self.memory_left.get().checked_sub(bytes) else {
            let most = self.memory_bytes >> 20;
            let text = format!("it needs more than {most} MiB of memory, the most for one call");
            return Err(io::Error::new(ErrorKind::OutOfMemory, text));
        };
        self.memory_left.set(left);
        Ok(())
    }
}

impl Storage for Guarded {
    fn open(&self, path: &Path, access: Access) -> io::Result<File> {
        self.folders.open_file(path, access)
    }

    fn real_path(&self, path: &Path) -> io::Result<PathBuf> {
        let Spot { root, .. } = self.folders.spot(path)?;
        let real = self.folders.within(path, |dir, inside| dir.canonicalize(inside))?;
        Ok(root.real.join(real))
    }

    fn permissions(&self, path: &Path) -> io::Result<Permissions> {
        Ok(self.folders.open_file(path, Access::Read)?.metadata()?.permissions())
    }

    fn rename(&self, from: &Path, to: &Path) -> io::Result<()> {
        let to = self.folders.spot(to)?;
        self.folders.within(from, |dir, from| dir.rename(from, &to.root.dir, &to.inside))
    }

    fn remove(&self, path: &Path) -> io::Result<()> {
        self.folders.within(path, |dir, inside| dir.remove_file(inside))
    }
}

#[cfg(test)]
mod tests;
