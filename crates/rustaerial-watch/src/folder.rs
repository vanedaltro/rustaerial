//! Where the sockets are, and that nobody else can open them.

use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, SystemTime};

use crate::socket::{UnixListener, UnixStream};

/// More are not looked at.
const MOST: usize = 256;
/// A socket that nobody listens to is only removed after this time. A new one is there for a
/// moment before its training listens.
const YOUNG: Duration = Duration::from_secs(10);

/// The folder with the sockets of trainings.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Folder(PathBuf);

impl Folder {
    /// The one in which all programs of this user look.
    ///
    /// # Errors
    ///
    /// Only on Windows, when the system does not say where a user keeps data.
    pub fn of_user() -> io::Result<Self> {
        if let Some(folder) = std::env::var_os("RUSTAERIAL_TRAININGS").filter(|f| !f.is_empty()) {
            return Ok(Self(folder.into()));
        }
        #[cfg(unix)]
        let folder = format!("/tmp/rustaerial-{}", rustix::process::getuid().as_raw()).into();
        #[cfg(windows)]
        let folder = std::env::var_os("LOCALAPPDATA")
            .map(|data| Path::new(&data).join("rustaerial").join("trainings"))
            .ok_or_else(|| io::Error::other("the variable LOCALAPPDATA is not set"))?;
        Ok(Self(folder))
    }

    /// Another one. On Windows, whoever chooses it has to look after who can open it.
    pub fn at(path: impl Into<PathBuf>) -> Self {
        Self(path.into())
    }

    /// The sockets that are there, in the order in which their trainings began. Whether
    /// somebody listens is known when one attaches.
    ///
    /// # Errors
    ///
    /// When the folder cannot be read, or belongs to somebody else.
    pub fn trainings(&self) -> io::Result<Vec<PathBuf>> {
        let files = match fs::read_dir(&self.0) {
            Ok(files) => files,
            Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(Vec::new()),
            Err(error) => return Err(self.explain(&error)),
        };
        self.check().map_err(|error| self.explain(&error))?;
        let sockets = files.filter_map(Result::ok).map(|file| file.path());
        let sockets = sockets.filter(|path| path.extension().is_some_and(|end| end == "sock"));
        let mut sockets: Vec<_> = sockets.take(MOST).map(|path| (changed(&path), path)).collect();
        sockets.sort();
        Ok(sockets.into_iter().map(|(_, path)| path).collect())
    }

    /// A new socket for this process, with what keeps others from removing it.
    pub(crate) fn listen(&self) -> io::Result<(UnixListener, PathBuf, Claim)> {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        self.make().and_then(|()| self.check()).map_err(|error| self.explain(&error))?;
        loop {
            let number = NEXT.fetch_add(1, Ordering::Relaxed);
            let path = self.0.join(format!("{}-{number}.sock", std::process::id()));
            // Before the socket is there, so that nobody finds it without.
            let claim = Claim::new(&path);
            match UnixListener::bind(&path) {
                Ok(listener) => return Ok((listener, path, claim)),
                // Left by an earlier process with the same number, or from a container with
                // numbers of its own.
                Err(_) if fs::symlink_metadata(&path).is_ok() && number < 1000 => {}
                Err(error) => {
                    claim.end();
                    let text = format!("cannot open a socket at {}: {error}", path.display());
                    return Err(io::Error::new(error.kind(), text));
                }
            }
        }
    }

    fn explain(&self, error: &io::Error) -> io::Error {
        let text = format!("the folder for trainings, {}: {error}", self.0.display());
        io::Error::new(error.kind(), text)
    }

    #[cfg(unix)]
    fn make(&self) -> io::Result<()> {
        use std::os::unix::fs::DirBuilderExt;
        fs::DirBuilder::new().recursive(true).mode(0o700).create(&self.0)
    }

    #[cfg(windows)]
    fn make(&self) -> io::Result<()> {
        // It has the rights of the folder around it.
        fs::create_dir_all(&self.0)
    }

    /// Anybody can make a folder in `/tmp`, so it need not be ours.
    #[cfg(unix)]
    fn check(&self) -> io::Result<()> {
        use std::os::unix::fs::MetadataExt;
        let found = fs::symlink_metadata(&self.0)?;
        let wrong = |text: &str| Err(io::Error::new(io::ErrorKind::PermissionDenied, text));
        if !found.is_dir() {
            return wrong("it is no folder");
        }
        if found.uid() != rustix::process::getuid().as_raw() {
            return wrong("it belongs to another user");
        }
        if found.mode() & 0o077 != 0 {
            // Changing that could take something away from others that they need.
            return wrong("others can open it; `chmod 700` makes it private");
        }
        Ok(())
    }

    #[cfg(windows)]
    #[allow(clippy::unused_self, clippy::unnecessary_wraps, reason = "as on the other systems")]
    fn check(&self) -> io::Result<()> {
        Ok(())
    }
}

/// Says that a training lives: a file beside the socket that it keeps locked. The system takes
/// the lock away when the process ends, however that happens.
#[derive(Debug)]
pub struct Claim(PathBuf, Option<File>);

impl Claim {
    fn new(socket: &Path) -> Self {
        let path = socket.with_extension("lock");
        let file = File::create(&path).ok().filter(|file| file.try_lock().is_ok());
        // Without one, others can watch all the same.
        Self(path, file)
    }

    /// Gives it back in order.
    pub fn end(&self) {
        if self.1.is_some() {
            let _ = fs::remove_file(&self.0);
        }
    }

    /// Whether the training of a socket has ended.
    fn is_over(socket: &Path) -> bool {
        match File::open(socket.with_extension("lock")) {
            Ok(file) => file.try_lock().is_ok(),
            Err(error) => error.kind() == io::ErrorKind::NotFound,
        }
    }
}

fn changed(path: &Path) -> Option<SystemTime> {
    fs::symlink_metadata(path).ok()?.modified().ok()
}

/// Connects to a training. Removes the socket if it is one that a crash left behind. That it
/// refuses is not enough: macOS also does so while too many wait at the socket of a training
/// that lives.
pub fn connect(path: &Path) -> io::Result<UnixStream> {
    let found = UnixStream::connect(path);
    if found.as_ref().is_err_and(|error| error.kind() == io::ErrorKind::ConnectionRefused) {
        let age = changed(path).and_then(|changed| changed.elapsed().ok());
        if age.is_some_and(|age| age > YOUNG) && Claim::is_over(path) {
            let _ = fs::remove_file(path);
            let _ = fs::remove_file(path.with_extension("lock"));
        }
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_folder_that_is_missing_has_no_trainings() {
        let place = tempfile::tempdir().unwrap();
        let folder = Folder::at(place.path().join("a/b"));
        assert_eq!(folder.trainings().unwrap(), Vec::<PathBuf>::new());
        let (_listener, path, _claim) = folder.listen().unwrap();
        assert_eq!(folder.trainings().unwrap(), [path]);
    }

    #[test]
    fn a_socket_without_a_listener_is_removed_once_it_is_old() {
        let place = tempfile::tempdir().unwrap();
        let folder = Folder::at(place.path().join("a"));
        let (listener, path, claim) = folder.listen().unwrap();
        drop(connect(&path).unwrap());
        drop(listener);
        assert!(connect(&path).is_err());
        assert!(path.exists() || cfg!(windows), "it is young");
        #[cfg(unix)]
        {
            make_old(&path);
            assert!(connect(&path).is_err());
            assert!(path.exists(), "its training lives");
        }
        assert!(!Claim::is_over(&path));
        // As the system does when a process ends.
        drop(claim);
        assert!(Claim::is_over(&path));
        #[cfg(unix)]
        {
            assert!(connect(&path).is_err());
            assert_eq!(fs::read_dir(&folder.0).unwrap().count(), 0);
        }
    }

    /// Not with the program `touch`: on macOS, one that starts can get a copy of a socket that
    /// another test opens at that moment, and then somebody still listens after its end.
    #[cfg(unix)]
    fn make_old(path: &Path) {
        use rustix::fs::{AtFlags, CWD, Timespec, Timestamps, utimensat};
        let old = Timespec { tv_sec: 1_577_836_800, tv_nsec: 0 };
        let times = Timestamps { last_access: old, last_modification: old };
        utimensat(CWD, path, &times, AtFlags::empty()).unwrap();
    }

    /// macOS refuses those for whom there is no room, as if nobody listened.
    #[cfg(target_os = "macos")]
    #[test]
    fn a_socket_with_a_full_queue_stays() {
        let place = tempfile::tempdir().unwrap();
        let folder = Folder::at(place.path().join("a"));
        let (listener, path, _claim) = folder.listen().unwrap();
        make_old(&path);
        let mut waiting = Vec::new();
        let error = loop {
            match connect(&path) {
                Ok(stream) => waiting.push(stream),
                Err(error) => break error,
            }
            assert!(waiting.len() < 5000);
        };
        assert_eq!(error.kind(), io::ErrorKind::ConnectionRefused);
        assert_eq!(folder.trainings().unwrap(), std::slice::from_ref(&path));
        drop(waiting);
        while listener.set_nonblocking(true).is_ok() && listener.accept().is_ok() {}
        assert!(connect(&path).is_ok());
    }

    #[cfg(unix)]
    #[test]
    fn nobody_else_can_open_the_folder() {
        use std::os::unix::fs::{PermissionsExt, symlink};
        let place = tempfile::tempdir().unwrap();
        let path = place.path().join("ours");
        let _open = Folder::at(&path).listen().unwrap();
        assert_eq!(fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o700);
        fs::set_permissions(&path, fs::Permissions::from_mode(0o750)).unwrap();
        for error in [Folder::at(&path).listen().err(), Folder::at(&path).trainings().err()] {
            assert!(error.unwrap().to_string().contains("others can open it"));
        }
        // What others put there is not used.
        let link = place.path().join("link");
        symlink(&path, &link).unwrap();
        assert!(Folder::at(&link).listen().unwrap_err().to_string().contains("no folder"));
        // That of the system, which belongs to its administrator.
        if !rustix::process::getuid().is_root() {
            let error = Folder::at("/usr").listen().unwrap_err().to_string();
            assert!(error.contains("another user"), "{error}");
        }
    }

    #[test]
    fn a_path_that_is_too_long_is_explained() {
        let place = tempfile::tempdir().unwrap();
        let error = Folder::at(place.path().join("x".repeat(150))).listen().unwrap_err();
        assert!(error.to_string().contains("cannot open a socket at"), "{error}");
    }
}
