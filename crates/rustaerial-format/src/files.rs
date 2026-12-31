//! Where the reader gets files from.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, ErrorKind, Read};
use std::path::{Path, PathBuf};

use crate::paths;

/// The largest file that [`Disk`] and [`Folder`] read, in bytes.
pub const MAX_FILE_SIZE: u64 = 1 << 30;

/// Gives the reader the files that a model names.
///
/// A model can name any file, also with `..` or from the root of the disk. A
/// program that loads models from others should use [`Folder`] or its own
/// implementation, not [`Disk`].
///
/// Paths are complete: the folder of the model and the like are already joined.
/// Folders are separated by `/`.
pub trait Files {
    /// The content of a file.
    ///
    /// # Errors
    ///
    /// When there is no such file, or it may not be read.
    fn read(&self, path: &str) -> io::Result<Vec<u8>>;

    /// Whether [`read`](Self::read) would find this file.
    fn exists(&self, path: &str) -> bool {
        self.read(path).is_ok()
    }

    /// Why this file may not be read, whether it is there or not. A message about a file
    /// that was not found then says this instead. `None` if it may be read.
    ///
    /// Without its own version, everything may be read. [`read`](Self::read) must refuse
    /// the same files by itself.
    fn refusal(&self, _path: &str) -> Option<String> {
        None
    }

    /// Asks for memory before it is taken. The reader calls this with estimates while it
    /// loads: a small file can ask for a model that needs very much. It asks often, so this is
    /// also a way to end a loading that takes too long.
    ///
    /// Without its own version, there is no limit but those of the reader.
    ///
    /// # Errors
    ///
    /// Why loading must end. The reader reports it with the place in the file.
    fn reserve(&self, _bytes: u64) -> io::Result<()> {
        Ok(())
    }
}

/// Completes a message about a file for which [`Files::exists`] says no.
pub(crate) fn why_missing(files: &dyn Files, path: &str) -> String {
    match files.refusal(path) {
        Some(reason) => format!("the file '{path}' may not be read: {reason}"),
        None => format!("there is no file '{path}'"),
    }
}

/// All files that the program itself may read.
#[derive(Clone, Copy, Debug, Default)]
pub struct Disk;

impl Files for Disk {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        read(Path::new(path))
    }

    fn exists(&self, path: &str) -> bool {
        Path::new(path).is_file()
    }
}

/// Only the files in one folder and in the folders inside it. Links that lead
/// out of it are not followed. Paths begin in this folder.
///
/// It looks where a path leads and opens the file after that. So it is enough against
/// files from others, but not against a program that changes links at the same moment.
#[derive(Clone, Debug)]
pub struct Folder {
    root: PathBuf,
}

impl Folder {
    /// # Errors
    ///
    /// When there is no such folder.
    pub fn new(root: impl AsRef<Path>) -> io::Result<Self> {
        Ok(Self { root: root.as_ref().canonicalize()? })
    }

    fn outside(&self) -> io::Error {
        let folder = self.root.display();
        io::Error::new(ErrorKind::PermissionDenied, format!("not inside the folder {folder}"))
    }

    fn find(&self, path: &str) -> io::Result<PathBuf> {
        // The same answer for files that exist outside and those that do not.
        let found = self.root.join(path).canonicalize().map_err(|error| {
            let leaves = paths::reduce(path).starts_with("..") || Path::new(path).has_root();
            if leaves { self.outside() } else { error }
        })?;
        if found.starts_with(&self.root) { Ok(found) } else { Err(self.outside()) }
    }
}

impl Files for Folder {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        read(&self.find(path)?)
    }

    fn exists(&self, path: &str) -> bool {
        self.find(path).is_ok_and(|path| path.is_file())
    }

    fn refusal(&self, path: &str) -> Option<String> {
        let error = self.find(path).err()?;
        (error.kind() == ErrorKind::PermissionDenied).then(|| error.to_string())
    }
}

/// Files that are only in memory, by their paths.
#[derive(Clone, Debug, Default)]
pub struct Memory {
    files: BTreeMap<String, Vec<u8>>,
}

impl Memory {
    /// No files.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The same with one more file.
    #[must_use]
    pub fn with(mut self, path: &str, content: impl Into<Vec<u8>>) -> Self {
        self.files.insert(paths::reduce(path), content.into());
        self
    }
}

impl Files for Memory {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        let found = self.files.get(&paths::reduce(path)).cloned();
        found.ok_or_else(|| io::Error::new(ErrorKind::NotFound, "no such file"))
    }

    fn exists(&self, path: &str) -> bool {
        self.files.contains_key(&paths::reduce(path))
    }
}

fn read(path: &Path) -> io::Result<Vec<u8>> {
    // Opening a pipe can wait for ever, and a device can be endless.
    if !std::fs::metadata(path)?.is_file() {
        return Err(io::Error::new(ErrorKind::InvalidInput, "not a file"));
    }
    let mut content = Vec::new();
    File::open(path)?.take(MAX_FILE_SIZE + 1).read_to_end(&mut content)?;
    if content.len() as u64 > MAX_FILE_SIZE {
        let problem = format!("larger than {MAX_FILE_SIZE} bytes");
        return Err(io::Error::new(ErrorKind::FileTooLarge, problem));
    }
    Ok(content)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_folder_gives_only_what_is_inside() {
        let temporary = tempfile::tempdir().unwrap();
        let root = temporary.path().join("models");
        std::fs::create_dir_all(root.join("sub")).unwrap();
        std::fs::write(root.join("sub/a.xml"), "a").unwrap();
        std::fs::write(temporary.path().join("secret"), "s").unwrap();
        let files = Folder::new(&root).unwrap();
        assert_eq!(files.read("sub/a.xml").unwrap(), b"a");
        assert_eq!(files.read("sub/../sub/a.xml").unwrap(), b"a");
        assert!(files.exists("sub/a.xml") && !files.exists("sub") && !files.exists("b.xml"));
        let secret = temporary.path().join("secret");
        for path in ["../secret", "sub/../../secret", secret.to_str().unwrap()] {
            let error = files.read(path).unwrap_err();
            assert_eq!(error.kind(), ErrorKind::PermissionDenied, "{path}");
            assert!(!files.exists(path));
            assert_eq!(Disk.read(&root.join(path).to_string_lossy()).unwrap(), b"s");
        }
        assert_eq!(files.read("../missing").unwrap_err().kind(), ErrorKind::PermissionDenied);
        assert_eq!(files.read("missing").unwrap_err().kind(), ErrorKind::NotFound);
    }

    #[cfg(unix)]
    #[test]
    fn links_out_of_the_folder_and_devices_are_refused() {
        let temporary = tempfile::tempdir().unwrap();
        let root = temporary.path().join("models");
        std::fs::create_dir(&root).unwrap();
        std::fs::write(temporary.path().join("secret"), "s").unwrap();
        std::os::unix::fs::symlink("../secret", root.join("link")).unwrap();
        assert!(Folder::new(&root).unwrap().read("link").is_err());
        assert!(Disk.read("/dev/zero").is_err());
        assert!(Disk.read(&root.to_string_lossy()).is_err());
    }
}
