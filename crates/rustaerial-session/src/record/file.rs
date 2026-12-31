//! A file that can be read at any time while it grows.

use std::fs::File;
use std::io::{self, Seek, SeekFrom, Write};
use std::path::Path;

use crate::{Access, Storage};

/// Has rows, and behind them perhaps a footer that a reader needs. New rows replace
/// the footer, and a new one follows them.
///
/// Rows and footer go to the system together. So if this program is killed, the file
/// is as after one of the calls. Only a crash of the whole system can leave something
/// else.
#[derive(Debug)]
pub(super) struct GrowingFile {
    file: File,
    /// Where the footer begins.
    end: u64,
    footer: Vec<u8>,
}

impl GrowingFile {
    /// Without `overwrite`, there must be no such file yet.
    pub fn create(path: &Path, overwrite: bool, storage: &dyn Storage) -> io::Result<Self> {
        let file =
            if overwrite { replace(path, storage)? } else { storage.open(path, Access::New)? };
        Ok(Self { file, end: 0, footer: Vec::new() })
    }

    /// Adds these bytes, and then the footer. After an error, such as a full disk, the
    /// file is as it was before.
    pub fn append(&mut self, bytes: &[u8], footer: Vec<u8>) -> io::Result<()> {
        let written = self.write_at_end(&[bytes, &footer].concat());
        if written.is_ok() {
            self.end += bytes.len() as u64;
            self.footer = footer;
        } else {
            // The error of before matters more than one here.
            let _ = self.restore();
        }
        written
    }

    /// Takes away what was written after the last good call.
    fn restore(&mut self) -> io::Result<()> {
        self.file.set_len(self.end)?;
        self.file.seek(SeekFrom::Start(self.end))?;
        self.file.write_all(&self.footer)
    }

    fn write_at_end(&mut self, bytes: &[u8]) -> io::Result<()> {
        // A pipe cannot go back, and without a footer it need not.
        if !self.footer.is_empty() {
            self.file.seek(SeekFrom::Start(self.end))?;
        }
        self.file.write_all(bytes)
    }
}

/// An empty file at this place. An old one is not emptied but gets out of the way,
/// because it can have a second name, a hard link, that must keep its content.
fn replace(path: &Path, storage: &dyn Storage) -> io::Result<File> {
    // This also refuses a file that is protected from writing.
    let old = storage.open(path, Access::Write)?;
    let about = old.metadata()?;
    // A pipe or device cannot be replaced, and has nothing to lose.
    if !about.is_file() || about.len() == 0 {
        return Ok(old);
    }
    drop(old);
    // A symbolic link stays, and what it leads to is replaced.
    let place = storage.real_path(path).unwrap_or_else(|_| path.to_owned());
    storage.remove(&place)?;
    let new = storage.open(&place, Access::New)?;
    new.set_permissions(about.permissions())?;
    Ok(new)
}

#[cfg(test)]
mod tests {
    use std::fs;

    use rustaerial::format::Disk;

    use super::*;

    #[test]
    fn a_footer_is_always_at_the_end() {
        let folder = tempfile::tempdir().unwrap();
        let path = folder.path().join("a");
        let mut file = GrowingFile::create(&path, false, &Disk).unwrap();
        for (bytes, footer, content) in
            [("", "|0", "|0"), ("one", "|3", "one|3"), ("two", "|6", "onetwo|6")]
        {
            file.append(bytes.as_bytes(), footer.into()).unwrap();
            assert_eq!(std::fs::read_to_string(&path).unwrap(), content);
        }
        assert_eq!(
            GrowingFile::create(&path, false, &Disk).unwrap_err().kind(),
            io::ErrorKind::AlreadyExists
        );
    }

    #[test]
    fn a_replaced_file_keeps_its_other_name() {
        let folder = tempfile::tempdir().unwrap();
        let [path, other] = ["a", "b"].map(|name| folder.path().join(name));
        fs::write(&path, "mine").unwrap();
        fs::hard_link(&path, &other).unwrap();
        GrowingFile::create(&path, true, &Disk).unwrap().append(b"new", Vec::new()).unwrap();
        assert_eq!(fs::read_to_string(&path).unwrap(), "new");
        assert_eq!(fs::read_to_string(&other).unwrap(), "mine");
    }

    #[cfg(unix)]
    #[test]
    fn a_replaced_file_keeps_its_rights_and_links() {
        use std::os::unix::fs::{PermissionsExt, symlink};
        let folder = tempfile::tempdir().unwrap();
        let [path, link] = ["a", "link"].map(|name| folder.path().join(name));
        fs::write(&path, "mine").unwrap();
        fs::set_permissions(&path, fs::Permissions::from_mode(0o600)).unwrap();
        symlink(&path, &link).unwrap();
        GrowingFile::create(&link, true, &Disk).unwrap().append(b"new", Vec::new()).unwrap();
        assert!(fs::symlink_metadata(&link).unwrap().is_symlink());
        assert_eq!(fs::read_to_string(&path).unwrap(), "new");
        assert_eq!(fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        // What is protected from writing stays.
        fs::set_permissions(&path, fs::Permissions::from_mode(0o400)).unwrap();
        // Only an administrator may write there all the same.
        let is_refused = GrowingFile::create(&path, true, &Disk).is_err();
        assert!(!is_refused || fs::read_to_string(&path).unwrap() == "new");
    }

    #[test]
    fn a_failed_write_leaves_the_file_as_it_was() {
        let folder = tempfile::tempdir().unwrap();
        let path = folder.path().join("a");
        for footer in ["", "|3"] {
            let mut file = GrowingFile::create(&path, true, &Disk).unwrap();
            file.append(b"one", footer.into()).unwrap();
            // As a full disk does it: a part of the bytes, over the footer.
            file.write_at_end(b"two and a h").unwrap();
            file.restore().unwrap();
            assert_eq!(std::fs::read_to_string(&path).unwrap(), format!("one{footer}"));
            file.append(b"two", footer.into()).unwrap();
            assert_eq!(std::fs::read_to_string(&path).unwrap(), format!("onetwo{footer}"));
        }
    }
}
