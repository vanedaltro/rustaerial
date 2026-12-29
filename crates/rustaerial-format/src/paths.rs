//! Paths of files as MuJoCo treats them: `/` and `\` both separate folders, on
//! every system.
//!
//! The rules are those of `FilePath` in `user_util.cc` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md. Only the network paths of Windows, such as `\\server\models`,
//! have no meaning there.

/// What Windows puts in front of a path that it takes exactly as written. Then `/`
/// separates nothing. The standard library gives such paths.
const EXACT: &str = r"\\?\";

pub(crate) fn is_separator(c: char) -> bool {
    c == '/' || c == '\\'
}

/// How much of the path says where it begins, such as `/` or `C:\`. Zero for a
/// path that begins in the current folder.
fn prefix_length(path: &str) -> usize {
    if path.starts_with(EXACT) {
        return EXACT.len();
    }
    if path.starts_with(is_separator) {
        // Two begin a network path. Other systems treat them like one.
        return if path[1..].starts_with(is_separator) { 2 } else { 1 };
    }
    [":/", ":\\"].iter().find_map(|mark| path.find(mark)).map_or(0, |place| place + 2)
}

/// Whether the path does not depend on the current folder.
fn is_absolute(path: &str) -> bool {
    prefix_length(path) > 0
}

/// The path with `/` between folders and without detours such as `a/../`.
pub(crate) fn reduce(path: &str) -> String {
    let (prefix, rest) = path.split_at(prefix_length(path));
    let mut parts: Vec<&str> = Vec::new();
    let mut waiting = rest.split(is_separator).peekable();
    while let Some(part) = waiting.next() {
        let is_last = waiting.peek().is_none();
        if is_last {
            parts.push(part);
        } else if part == ".." && parts.last().is_some_and(|last| *last != "..") {
            parts.pop();
        } else if part != "." && !part.is_empty() {
            parts.push(part);
        }
    }
    let separator = if prefix == EXACT { r"\" } else { "/" };
    format!("{prefix}{}", parts.join(separator))
}

/// `path` as seen from `folder`.
pub(crate) fn join(folder: &str, path: &str) -> String {
    if is_absolute(path) || folder.is_empty() {
        return reduce(path);
    }
    let separator = if folder.ends_with(is_separator) { "" } else { "/" };
    reduce(&format!("{folder}{separator}{path}"))
}

/// The folder of a file, with the separator at its end. Empty for a file in the
/// current folder.
pub(crate) fn folder(path: &str) -> &str {
    &path[..path.rfind(is_separator).map_or(0, |last| last + 1)]
}

/// The path without its folders.
pub(crate) fn file_name(path: &str) -> &str {
    &path[folder(path).len()..]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paths_are_joined_as_mujoco_does() {
        for (folder, path, joined) in [
            ("", "a.xml", "a.xml"),
            ("m/", "a.xml", "m/a.xml"),
            ("m", "sub\\a.xml", "m/sub/a.xml"),
            ("m/n/", "../a.xml", "m/a.xml"),
            ("", "../a.xml", "../a.xml"),
            ("..", "../a.xml", "../../a.xml"),
            ("/m/", "./x/.//a.xml", "/m/x/a.xml"),
            ("/m/", "/a.xml", "/a.xml"),
            ("m/", "C:\\d\\a.xml", "C:\\d/a.xml"),
            ("m/", "", "m/"),
            (r"\\server\share\m\", "a.xml", r"\\server/share/m/a.xml"),
            (r"\\server\share\m\", r"..\a.xml", r"\\server/share/a.xml"),
            ("m/", "//server/share/a.xml", "//server/share/a.xml"),
            (r"\\?\C:\m\", "n/a.xml", r"\\?\C:\m\n\a.xml"),
            (r"\\?\C:\m\", "../a.xml", r"\\?\C:\a.xml"),
        ] {
            assert_eq!(join(folder, path), joined, "{folder} {path}");
        }
        assert_eq!((super::folder("a/b\\c.xml"), file_name("a/b\\c.xml")), ("a/b\\", "c.xml"));
        assert_eq!((super::folder("c.xml"), file_name("c.xml")), ("", "c.xml"));
    }
}
