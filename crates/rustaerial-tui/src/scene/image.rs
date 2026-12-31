//! The view as an image, from the renderer.
//!
//! Termite can show images, but always sends them with all pixels of the terminal: for Kitty's
//! protocol without compression, a megabyte or more for each picture, and for the others it
//! draws the whole screen again each time. So there are two ways:
//!
//! - [`Way::Cells`] for Kitty and Ghostty. A small PNG file goes to the terminal, which gets a
//!   number. Then special characters say which part of the picture is where, so for Termite the
//!   picture is ordinary text: it goes away when something else is written there. See
//!   <https://sw.kovidgoyal.net/kitty/graphics-protocol/#unicode-placeholders>.
//! - [`Way::Termite`] for all others, with few pictures.

use std::fmt::{self, Debug, Formatter};
use std::io::{self, Write};
use std::time::{Duration, Instant};

use rustaerial_live::Document;
use termite::{
    CellBuffer, Color, Image, ImageFit, ImageProtocol, ImageView, Node, Size, Style, kitty_delete,
};

use crate::terminal::answers::{cell_pixels, knows_sixel};

/// How an image gets into the terminal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    /// Characters that stand for parts of a picture, which the terminal has.
    Cells,
    /// What Termite does for this protocol.
    Termite(ImageProtocol),
}

/// What is known about the terminal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Abilities {
    /// How it shows images, as far as its variables say.
    pub way: Option<Way>,
    /// It is on another machine, so there may be little room for pictures.
    pub is_remote: bool,
    /// The user said which protocol to use, or none, so nobody has to ask the terminal.
    pub is_set: bool,
}

impl Abilities {
    /// Of the terminal of this process.
    pub fn detect() -> Self {
        Self::from_variables(ImageProtocol::detect(), |name| std::env::var(name).ok())
    }

    fn from_variables(protocol: ImageProtocol, get: impl Fn(&str) -> Option<String>) -> Self {
        // The variable of Termite, which `ImageProtocol::detect` follows.
        let is_set = get("TERMITE_IMAGE_PROTOCOL").is_some_and(|name| !name.is_empty());
        let is_wezterm = get("TERM_PROGRAM").is_some_and(|name| name == "WezTerm");
        let way = match protocol {
            // It does not know the characters, but this protocol too.
            ImageProtocol::Kitty if is_wezterm && !is_set => {
                Some(Way::Termite(ImageProtocol::Iterm2))
            }
            ImageProtocol::Kitty => Some(Way::Cells),
            ImageProtocol::Iterm2 | ImageProtocol::Sixel => Some(Way::Termite(protocol)),
            _ => None,
        };
        let is_remote = ["SSH_CONNECTION", "SSH_TTY"].iter().any(|name| get(name).is_some());
        Self { way, is_remote, is_set }
    }

    /// Whether images are shown without being asked for. What Termite sends is too much for
    /// most connections.
    pub fn is_good(self) -> bool {
        self.way == Some(Way::Cells) || (self.way.is_some() && (!self.is_remote || self.is_set))
    }

    /// Asks the terminal itself whether it knows Sixel, which no variable tells. All others
    /// that Termite knows have a name. Keys that are pressed meanwhile are lost.
    pub fn ask(&mut self) {
        if self.way.is_none() && !self.is_set && knows_sixel() {
            self.way = Some(Way::Termite(ImageProtocol::Sixel));
        }
    }
}

/// The number of the picture in the terminal. The characters have it as their colour, and one
/// below 256 gets through with few colours too. There is one picture, which is replaced.
const ID: u8 = 73;
/// The character that stands for a part of a picture.
const PLACE: char = '\u{10EEEE}';
/// Written over that character, they are its row and column. These are the first ones of
/// `rowcolumn-diacritics.txt` of Kitty.
const NUMBERS: [char; 64] = [
    '\u{305}', '\u{30D}', '\u{30E}', '\u{310}', '\u{312}', '\u{33D}', '\u{33E}', '\u{33F}',
    '\u{346}', '\u{34A}', '\u{34B}', '\u{34C}', '\u{350}', '\u{351}', '\u{352}', '\u{357}',
    '\u{35B}', '\u{363}', '\u{364}', '\u{365}', '\u{366}', '\u{367}', '\u{368}', '\u{369}',
    '\u{36A}', '\u{36B}', '\u{36C}', '\u{36D}', '\u{36E}', '\u{36F}', '\u{483}', '\u{484}',
    '\u{485}', '\u{486}', '\u{487}', '\u{592}', '\u{593}', '\u{594}', '\u{595}', '\u{597}',
    '\u{598}', '\u{599}', '\u{59C}', '\u{59D}', '\u{59E}', '\u{59F}', '\u{5A0}', '\u{5A1}',
    '\u{5A8}', '\u{5A9}', '\u{5AB}', '\u{5AC}', '\u{5AF}', '\u{5C4}', '\u{610}', '\u{611}',
    '\u{612}', '\u{613}', '\u{614}', '\u{615}', '\u{616}', '\u{617}', '\u{657}', '\u{658}',
];

/// The least time between two pictures.
const PERIOD: Duration = Duration::from_millis(66);
/// The same where Termite draws the whole screen again for each.
const SLOW_PERIOD: Duration = Duration::from_millis(333);
/// So many bytes may be sent in a second, on this machine and to another one.
const RATE: [f64; 2] = [4e6, 250e3];
/// So many pixels a picture has at most. The terminal makes it larger.
const PIXELS: [f64; 2] = [400e3, 80e3];
/// About how many bytes Termite needs for each pixel of the terminal, if there is much to see.
const BYTES_PER_PIXEL: f64 = 0.6;
/// After this time, a picture that nothing replaced is sent again when somebody does something:
/// the terminal may have lost it, for example while the shell had it.
const AGAIN: Duration = Duration::from_secs(1);

/// The pictures on their way to the terminal.
pub struct Pictures {
    is_remote: bool,
    /// Where pictures for [`Way::Cells`] go. It is the terminal, except in tests.
    output: Box<dyn Write>,
    shown: Option<Shown>,
    /// When the last one was sent, and when the next one may be.
    sent: Option<(Instant, Instant)>,
    /// Somebody asked for a picture before its time.
    is_waiting: bool,
}

enum Shown {
    /// The PNG file, and for how many characters it was sent.
    File(Vec<u8>, Size),
    Termite(Image),
}

impl Debug for Pictures {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_struct("Pictures").field("sent", &self.sent).finish_non_exhaustive()
    }
}

impl Pictures {
    pub fn new(is_remote: bool) -> Self {
        Self::to(is_remote, Box::new(io::stdout()))
    }

    fn to(is_remote: bool, output: Box<dyn Write>) -> Self {
        Self { is_remote, output, shown: None, sent: None, is_waiting: false }
    }

    /// For a terminal that takes nothing.
    #[cfg(test)]
    pub fn broken() -> Self {
        // It has no room for a single byte.
        Self::to(false, Box::new(io::Cursor::new([0_u8; 0])))
    }

    /// Whether a picture may be there that was not shown because it was too early.
    pub fn is_waiting(&self) -> bool {
        self.is_waiting
    }

    /// The newest picture in this size. Without one, it is not drawn yet.
    pub fn node(
        &mut self,
        key: u64,
        document: &mut Document,
        way: Way,
        size: Size,
    ) -> Result<Option<Node>, String> {
        self.node_with(key, document, way, size, cell_pixels())
    }

    fn node_with(
        &mut self,
        key: u64,
        document: &mut Document,
        way: Way,
        size: Size,
        cell: [u16; 2],
    ) -> Result<Option<Node>, String> {
        if size.columns == 0 || size.rows == 0 {
            return Ok(None);
        }
        document.set_size(self.pixels(size, cell));
        let now = Instant::now();
        self.is_waiting = self.sent.is_some_and(|(_, next)| now < next);
        let picture = if self.is_waiting { None } else { document.take_picture() };
        if let Some(picture) = picture {
            let image = picture?.image;
            if way == Way::Cells {
                let mut file = Vec::new();
                image.encode(&mut file).map_err(|error| error.to_string())?;
                self.send(&file, size)?;
                self.shown = Some(Shown::File(file, size));
            } else {
                let (width, height) = (image.width(), image.height());
                let image = Image::from_rgba(width, height, image.into_pixels());
                self.shown = Some(Shown::Termite(image.map_err(|error| error.to_string())?));
                let bytes = area(size, cell) * BYTES_PER_PIXEL;
                self.note(now, bytes, SLOW_PERIOD);
            }
        } else if let Some(Shown::File(file, sent_for)) = &mut self.shown
            && !self.is_waiting
            && (*sent_for != size
                || (!document.is_running()
                    && self.sent.is_none_or(|(last, _)| last.elapsed() > AGAIN)))
        {
            *sent_for = size;
            let file = file.clone();
            self.send(&file, size)?;
        }
        Ok(match (&self.shown, way) {
            (Some(Shown::File(..)), Way::Cells) => places(key, size),
            (Some(Shown::Termite(image)), Way::Termite(protocol)) => {
                let view = ImageView::new(image.clone());
                let view = view.with_fit(ImageFit::Fill).with_protocol(protocol);
                Some(Node::image(key, view.with_alt("the model")))
            }
            _ => None,
        })
    }

    /// Forgets the picture, here and in the terminal.
    pub fn clear(&mut self) {
        if let Some(Shown::File(..)) = self.shown.take() {
            // If the terminal is gone, Termite finds out as well.
            let _ = self.output.write_all(&kitty_delete(ID.into()));
            let _ = self.output.flush();
        }
        self.is_waiting = false;
    }

    /// The width and height of a picture: as many pixels as the terminal has there, unless
    /// that is too much.
    fn pixels(&self, size: Size, cell: [u16; 2]) -> [u32; 2] {
        let most = PIXELS[usize::from(self.is_remote)];
        let scale = (most / area(size, cell)).sqrt().min(1.0);
        let side = |cells: u16, pixels: u16| {
            let side = f64::from(cells) * f64::from(pixels) * scale;
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "small")]
            let side = side.round().max(1.0) as u32;
            side
        };
        [side(size.columns, cell[0]), side(size.rows, cell[1])]
    }

    fn send(&mut self, file: &[u8], size: Size) -> Result<(), String> {
        let started = Instant::now();
        let bytes = transmission(file, size);
        let sent = self.output.write_all(&bytes).and_then(|()| self.output.flush());
        sent.map_err(|error| format!("the terminal takes no picture: {error}"))?;
        #[allow(clippy::cast_precision_loss, reason = "about")]
        self.note(started, bytes.len() as f64, PERIOD);
        Ok(())
    }

    /// Finds out when there is room for the next one.
    fn note(&mut self, started: Instant, bytes: f64, period: Duration) {
        let rate = RATE[usize::from(self.is_remote)];
        // Writing waits when the terminal is slow. Most of the time is for everything else.
        let least = period.max(started.elapsed() * 4);
        let wait = Duration::try_from_secs_f64(bytes / rate).unwrap_or(AGAIN).max(least);
        self.sent = Some((Instant::now(), started + wait));
    }
}

/// How many pixels a part of the terminal has.
fn area(size: Size, cell: [u16; 2]) -> f64 {
    let sides = [size.columns, size.rows, cell[0], cell[1]];
    sides.into_iter().map(|side| f64::from(side.max(1))).product()
}

/// Gives a PNG file to the terminal, to be shown in so many characters.
fn transmission(file: &[u8], size: Size) -> Vec<u8> {
    // The protocol allows 4096 characters at once.
    const PIECE: usize = 4096 / 4 * 3;
    let rows = size.rows.min(MOST_ROWS);
    let mut bytes = Vec::with_capacity(file.len() / 3 * 4 + 1024);
    let mut start = format!("a=T,U=1,f=100,q=2,i={ID},c={},r={rows},", size.columns);
    let mut pieces = file.chunks(PIECE).peekable();
    while let Some(piece) = pieces.next() {
        let more = u8::from(pieces.peek().is_some());
        bytes.extend(format!("\x1b_G{start}m={more};").bytes());
        encode(piece, &mut bytes);
        bytes.extend(b"\x1b\\");
        start.clear();
    }
    bytes
}

/// Base64, as in RFC 4648.
fn encode(piece: &[u8], text: &mut Vec<u8>) {
    const SIGNS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for three in piece.chunks(3) {
        let bits = (0..3)
            .fold(0, |bits, at| bits << 8 | u32::from(three.get(at).copied().unwrap_or_default()));
        for sign in 0..4 {
            let is_there = sign <= three.len();
            text.push(if is_there { SIGNS[(bits >> (18 - 6 * sign) & 63) as usize] } else { b'=' });
        }
    }
}

/// There is a number for each row up to this one.
#[allow(clippy::cast_possible_truncation, reason = "it is 64")]
const MOST_ROWS: u16 = NUMBERS.len() as u16;

/// The characters for all parts of the picture. Only the first in a row says where it is; each
/// of the others is one to the right of the one before.
fn places(key: u64, size: Size) -> Option<Node> {
    let mut cells = CellBuffer::new(size)?;
    let style = Style::new().with_foreground(Color::Indexed(ID));
    let top = size.rows.saturating_sub(MOST_ROWS) / 2;
    for (row, number) in (top..size.rows).zip(NUMBERS) {
        let first = String::from_iter([PLACE, number, NUMBERS[0]]);
        for column in 0..size.columns {
            let mut sign = [0; 4];
            let text = if column == 0 { &first } else { &*PLACE.encode_utf8(&mut sign) };
            cells.put_glyph(column, row, text, style.into());
        }
    }
    Some(Node::cell_buffer(key, cells))
}

#[cfg(all(test, unix))]
mod in_a_terminal;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::lines;

    pub fn find(bytes: &[u8], start: &[u8]) -> Option<usize> {
        bytes.windows(start.len()).position(|part| part == start)
    }

    /// What is between two texts, for each time that both are there.
    pub fn between<'b>(mut bytes: &'b [u8], start: &[u8], end: &[u8]) -> Vec<&'b [u8]> {
        let mut found = Vec::new();
        while let Some(at) = find(bytes, start) {
            bytes = &bytes[at + start.len()..];
            let Some(length) = find(bytes, end) else { break };
            found.push(&bytes[..length]);
            bytes = &bytes[length + end.len()..];
        }
        found
    }

    #[test]
    fn a_file_arrives_as_it_was_sent() {
        let size = Size::new(20, 10);
        for length in [0_usize, 1, 2, 3, 3071, 3072, 3073, 10_000] {
            let file: Vec<u8> = (0..length).map(|at| u8::try_from(at * 7 % 251).unwrap()).collect();
            let bytes = transmission(&file, size);
            let parts = between(&bytes, b"\x1b_G", b"\x1b\\");
            assert_eq!(parts.len(), length.div_ceil(3072));
            let text: Vec<u8> = parts
                .iter()
                .flat_map(|part| part.rsplit(|it| *it == b';').next().unwrap())
                .copied()
                .collect();
            assert_eq!(text.len(), length.div_ceil(3) * 4);
            let value = |sign: u8| match sign {
                b'A'..=b'Z' => sign - b'A',
                b'a'..=b'z' => sign - b'a' + 26,
                b'0'..=b'9' => sign - b'0' + 52,
                b'+' => 62,
                _ => 63,
            };
            let mut back: Vec<u8> = Vec::new();
            for four in text.chunks(4) {
                let bits =
                    four.iter().fold(0_u32, |bits, sign| bits << 6 | u32::from(value(*sign)));
                back.extend(&bits.to_be_bytes()[1..4]);
            }
            assert_eq!(back[..length], file);
        }
    }

    #[test]
    fn every_character_has_its_part_of_the_picture() {
        let size = Size::new(49, 70);
        let shown = lines(places(1, size).unwrap(), size);
        assert_eq!(shown[2].trim(), "");
        for (row, number) in (3..67).zip(NUMBERS) {
            let first = String::from_iter([PLACE, number, NUMBERS[0]]);
            assert_eq!(shown[row], first + &PLACE.to_string().repeat(48));
        }
    }

    #[test]
    fn the_variables_of_the_terminal_decide() {
        let find = |variables: &[(&str, &str)]| {
            let get = |name: &str| {
                let found = variables.iter().find(|(other, _)| *other == name);
                found.map(|(_, value)| (*value).to_owned())
            };
            let protocol = match get("TERMITE_IMAGE_PROTOCOL").or(get("KIND")).as_deref() {
                Some("kitty") => ImageProtocol::Kitty,
                Some("sixel") => ImageProtocol::Sixel,
                _ => ImageProtocol::Cells,
            };
            let abilities = Abilities::from_variables(protocol, get);
            (abilities.way, abilities.is_good())
        };
        let iterm2 = Way::Termite(ImageProtocol::Iterm2);
        let sixel = Way::Termite(ImageProtocol::Sixel);
        assert_eq!(find(&[]), (None, false));
        assert_eq!(find(&[("KIND", "kitty")]), (Some(Way::Cells), true));
        assert_eq!(find(&[("KIND", "kitty"), ("SSH_TTY", "x")]), (Some(Way::Cells), true));
        assert_eq!(find(&[("KIND", "kitty"), ("TERM_PROGRAM", "WezTerm")]), (Some(iterm2), true));
        assert_eq!(find(&[("KIND", "sixel")]), (Some(sixel), true));
        assert_eq!(find(&[("KIND", "sixel"), ("SSH_TTY", "x")]), (Some(sixel), false));
        let set = [("TERMITE_IMAGE_PROTOCOL", "sixel"), ("SSH_TTY", "x")];
        assert_eq!(find(&set), (Some(sixel), true));
    }

    #[test]
    fn pictures_have_limits() {
        let near = Pictures::to(false, Box::new(io::sink()));
        let far = Pictures::to(true, Box::new(io::sink()));
        assert_eq!(near.pixels(Size::new(49, 11), [8, 16]), [392, 176]);
        for (pictures, most) in [(near, 400_000), (far, 80_000)] {
            let [width, height] = pictures.pixels(Size::new(400, 200), [20, 40]);
            assert!(width * height < most + 2_000 && width == height, "{width} {height}");
            assert_eq!(pictures.pixels(Size::new(1, 1), [0, 0]), [1, 1]);
        }
        let mut far = Pictures::to(true, Box::new(io::sink()));
        far.note(Instant::now(), 500e3, PERIOD);
        let (last, next) = far.sent.unwrap();
        assert!((1.9..2.1).contains(&(next - last).as_secs_f64()));
    }
}
