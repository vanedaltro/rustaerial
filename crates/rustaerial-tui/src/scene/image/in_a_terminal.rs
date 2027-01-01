//! Runs the app in a terminal and reads the pictures that it sends. Not on Windows, where the
//! system reads all that a program sends to a terminal of this kind, and drops pictures.

use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};

use portable_pty::CommandBuilder;
use rustaerial_session::LoadRequest;
use termite::Image;

use super::PLACE;
use super::tests::{between, find};
use crate::scene::tests::DETECT;
use crate::testing::pty::Pty;
use crate::{Look, Source};

/// Says to a test program that it shall show the example instead of testing.
const PART: &str = "RUSTAERIAL_TUI_IMAGES";

#[test]
fn a_program_for_the_others() {
    if std::env::var_os(PART).is_some() {
        let example = "../../examples/quadrotor.xml";
        let example = Path::new(env!("CARGO_MANIFEST_DIR")).join(example);
        let start = Box::new(LoadRequest::file(""));
        let _ = crate::run(&Source::Files { files: vec![example], start }, Look::Terminal);
    }
}

/// The app with the example in a terminal of 80 by 24, which shows images in this way.
/// `colours` is what it says in `COLORTERM`, which SSH and xterm leave empty.
fn app(protocol: &str, colours: &str) -> Pty {
    let mut command = CommandBuilder::new(std::env::current_exe().unwrap());
    let test = "scene::image::in_a_terminal::a_program_for_the_others";
    command.args(["--exact", test, "--nocapture"]);
    command.env(PART, "1");
    command.env(DETECT, "1");
    command.env("TERMITE_IMAGE_PROTOCOL", protocol);
    command.env("COLORTERM", colours);
    for name in ["SSH_CONNECTION", "SSH_TTY"] {
        command.env_remove(name);
    }
    let pty = Pty::start(command, [80, 24]);
    pty.wait_for("paused");
    pty
}

/// All whole pictures in what was sent by Kitty's protocol, each with its first words.
fn kitty_pictures(bytes: &[u8]) -> Vec<(String, Image)> {
    let mut pictures = Vec::new();
    let mut now: Option<(String, String)> = None;
    for part in between(bytes, b"\x1b_G", b"\x1b\\") {
        let part = std::str::from_utf8(part).unwrap();
        let Some((words, data)) = part.split_once(';') else { continue };
        assert!(data.len() <= 4096);
        let (_, text) = now.get_or_insert_with(|| (words.to_owned(), String::new()));
        text.push_str(data);
        if words.ends_with("m=0") {
            let (words, text) = now.take().unwrap();
            pictures.push((words, Image::decode_base64(&text).unwrap()));
        }
    }
    pictures
}

/// Reads Sixel as the manual of the VT330 explains it: rows of six dots, one colour after
/// the other.
fn sixel_picture(data: &[u8]) -> (usize, usize, Vec<[u8; 3]>) {
    let text = std::str::from_utf8(data).unwrap();
    let (mut width, mut height, mut pixels) = (0, 0, Vec::new());
    let mut colors = vec![[0; 3]; 256];
    let (mut color, mut x, mut y, mut repeat) = ([0; 3], 0, 0, 1);
    let mut signs = text.chars().peekable();
    while let Some(sign) = signs.next() {
        let mut numbers = || {
            let mut list = vec![0_usize];
            while let Some(next) = signs.next_if(|next| next.is_ascii_digit() || *next == ';') {
                match next.to_digit(10) {
                    Some(digit) => {
                        let last = list.last_mut().unwrap();
                        *last = *last * 10 + digit as usize;
                    }
                    None => list.push(0),
                }
            }
            list
        };
        match sign {
            '"' => {
                let size = numbers();
                (width, height) = (size[2], size[3]);
                pixels = vec![[0; 3]; width * height];
            }
            '#' => {
                let list = numbers();
                if let [number, 2, red, green, blue] = list[..] {
                    let part = |percent: usize| u8::try_from(percent * 255 / 100).unwrap();
                    colors[number] = [part(red), part(green), part(blue)];
                }
                color = colors[list[0]];
            }
            '!' => repeat = numbers()[0],
            '$' => x = 0,
            '-' => (x, y) = (0, y + 6),
            '?'..='~' => {
                let bits = sign as usize - 63;
                for x in x..x + repeat {
                    for bit in (0..6).filter(|bit| bits >> bit & 1 == 1) {
                        pixels[(y + bit) * width + x] = color;
                    }
                }
                (x, repeat) = (x + repeat, 1);
            }
            _ => panic!("{sign} in a picture"),
        }
    }
    (width, height, pixels)
}

/// The example is grey, on a floor that is brighter than the sky is dark.
fn is_a_view(pixels: &[[u8; 3]]) {
    let kinds: std::collections::HashSet<_> = pixels.iter().collect();
    assert!(kinds.len() > 4, "only {} colours", kinds.len());
}

fn colours(image: &Image) -> Vec<[u8; 3]> {
    let pixels = image.pixels().pixels().as_chunks::<4>().0;
    pixels.iter().map(|[red, green, blue, _]| [*red, *green, *blue]).collect()
}

#[test]
fn kitty_gets_small_files_and_characters() {
    if !rustaerial_live::drawing::can_test() {
        return;
    }
    let mut pty = app("kitty", "truecolor");
    pty.wait("image", |pty| pty.text().contains(PLACE));
    let (words, image) = kitty_pictures(&pty.bytes()).pop().unwrap();
    assert_eq!(words, "a=T,U=1,f=100,q=2,i=73,c=49,r=11,m=1");
    assert_eq!((image.width(), image.height()), (392, 176));
    is_a_view(&colours(&image));
    // A picture that stands still is sent once, or twice if somebody does something. On a busy
    // machine the last one can take a while.
    let count = |pty: &Pty| kitty_pictures(&pty.bytes()).len();
    pty.wait("end of the pictures", |pty| {
        let before = count(pty);
        thread::sleep(Duration::from_millis(700));
        count(pty) == before
    });
    let before = count(&pty);
    let (bytes, started) = (pty.bytes().len(), Instant::now());
    pty.send(" ");
    thread::sleep(Duration::from_secs(1));
    pty.wait("moving pictures", |pty| count(pty) > before + 1);
    let time = started.elapsed().as_secs_f64();
    #[allow(clippy::cast_precision_loss, reason = "small numbers")]
    let (pictures, bytes) =
        ((count(&pty) - before) as f64 / time, (pty.bytes().len() - bytes) as f64 / time);
    println!("Kitty: {pictures:.1} pictures and {:.0} kB in a second", bytes / 1e3);
    assert!(pictures < 17.0, "{pictures} in a second");
    assert!(bytes < 4e6, "{bytes} in a second");
    // Help takes its place, without a word to the terminal.
    pty.send("?");
    pty.wait("help", |pty| pty.text().contains("Esc to go") && !pty.text().contains(PLACE));
    pty.send("?");
    pty.wait("image", |pty| pty.text().contains(PLACE));
    // Lines take the picture away.
    pty.send("v");
    pty.wait("lines", |pty| !pty.text().contains(PLACE));
    assert!(find(&pty.bytes(), b"\x1b_Ga=d,d=I,i=73,q=2\x1b\\").is_some());
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
    assert!(pty.is_restored());
}

#[test]
fn iterm2_and_sixel_get_pictures_from_termite() {
    if !rustaerial_live::drawing::can_test() {
        return;
    }
    let all = "truecolor";
    for (protocol, known) in [("iterm2", all), ("sixel", all), ("iterm2", ""), ("sixel", "")] {
        let ends: [&[u8]; 2] = match protocol {
            "iterm2" => [b"\x1b]1337;File=", b"\x07"],
            _ => [b"\x1bP0;1;0q", b"\x1b\\"],
        };
        let pictures = |pty: &Pty| {
            let bytes = pty.bytes();
            between(&bytes, ends[0], ends[1]).into_iter().map(<[u8]>::to_vec).collect::<Vec<_>>()
        };
        let mut pty = app(protocol, known);
        pty.wait("image", |pty| !pictures(pty).is_empty());
        let picture = pictures(&pty).pop().unwrap();
        let (size, colours) = if protocol == "iterm2" {
            let (words, data) = std::str::from_utf8(&picture).unwrap().split_once(':').unwrap();
            assert!(words.contains("width=49;height=11"), "{words}");
            let image = Image::decode_base64(data).unwrap();
            ((image.width() as usize, image.height() as usize), colours(&image))
        } else {
            let (width, height, pixels) = sixel_picture(&picture);
            ((width, height), pixels)
        };
        assert_eq!(size, (392, 176));
        is_a_view(&colours);
        let (before, bytes) = (pictures(&pty).len(), pty.bytes().len());
        pty.send(" ");
        thread::sleep(Duration::from_secs(3));
        let count = pictures(&pty).len() - before;
        let bytes = pty.bytes().len() - bytes;
        println!(
            "{protocol}: {count} pictures and {} kB in three seconds, {} bytes for one",
            bytes / 1000,
            picture.len()
        );
        assert!((1..=11).contains(&count), "{count} in three seconds");
        pty.send("q");
        assert_eq!(pty.end(), Ok(0));
        assert!(pty.is_restored());
    }
}

/// Somebody presses the key until it says image, and the terminal is asked.
#[test]
fn a_terminal_without_a_name_is_asked() {
    if !rustaerial_live::drawing::can_test() {
        return;
    }
    for (answer, colours, has_sixel) in
        [("\x1b[?62;4c", "truecolor", true), ("\x1b[?62;4c", "", true), ("\x1b[?62;22c", "", false)]
    {
        let mut pty = app("", colours);
        pty.send("vv");
        pty.wait("question", |pty| find(&pty.bytes(), b"\x1b[c").is_some());
        pty.send(answer);
        if has_sixel {
            pty.wait("image", |pty| find(&pty.bytes(), b"\x1bP0;1;0q").is_some());
        } else {
            pty.wait_for("This terminal shows no images");
        }
        pty.send("q");
        assert_eq!(pty.end(), Ok(0));
    }
}
