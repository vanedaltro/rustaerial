//! `texture`: pictures from PNG files, and those that a few words describe. The rules are
//! those of `mjCTexture` in `user_objects.cc` of MuJoCo 4.2.0, see THIRD-PARTY.md.

mod builtin;
mod png;

use rustaerial_model::scene::{Texture, TextureKind};

use self::builtin::{Mark, Pattern, Recipe};
use self::png::{Picture, Room, read_png};
use super::{find, name};
use crate::compile::bodies::Item;
use crate::compile::{Context, Source};
use crate::files::why_missing;
use crate::names::Kind;
use crate::report::Report;
use crate::value::Layers;

/// The most bytes of all textures together. A few letters can ask for any number, and a small
/// file can have a large picture inside.
const MOST_BYTES: usize = 1 << 30;

/// The attributes for the sides of a cube, in the order in which they are kept.
const SIDES: [&str; 6] = ["fileright", "fileleft", "fileup", "filedown", "filefront", "fileback"];
/// The letters for the same in `gridlayout`.
const LETTERS: [u8; 6] = *b"RLUDFB";

const KINDS: [(&str, TextureKind); 3] =
    [("2d", TextureKind::Flat), ("cube", TextureKind::Cube), ("skybox", TextureKind::Sky)];
const PATTERNS: [(&str, Option<Pattern>); 4] = [
    ("none", None),
    ("gradient", Some(Pattern::Gradient)),
    ("checker", Some(Pattern::Checker)),
    ("flat", Some(Pattern::Flat)),
];
const MARKS: [(&str, Mark); 4] =
    [("none", Mark::None), ("edge", Mark::Edge), ("cross", Mark::Cross), ("random", Mark::Random)];
/// `auto` leaves it to the file.
const COLOR_SPACES: [(&str, Option<bool>); 3] =
    [("auto", None), ("linear", Some(false)), ("sRGB", Some(true))];

/// The attributes that can also stand in a default class.
struct Values {
    kind: TextureKind,
    pattern: Option<Pattern>,
    recipe: Recipe,
    /// `None` if the file decides it.
    is_srgb: Option<bool>,
    channels: i32,
    is_mirrored: bool,
    is_upside_down: bool,
    grid: Grid,
}

/// Where the sides of a cube are in one picture.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Grid {
    rows: usize,
    columns: usize,
    /// A letter for each part, row by row.
    letters: Vec<u8>,
}

pub(super) fn check_default(layers: &Layers<'_>, report: &mut Report) {
    read(layers, report);
}

fn read(layers: &Layers<'_>, report: &mut Report) -> Values {
    let mut color = |name, usual: f64| layers.numbers(name, report).unwrap_or([usual; 3]);
    let colors = [color("rgb1", 0.8), color("rgb2", 0.5)];
    let mark_color = color("markrgb", 0.0);
    let mut size = |name| layers.integer(name, report).unwrap_or(0);
    let [width, height] = [size("width"), size("height")];
    Values {
        kind: layers.word("type", &KINDS, report).unwrap_or_default(),
        pattern: layers.word("builtin", &PATTERNS, report).flatten(),
        recipe: Recipe {
            colors,
            mark: layers.word("mark", &MARKS, report).unwrap_or(Mark::None),
            mark_color,
            share: layers.number("random", report).unwrap_or(0.01),
            width,
            height,
        },
        is_srgb: layers.word("colorspace", &COLOR_SPACES, report).flatten(),
        channels: layers.integer("nchannel", report).unwrap_or(3),
        is_mirrored: layers.boolean("hflip", report).unwrap_or(false),
        is_upside_down: layers.boolean("vflip", report).unwrap_or(false),
        grid: grid(layers, report),
    }
}

/// A layer that changes the size of the grid also forgets what is where.
fn grid(layers: &Layers<'_>, report: &mut Report) -> Grid {
    let mut grid = Grid { rows: 1, columns: 1, letters: vec![b'.'] };
    for &element in layers.elements() {
        let layer = Layers::only(element);
        if let Some([rows, columns]) = layer.integers::<2>("gridsize", report) {
            let sizes = [rows, columns].map(|size| usize::try_from(size).unwrap_or(0));
            let count = sizes[0].saturating_mul(sizes[1]);
            if !(1..=12).contains(&count) {
                let text = "'gridsize' needs two numbers above zero with a product up to 12";
                report.error_at(element, "gridsize", text);
            } else if sizes != [grid.rows, grid.columns] {
                let [rows, columns] = sizes;
                grid = Grid { rows, columns, letters: vec![b'.'; count] };
            }
        }
        if let Some(letters) = layer.text("gridlayout") {
            let is_known = |letter: &u8| *letter == b'.' || LETTERS.contains(letter);
            let count = grid.rows * grid.columns;
            if letters.len() == count && letters.bytes().all(|letter| is_known(&letter)) {
                grid.letters = letters.into();
            } else {
                let text = format!(
                    "'gridlayout' needs {count} letters, one of .RLUDFB for each part of 'gridsize'"
                );
                report.error_at(element, "gridlayout", text);
            }
        }
    }
    grid
}

/// Compiles a texture. One with a mistake stays without pixels.
pub(super) fn compile<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) {
    let Item { element, scope } = item;
    let layers = context.layers(*element, scope);
    let errors = context.report.errors();
    let values = read(&layers, context.report);
    let written = name(*element);
    if written.is_empty() && values.kind != TextureKind::Sky {
        context.report.error(*element, "a texture needs a name or a file");
    }
    let index = context.scene.textures.len();
    let name = context.names.add_as(Kind::Texture, written, *element, scope, index, context.report);
    let mut texture = Texture { name, kind: values.kind, ..Texture::default() };
    if context.report.errors() == errors {
        match picture(context, item, &values) {
            Ok(Some((picture, is_srgb))) => {
                (texture.width, texture.height) = (picture.width, picture.height);
                texture.channels = picture.channels;
                texture.is_srgb = is_srgb;
                texture.pixels = picture.pixels.into();
            }
            // A KTX file.
            Ok(None) => texture.channels = 1,
            Err((attribute, problem)) => {
                let text = format!("the texture '{written}' {problem}");
                context.report.error_at(*element, attribute, text);
            }
        }
    }
    context.scene.textures.push(texture);
}

/// The attribute with the mistake, and the end of the sentence "the texture ...".
type Problem = (&'static str, String);

/// The picture and whether it is said to be sRGB. `None` if it is in a format that is not
/// read.
fn picture(
    context: &Context<'_, '_>,
    item: &Item<'_>,
    values: &Values,
) -> Result<Option<(Picture, bool)>, Problem> {
    let used: usize = context.scene.textures.iter().map(|texture| texture.pixels.len()).sum();
    let room = Room { bytes: MOST_BYTES - used, files: context.files };
    let is_flat = values.kind == TextureKind::Flat;
    if let Some(pattern) = values.pattern {
        if values.channels != 3 {
            return Err(("nchannel", "must have 3 channels, because it is a builtin one".into()));
        }
        let picture = values.recipe.picture(pattern, is_flat, room)?;
        return Ok(Some((picture, values.is_srgb.unwrap_or(false))));
    }

    let file = |attribute| item.element.value(attribute).filter(|file| !file.is_empty());
    // MuJoCo keeps them, but nothing here can show them.
    let is_ktx = |attribute| {
        let content_type = item.element.value("content_type").unwrap_or_default();
        match content_type {
            "" => file(attribute).is_some_and(|file| ends_with(file, ".ktx")),
            _ => content_type == "image/ktx",
        }
    };
    if file("file").is_some() {
        if is_flat && is_ktx("file") {
            path(context, item, "file")?;
            return Ok(None);
        }
        let (picture, is_srgb) = read_file(context, item, values, "file", room)?;
        let picture = if is_flat { picture } else { values.cube(&picture, room)? };
        return Ok(Some((picture, is_srgb)));
    }
    if is_flat {
        return Err(("type", "needs 'file' or 'builtin' for the type '2d'".into()));
    }
    let mut cube: Option<(Picture, bool)> = None;
    for (side, attribute) in SIDES.into_iter().enumerate() {
        if file(attribute).is_none() {
            continue;
        }
        let (picture, is_srgb) = read_file(context, item, values, attribute, room)?;
        if picture.width != picture.height {
            return Err((attribute, not_square(&picture)));
        }
        let (cube, _) = match &mut cube {
            Some(cube) => cube,
            None => cube.insert((values.empty_cube(picture.width, room)?, is_srgb)),
        };
        if cube.width != picture.width {
            let (one, other) = (picture.width, cube.width);
            let text = format!("has sides of {one} and of {other} pixels");
            return Err((attribute, text));
        }
        let size = picture.pixels.len();
        cube.pixels[side * size..][..size].copy_from_slice(&picture.pixels);
    }
    cube.map(Some).ok_or_else(|| ("file", "needs a file or 'builtin'".into()))
}

fn ends_with(file: &str, ending: &str) -> bool {
    file.to_ascii_lowercase().ends_with(ending)
}

fn not_square(picture: &Picture) -> String {
    let Picture { width, height, .. } = picture;
    format!("needs square sides, but the picture has {width} by {height} pixels")
}

/// Where the file of an attribute is.
fn path(
    context: &Context<'_, '_>,
    item: &Item<'_>,
    attribute: &'static str,
) -> Result<String, Problem> {
    let Item { element, scope } = item;
    let Source { settings, folder, .. } = &context.sources[scope.source];
    let file = element.value(attribute).unwrap_or_default();
    let path = find(file, *element, folder, &settings.texture_folder, settings, context.files);
    if !context.files.exists(&path) {
        return Err((attribute, format!("cannot be read: {}", why_missing(context.files, &path))));
    }
    Ok(path)
}

/// Reads the picture that an attribute names, and turns it as the element says.
fn read_file(
    context: &Context<'_, '_>,
    item: &Item<'_>,
    values: &Values,
    attribute: &'static str,
    room: Room<'_>,
) -> Result<(Picture, bool), Problem> {
    let path = path(context, item, attribute)?;
    let is_png = match item.element.value("content_type").unwrap_or_default() {
        "" => ends_with(&path, ".png"),
        content_type => content_type == "image/png",
    };
    if !is_png {
        return Err((attribute, "must be a PNG file".into()));
    }
    let channels = usize::try_from(values.channels).unwrap_or(0);
    if ![1, 3, 4].contains(&channels) {
        return Err(("nchannel", "must have 1, 3 or 4 channels".into()));
    }
    if channels != 3 && values.kind != TextureKind::Flat {
        return Err(("nchannel", "must have 3 channels, because it is around a shape".into()));
    }
    let content = context.files.read(&path);
    let content =
        content.map_err(|error| (attribute, format!("cannot be read from '{path}': {error}")))?;
    let read = read_png(&content, channels, room);
    let (mut picture, is_srgb) = read
        .map_err(|problem| (attribute, format!("cannot be used: the file '{path}' {problem}")))?;
    picture.flip(values.is_mirrored, values.is_upside_down);
    Ok((picture, values.is_srgb.unwrap_or(is_srgb)))
}

impl Values {
    /// Cuts the sides of a cube out of one picture. One without parts is the same on all
    /// sides, and stays as it is.
    fn cube(&self, picture: &Picture, room: Room<'_>) -> Result<Picture, Problem> {
        let Grid { rows, columns, letters } = &self.grid;
        let size = picture.width / columns;
        let is_exact = picture.width == size * columns && picture.height == size * rows;
        if !is_exact && rows * columns == 1 {
            return Err(("file", not_square(picture)));
        }
        if !is_exact {
            let Picture { width, height, .. } = picture;
            let text = format!(
                "needs {rows} by {columns} equal squares, as 'gridsize' says, but the picture has \
                 {height} rows and {width} columns"
            );
            return Err(("file", text));
        }
        if rows * columns == 1 {
            return Ok(picture.clone());
        }
        // The parts of the picture can be up to 12, so there is room for 6.
        let mut cube = self.empty_cube(size, room)?;
        let row_bytes = size * 3;
        for (part, letter) in letters.iter().enumerate() {
            let Some(side) = LETTERS.iter().position(|other| other == letter) else { continue };
            for row in 0..size {
                let from =
                    ((part / columns * size + row) * picture.width + part % columns * size) * 3;
                let to = (side * size + row) * row_bytes;
                cube.pixels[to..to + row_bytes]
                    .copy_from_slice(&picture.pixels[from..from + row_bytes]);
            }
        }
        Ok(cube)
    }

    /// Six sides in the first colour, which those without a picture keep.
    fn empty_cube(&self, size: usize, room: Room<'_>) -> Result<Picture, Problem> {
        let [first, _] = self.recipe.colors;
        Picture::filled(size, size.saturating_mul(6), first, room)
            .map_err(|problem| ("file", problem))
    }
}
