//! `hfield`: terrain. The rules are those of `mjCHField` in `user_objects.cc` of MuJoCo
//! 4.2.0, see THIRD-PARTY.md.

use rustaerial_model::HeightFieldSpec;
use rustaerial_model::scene::HeightField;

use super::{Assets, find, name};
use crate::compile::bodies::Item;
use crate::compile::{Context, Source};
use crate::memory::{self, reserve};
use crate::names::Kind;
use crate::value::Layers;

/// The most heights of all height fields together. Without `elevation`, a few letters
/// can ask for any number.
const MOST_HEIGHTS: usize = 1 << 25;

/// Differences below this do not count. MuJoCo's `mjEPS`.
const LEAST_RANGE: f32 = 1e-14;

/// The heights as they are written, from the smallest y to the largest.
struct Grid {
    rows: usize,
    columns: usize,
    heights: Vec<f32>,
}

pub(super) fn compile(context: &mut Context<'_, '_>, item: &Item<'_>, assets: &mut Assets) {
    let Item { element, scope } = item;
    let layers = Layers::only(*element);
    let written = name(*element);
    if written.is_empty() {
        context.report.error(*element, "a height field needs a name or a file");
    }
    let index = context.scene.height_fields.len();
    let name =
        context.names.add_as(Kind::HeightField, written, *element, scope, index, context.report);
    layers.require(&["size"], context.report);
    let size: Option<[f64; 4]> = layers.numbers("size", context.report);
    let is_usable = |size: [f64; 4]| size.iter().all(|&size| size > 0.0 && size.is_finite());
    let has_wrong_size = size.is_some_and(|size| !is_usable(size));
    if has_wrong_size {
        let text = "'size' needs four finite numbers above zero";
        context.report.error_at(*element, "size", text);
    }
    let [x, y, highest, depth] = size.unwrap_or([1.0; 4]);
    let grid = grid(context, item).unwrap_or_else(|problem| {
        context.report.error(*element, format!("the height field '{written}' {problem}"));
        None
    });
    // Without heights, the shapes that use it are left out, so that the mistake is said once.
    let grid = grid.filter(|_| !has_wrong_size).unwrap_or(Grid {
        rows: 0,
        columns: 0,
        heights: Vec::new(),
    });
    let Grid { rows, columns, mut heights } = grid;
    // MuJoCo keeps them from 0 to 1, with 32 bits.
    let lowest = heights.iter().copied().fold(f32::INFINITY, f32::min);
    let range = heights.iter().copied().fold(f32::NEG_INFINITY, f32::max) - lowest;
    if range == f32::INFINITY {
        let place = if element.value("elevation").is_some() { "elevation" } else { "file" };
        let text = format!("the heights of '{written}' differ by more than 32 bits can hold");
        context.report.error_at(*element, place, text);
        heights.clear();
    }
    let range = if range > LEAST_RANGE { range } else { 1.0 };
    let heights =
        heights.into_iter().map(|own| f64::from((own - lowest) / range) * highest).collect();
    let grid = HeightFieldSpec { rows, columns, half_lengths: [x, y], depth, heights };
    context.scene.height_fields.push(HeightField { name, grid });
    assets.highest.push(highest);
}

/// The error completes the sentence "the height field ...". Nothing is returned if there
/// was another message.
fn grid(context: &mut Context<'_, '_>, item: &Item<'_>) -> Result<Option<Grid>, String> {
    let element = item.element;
    let layers = Layers::only(element);
    let errors = context.report.errors();
    let mut count = |name| layers.integer(name, context.report).unwrap_or(0);
    let (rows, columns) = (count("nrow"), count("ncol"));
    let elevation = layers.list("elevation", context.report).unwrap_or_default();
    if context.report.errors() > errors {
        return Ok(None);
    }
    let files = context.files;
    let used: usize = context.scene.height_fields.iter().map(|f| f.grid.heights.len()).sum();
    let size = |rows: i32, columns: i32| {
        let [rows, columns] = [rows, columns].map(|count| usize::try_from(count).unwrap_or(0));
        if rows < 2 || columns < 2 {
            return Err("needs at least two rows and two columns".to_owned());
        }
        let is_possible = |count: &usize| used.saturating_add(*count) <= MOST_HEIGHTS;
        let all = rows.checked_mul(columns).filter(is_possible);
        let all = all.ok_or_else(|| {
            format!("makes all height fields together have more than {MOST_HEIGHTS} heights")
        })?;
        reserve(files, all, memory::NUMBER)
            .map_err(|problem| format!("cannot be made: {problem}"))?;
        Ok((rows, columns, all))
    };

    if let Some(file) = element.value("file").filter(|file| !file.is_empty()) {
        if rows != 0 || columns != 0 || !elevation.is_empty() {
            return Err("has a file, so 'nrow', 'ncol' and 'elevation' cannot be given too".into());
        }
        let content_type = element.value("content_type").unwrap_or_default();
        let is_png = if content_type.is_empty() {
            file.to_ascii_lowercase().ends_with(".png")
        } else {
            content_type == "image/png"
        };
        if !is_png && !matches!(content_type, "" | "image/vnd.mujoco.hfield") {
            return Err(format!("has the unknown type '{content_type}'"));
        }
        let Source { settings, folder, .. } = &context.sources[item.scope.source];
        let path = find(file, element, folder, &settings.mesh_folder, settings, context.files);
        let content = context.files.read(&path);
        let content = content.map_err(|error| format!("cannot be read from '{path}': {error}"))?;
        if is_png {
            let text = "height fields from pictures are not supported, so this one has no effect; \
                        MuJoCo's own binary format and 'elevation' are";
            context.report.warn_at(element, "file", text);
            return Ok(None);
        }
        let problem = |problem| format!("cannot be used: the file '{path}' {problem}");
        let ([rows, columns], heights) = binary(&content).ok_or_else(|| {
            problem(
                "must have two numbers of 32 bits, the rows and columns, and then as many heights",
            )
        })?;
        let (rows, columns, _) = size(rows, columns)?;
        if !heights.iter().all(|height| height.is_finite()) {
            return Err(problem("has a height that is not finite"));
        }
        return Ok(Some(Grid { rows, columns, heights }));
    }

    let (rows, columns, all) = size(rows, columns)?;
    if elevation.is_empty() {
        return Ok(Some(Grid { rows, columns, heights: vec![0.0; all] }));
    }
    if elevation.len() != all {
        let given = elevation.len();
        return Err(format!("needs {all} numbers in 'elevation', not {given}"));
    }
    #[allow(clippy::cast_possible_truncation, reason = "MuJoCo keeps 32 bits too")]
    let heights: Vec<f32> = elevation.into_iter().map(|height| height as f32).collect();
    if !heights.iter().all(|height| height.is_finite()) {
        return Err("needs finite numbers in 'elevation'".into());
    }
    // In the text the first row is that at the largest y, as on a map.
    let heights = heights.chunks(columns).rev().flatten().copied().collect();
    Ok(Some(Grid { rows, columns, heights }))
}

/// The rows, columns and heights of a file, if it has the right length.
fn binary(content: &[u8]) -> Option<([i32; 2], Vec<f32>)> {
    let (words, rest) = content.as_chunks::<4>();
    let [rows, columns, heights @ ..] = words else { return None };
    let counts = [*rows, *columns].map(i32::from_le_bytes);
    let [rows, columns] = counts.map(|count| usize::try_from(count).ok());
    if !rest.is_empty() || rows?.checked_mul(columns?) != Some(heights.len()) {
        return None;
    }
    Some((counts, heights.iter().map(|bytes| f32::from_le_bytes(*bytes)).collect()))
}
