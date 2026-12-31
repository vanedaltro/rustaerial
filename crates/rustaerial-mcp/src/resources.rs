//! What an assistant can read before it begins: the schema of the `<aerial>` block and short
//! guides.
//!
//! All of it is part of the program, so it is about this version. The schema comes from the
//! table that the reader of models itself follows. Tests try everything that the guides claim.

use std::borrow::Cow;

use rmcp::model::{ReadResourceResult, Resource, ResourceContents};

/// The most bytes of one of them. The schema alone needs more than an answer of a tool may
/// have, and clients read these only if somebody chooses to.
pub const RESOURCE_BYTES: usize = 64 * 1024;

const SCHEMA: &str = "rustaerial://format/aerial.xsd";
const MARKDOWN: &str = "text/markdown";

struct Guide {
    uri: &'static str,
    title: &'static str,
    about: &'static str,
    text: &'static str,
}

/// In the order in which somebody needs them.
const GUIDES: [Guide; 4] = [
    Guide {
        uri: "rustaerial://guides/first-model",
        title: "The first model",
        about: "A complete drone, and the calls that check it and let it hover.",
        text: include_str!("../guides/first-model.md"),
    },
    Guide {
        uri: "rustaerial://guides/units-and-axes",
        title: "Units and axes",
        about: "What numbers mean in model files and in tools, and which way axes point.",
        text: include_str!("../guides/units-and-axes.md"),
    },
    Guide {
        uri: "rustaerial://guides/common-mistakes",
        title: "Common mistakes",
        about: "Messages of check_model and what to do, and mistakes that have no message.",
        text: include_str!("../guides/common-mistakes.md"),
    },
    Guide {
        uri: "rustaerial://guides/reading-results",
        title: "Reading results",
        about: "What the answers of run and read_result mean.",
        text: include_str!("../guides/reading-results.md"),
    },
];

/// What there is.
pub(crate) fn all() -> Vec<Resource> {
    let mut all: Vec<_> = GUIDES
        .iter()
        .map(|guide| {
            resource(guide.uri, guide.title, guide.about, guide.text).with_mime_type(MARKDOWN)
        })
        .collect();
    let about = "All elements and attributes of the <aerial> block, with their units, as an XML \
                 schema.";
    let schema = rustaerial_format::aerial_schema();
    all.push(
        resource(SCHEMA, "The schema of <aerial>", about, &schema)
            .with_mime_type("application/xml"),
    );
    all
}

fn resource(uri: &str, title: &str, about: &str, text: &str) -> Resource {
    let name = uri.rsplit('/').next().unwrap_or(uri);
    Resource::new(uri, name).with_title(title).with_description(about).with_size(text.len() as u64)
}

/// The content of one, if there is one with this address.
pub(crate) fn read(uri: &str) -> Option<ReadResourceResult> {
    let (text, kind): (Cow<'static, str>, _) = if uri == SCHEMA {
        (rustaerial_format::aerial_schema().into(), "application/xml")
    } else {
        (GUIDES.iter().find(|guide| guide.uri == uri)?.text.into(), MARKDOWN)
    };
    let contents = ResourceContents::text(text, uri).with_mime_type(kind);
    Some(ReadResourceResult::new(vec![contents]))
}
