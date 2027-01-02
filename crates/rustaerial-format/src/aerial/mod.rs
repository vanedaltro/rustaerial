//! The aerial block: what MuJoCo has no words for.
//!
//! It is a plain `<aerial>` element, or text named `rustaerial` in `<custom>`,
//! which MuJoCo accepts. The text holds the block or names a file with it. The
//! first stage of loading reads all three into the same elements, see
//! [`Element::block`], so nothing here depends on the form.

mod aerodynamics;
mod air;
mod check;
mod controllers;
mod curves;
mod parts;
mod read;
mod schema;
mod sensors;
mod table;
mod tables;
mod units;

pub use schema::aerial_schema;

use crate::compile::{Context, Source};
use crate::document::{Element, Node};
use crate::report::{Message, Report};
use crate::xml::is_block_text;

/// How many mistakes a block may have before its names are not looked up.
const MAX_ERRORS: usize = 1000;

/// Reads the blocks of all model files. Every name in the MuJoCo part must be
/// known already.
pub(crate) fn compile(context: &mut Context<'_, '_>) {
    let mut blocks = Vec::new();
    for (number, source) in context.sources.iter().enumerate() {
        let block = find(source, context.report);
        blocks.extend(block.map(|block| (number, block)));
    }
    blocks.retain(|(_, block)| check::has_known_version(*block, context.report));
    let errors = context.report.errors();
    for (_, block) in &blocks {
        check::check(*block, context.report);
    }
    // Defaults full of mistakes would be looked through for every rotor. With so
    // many, the file is damaged, and more messages are of no use.
    if context.report.errors() - errors <= MAX_ERRORS {
        read::read(context, &blocks);
    }
}

/// The aerial block of a model file. More than one is a mistake.
fn find<'a>(source: &Source<'a>, report: &mut Report) -> Option<Element<'a>> {
    let mut found: Option<Element<'a>> = None;
    let plain = source.document.root().children_named("aerial").map(|block| (block, Some(block)));
    let texts = source.section("custom").filter(|text| is_block_text(*text));
    let texts: Vec<_> = texts.map(|text| (text, block_of(text, report))).collect();
    for (holder, block) in plain.chain(texts) {
        if let Some(first) = found {
            let place = first.place();
            report.error(
                holder,
                format!("a model has only one aerial block, and has one at {place}"),
            );
        } else {
            found = block;
        }
    }
    found
}

/// The block in a custom text. Refuses what MuJoCo refuses.
fn block_of<'a>(text: Element<'a>, report: &mut Report) -> Option<Element<'a>> {
    let mut cdata = 0;
    for node in text.nodes() {
        match node {
            Node::Text { is_cdata: true, .. } => cdata += 1,
            Node::Text { place, .. } => {
                let problem = "MuJoCo and rustaerial read only the text in <![CDATA[...]]>";
                let message = Message::error(place.clone(), problem).about(text.name());
                report.add(message.as_warning());
            }
            Node::Element(_) | Node::Comment(_) => {}
        }
    }
    if cdata > 1 {
        report.error(text, "a text can have only one <![CDATA[...]]>");
    }
    if cdata > 0 && text.attribute("data").is_some() {
        report.error_at(text, "data", "a text has either 'data' or <![CDATA[...]]>, not both");
    }
    let Some(block) = text.block() else {
        let problem = "this text must hold the aerial block, in <![CDATA[...]]> or in 'data'";
        report.error(text, problem);
        return None;
    };
    if block.name() == "aerial" {
        return Some(block);
    }
    let suggestion = report.suggest(block.name(), ["aerial"]);
    let message = Message::error(block.place().clone(), "an aerial block begins with <aerial>");
    report.add(message.about(block.name()).suggesting(suggestion));
    None
}
