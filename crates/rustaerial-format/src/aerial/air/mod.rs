//! Reads `<atmosphere>` and `<wind>`. Each part of the air has a file here with its attributes
//! and its reader.

mod atmosphere;
mod downburst;
mod field;
mod grid;
mod gust;
mod turbulence;
mod wind;

use rustaerial_model::air::AirPart;

pub(super) use atmosphere::ATMOSPHERE;
pub(super) use wind::WIND;

use super::read::{Item, Reader};
use super::table::Entry;
use crate::document::Element;

impl<'a> Reader<'_, 'a, '_> {
    /// The air of the whole model, which only the main file describes.
    pub(super) fn air(&mut self, block: Element<'a>) {
        for element in block.children() {
            if ![ATMOSPHERE.name, WIND.name].contains(&element.name()) {
                continue;
            }
            if self.source != 0 {
                let text = "the main file says what the air is like, so this has no effect";
                self.context.report.warn(element, text);
            } else if element.name() == ATMOSPHERE.name {
                let spec = self.part(element, &ATMOSPHERE, AirPart::Atmosphere, atmosphere::read);
                self.context.builder.air.atmosphere = spec;
            } else {
                self.part(element, &WIND, AirPart::Wind, wind::read);
                self.parts_of_wind(element);
            }
        }
    }

    fn parts_of_wind(&mut self, wind: Element<'a>) {
        for element in wind.children() {
            let Some(entry) = WIND.children.iter().find(|entry| entry.name == element.name())
            else {
                continue;
            };
            let air = &self.context.builder.air;
            let counts = [air.gusts.len(), air.downbursts.len(), air.fields.len()];
            match element.name() {
                "turbulence" => {
                    let spec = self.part(element, entry, AirPart::Turbulence, turbulence::read);
                    self.context.builder.air.turbulence = spec;
                }
                "gust" => {
                    let spec = self.part(element, entry, AirPart::Gust(counts[0]), gust::read);
                    self.context.builder.air.gusts.extend(spec);
                }
                "downburst" => {
                    let part = AirPart::Downburst(counts[1]);
                    let spec = self.part(element, entry, part, downburst::read);
                    self.context.builder.air.downbursts.extend(spec);
                }
                // The profile has read them.
                "layer" => {}
                _ => {
                    let spec = self.part(element, entry, AirPart::Field(counts[2]), field::read);
                    self.context.builder.air.fields.extend(spec);
                }
            }
        }
    }

    /// Reads one element and notes where it is, for what the builder finds wrong. `None` if the
    /// model is too large already.
    fn part<S>(
        &mut self,
        element: Element<'a>,
        entry: &'static Entry,
        part: AirPart,
        read: fn(&mut Self, Element<'a>, &Item<'a>) -> S,
    ) -> Option<S> {
        if !self.context.count(element) {
            return None;
        }
        let errors = self.context.report.errors();
        let item = Item::new(entry, vec![element]);
        let spec = read(self, element, &item);
        let origin = self.origin(element, errors, &item);
        self.context.origins.air.insert(part, origin);
        Some(spec)
    }
}
