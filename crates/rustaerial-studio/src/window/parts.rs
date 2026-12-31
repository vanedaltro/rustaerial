//! The tree of bodies, joints, rotors, sensors and so on.

use gpui::prelude::*;
use gpui::{Context, Focusable as _, ScrollStrategy, Window, div, px};
use gpui_component::list::ListItem;
use gpui_component::tree::{TreeItem, tree};
use gpui_component::{ActiveTheme as _, IconName, StyledExt as _};
use rustaerial_session::{Part, PartKind};

use super::Studio;
use super::help::{LeaveTree, LeaveTreeBack};
use crate::document::kind_name;

/// So many parts are shown at once. In larger models, only the first bodies are open.
const FEW: usize = 200;

fn branch(parts: &[Part], children: &[Vec<usize>], part: usize) -> TreeItem {
    let below = children[part].iter().map(|child| branch(parts, children, *child));
    TreeItem::new(part.to_string(), parts[part].name.clone())
        .children(below)
        .expanded(part == 0 || parts.len() <= FEW)
}

impl Studio {
    /// Makes the tree of a new model.
    pub(super) fn plant_tree(&mut self, cx: &mut Context<Self>) {
        let parts = self.document.as_ref().map_or(&[][..], crate::Document::parts);
        let mut children = vec![Vec::new(); parts.len()];
        for (number, part) in parts.iter().enumerate() {
            if let Some(parent) = part.parent {
                children[parent].push(number);
            }
        }
        // What belongs to a body itself comes before the bodies that hang on it.
        for list in &mut children {
            list.sort_by_key(|part| parts[*part].kind == PartKind::Body);
        }
        let items = if parts.is_empty() { vec![] } else { vec![branch(parts, &children, 0)] };
        self.tree.update(cx, |tree, cx| tree.set_items(items, cx));
        self.planted = None;
    }

    /// The tree has another choice, so the view gets it too.
    pub(super) fn tree_changed(&mut self, cx: &mut Context<Self>) {
        let part = self.tree.read(cx).selected_item().and_then(|item| item.id.parse().ok());
        if part != self.planted {
            self.planted = part;
            if let Some(document) = &mut self.document {
                document.choose(part);
            }
            cx.notify();
        }
    }

    /// Chooses a part, or none.
    pub fn choose(&mut self, part: Option<usize>, cx: &mut Context<Self>) {
        if let Some(importing) = &mut self.importing {
            importing.choose_part(part);
        } else if let Some(document) = &mut self.document {
            document.choose(part);
        }
        cx.notify();
    }

    /// The view has another choice, so the tree gets it too.
    pub(super) fn show_choice(&mut self, cx: &mut Context<Self>) {
        let part = self.document.as_ref().and_then(crate::Document::chosen);
        if part == self.planted {
            return;
        }
        self.planted = part;
        self.tree.update(cx, |tree, cx| match part {
            Some(part) => {
                let id = part.to_string().into();
                tree.reveal_item(&id, ScrollStrategy::Center, cx);
                let index = tree.index_of(&id);
                tree.set_selected_index(index, cx);
            }
            None => tree.set_selected_index(None, cx),
        });
    }

    /// The tree of gpui-component gets the keys only by a click. A place around it, which the
    /// tab key does reach, passes them on.
    pub(super) fn parts(
        &self,
        window: &Window,
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        let is_focused = self.tree.read(cx).focus_handle(cx).is_focused(window);
        let border = if is_focused { cx.theme().ring } else { cx.theme().background };
        let muted = cx.theme().muted_foreground;
        let parts = self.document.as_ref().map_or(&[][..], crate::Document::parts);
        let kinds: Vec<&'static str> = parts.iter().map(|part| kind_name(part.kind)).collect();
        let title = self.document.as_ref().map(|document| document.title.clone());
        let rows = tree(&self.tree, move |index, entry, is_chosen, _, _| {
            let item = entry.item();
            let kind = item.id.parse().ok().and_then(|part: usize| kinds.get(part).copied());
            let arrow = match (entry.is_folder(), entry.is_expanded()) {
                (false, _) => None,
                (true, false) => Some(IconName::ChevronRight),
                (true, true) => Some(IconName::ChevronDown),
            };
            #[allow(clippy::cast_precision_loss, reason = "it is never that deep")]
            let depth = px(12.0 * entry.depth() as f32);
            ListItem::new(index).selected(is_chosen).py_0p5().text_sm().pl(depth + px(8.0)).child(
                div()
                    .h_flex()
                    .gap_1()
                    .child(div().w(px(16.0)).children(arrow))
                    .child(div().flex_1().truncate().child(item.label.clone()))
                    .child(div().text_xs().text_color(muted).child(kind.unwrap_or_default())),
            )
        });
        div()
            .size_full()
            .v_flex()
            .child(div().px_3().py_2().font_semibold().truncate().children(title))
            .child(
                div()
                    .key_context("Parts")
                    .track_focus(&self.tree_focus)
                    .on_action(cx.listener(|this, _: &LeaveTree, window, cx| {
                        this.tree_focus.focus(window, cx);
                        window.focus_next(cx);
                    }))
                    .on_action(cx.listener(|this, _: &LeaveTreeBack, window, cx| {
                        this.tree_focus.focus(window, cx);
                        window.focus_prev(cx);
                    }))
                    .flex_1()
                    .min_h_0()
                    .px_1()
                    .border_1()
                    .border_color(border)
                    .child(rows),
            )
    }
}
