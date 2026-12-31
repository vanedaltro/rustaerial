//! The 3D view.

use std::sync::Arc;

use gpui::prelude::*;
use gpui::{
    Bounds, Context, Corners, KeyDownEvent, KeyUpEvent, MouseButton, MouseDownEvent,
    MouseMoveEvent, MouseUpEvent, PinchEvent, Pixels, Point, RenderImage, ScrollDelta, ScrollEvent,
    Window, canvas, div, px, relative,
};
use gpui_component::{ActiveTheme as _, StyledExt as _};
use image::{Frame, RgbaImage};
use rustaerial_render::Camera;
use rustaerial_session::Moment;

use super::Studio;
use super::help::key;
use crate::{FlightKey, Gamepads, Level, Mark, PIXELS, Picture, Sticks};

/// The picture that is shown.
pub(super) struct Seen {
    image: Arc<RenderImage>,
    size: [u32; 2],
    moment: Option<Arc<Moment>>,
    camera: Camera,
}

/// What the pointer does while a button is held.
#[derive(Clone, Copy, Debug)]
pub(super) enum Drag {
    /// Turns or moves the camera. `is_click` until it really moved.
    Camera { is_pan: bool, start: Point<Pixels>, last: Point<Pixels>, is_click: bool },
    /// Moves on the time bar.
    Time,
    /// Moves in a plot.
    Plot,
}

/// A hand that clicks is never quite still.
const STILL: f32 = 4.0;
/// How far an arrow key turns or moves the camera, as a drag over the height of the view.
const KEY_DRAG: f64 = 0.04;

impl Studio {
    /// Takes over a new picture, if there is one.
    pub(super) fn take_picture(&mut self, window: &mut Window) {
        let picture = match &self.importing {
            Some(importing) => importing.take_picture(),
            None => self.document.as_ref().and_then(crate::Document::take_picture),
        };
        match picture {
            Some(Ok(Picture { image, moment, camera })) => {
                self.no_picture = None;
                let size = [image.width(), image.height()];
                let Some(pixels) = RgbaImage::from_raw(size[0], size[1], image.into_pixels())
                else {
                    return;
                };
                let image = Arc::new(RenderImage::new(vec![Frame::new(pixels)]));
                self.close_picture(window);
                self.seen = Some(Seen { image, size, moment, camera });
            }
            Some(Err(problem)) => self.no_picture = Some(problem),
            None => {}
        }
    }

    /// GPUI keeps the pixels of every image until it is told otherwise.
    pub(super) fn close_picture(&mut self, window: &mut Window) {
        if let Some(old) = self.seen.take() {
            let _ = window.drop_image(old.image);
        }
    }

    /// The simulated time in the picture, in seconds, once there is one.
    #[must_use]
    pub fn time(&self) -> Option<f64> {
        self.seen.as_ref()?.moment.as_ref().map(|moment| moment.time())
    }

    pub(super) fn view_with_time(
        &self,
        window: &Window,
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        div()
            .size_full()
            .v_flex()
            .child(div().flex_1().min_h_0().child(self.view(window, cx)))
            .child(self.time_bar(window, cx))
    }

    pub(super) fn view(&self, window: &Window, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let image = self.seen.as_ref().map(|seen| Arc::clone(&seen.image));
        let this = cx.entity().downgrade();
        let picture = canvas(
            move |bounds, window, cx| {
                let scale = window.scale_factor();
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "a size"
                )]
                let pixels = |length: Pixels| (f32::from(length) * scale).round() as u32;
                let size = [pixels(bounds.size.width), pixels(bounds.size.height)];
                let _ = this.update(cx, |this, _| {
                    this.place = bounds;
                    match (&this.importing, &this.document) {
                        (Some(importing), _) => importing.set_size(size),
                        (None, Some(document)) => {
                            document.set_size(size);
                            document.set_order(PIXELS);
                        }
                        _ => {}
                    }
                });
            },
            move |bounds, (), window, _| {
                if let Some(image) = image {
                    // While the window changes its size, the last picture is stretched.
                    let _ = window.paint_image(bounds, bounds, Corners::default(), image, 0, false);
                }
            },
        );
        let ring = cx.theme().ring;
        let is_focused = self.view_focus.is_focused(window);
        let down = |is_pan: bool| {
            cx.listener(move |this, event: &MouseDownEvent, window, cx| {
                this.view_focus.focus(window, cx);
                let is_pan = is_pan || event.modifiers.shift;
                let start = event.position;
                this.drag = Some(Drag::Camera { is_pan, start, last: start, is_click: !is_pan });
            })
        };
        div()
            .id("view")
            .key_context("View")
            .track_focus(&self.view_focus)
            .relative()
            .size_full()
            .overflow_hidden()
            .on_mouse_down(MouseButton::Left, down(false))
            .on_mouse_down(MouseButton::Right, down(true))
            .on_mouse_down(MouseButton::Middle, down(true))
            .on_scroll(cx.listener(|this, event: &ScrollEvent, _, cx| {
                let lines = match event.delta {
                    ScrollDelta::Pixels(delta) => f32::from(delta.y) / 40.0,
                    ScrollDelta::Lines(delta) => delta.y,
                };
                this.zoom(0.9_f64.powf(f64::from(lines)), cx);
            }))
            .on_pinch(cx.listener(|this, event: &PinchEvent, _, cx| {
                this.zoom((-f64::from(event.delta)).exp(), cx);
            }))
            .on_key_down(cx.listener(Self::key_down))
            .on_key_up(cx.listener(|this, event: &KeyUpEvent, _, _| {
                if let Some(key) = FlightKey::from_name(&event.keystroke.key) {
                    this.hands.release(key);
                }
            }))
            .child(picture.size_full())
            .child(self.status(cx))
            .children(self.flight(cx))
            // Around the picture, because a border would make that smaller.
            .when(is_focused, |view| {
                view.child(div().absolute().size_full().border_1().border_color(ring))
            })
    }

    /// A line about what is shown, at the bottom left.
    fn status(&self, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let theme = cx.theme();
        let mut words = Vec::new();
        if let Some(importing) = &self.importing {
            if let Some(part) = importing.chosen_part().and_then(|own| importing.parts().get(own)) {
                words.push(format!("Chosen: {}", part.name));
            }
            if importing.is_open() {
                words.push("Orange: found".into());
                words.push("Green: in the model".into());
                words.push("Yellow: centre of mass".into());
            }
        }
        if let Some(document) = self.active() {
            if let Some(name) = document.recording_name() {
                words.push(format!("Recording {name}"));
            }
            if self.seen.is_none() && self.no_picture.is_none() {
                words.push("Drawing the first picture".into());
            }
            if document.recording_name().is_none() && !document.timeline().is_live() {
                words.push("An earlier moment".into());
            }
            if document.is_late() {
                words.push("Slower than wanted".into());
            }
            if document.is_recording() {
                words.push("Writing a recording".into());
            }
            if let Some(part) = document.chosen().and_then(|part| document.parts().get(part)) {
                words.push(format!("Chosen: {}", part.name));
            }
            if let Some(body) = document.orbit().follows.and_then(|body| document.parts().get(body))
            {
                words.push(format!("Following {}", body.name));
            }
            words.extend(document.legend());
        }
        let is_replay = self.active().is_some_and(|open| open.recording_name().is_some());
        div()
            .absolute()
            .left(px(10.0))
            .bottom(px(10.0))
            .h_flex()
            .gap_2()
            .when(!words.is_empty(), |line| {
                line.child(
                    div()
                        .px_2()
                        .py_0p5()
                        .rounded(theme.radius)
                        .bg(theme.popover)
                        .text_color(theme.popover_foreground)
                        .text_xs()
                        .child(words.join("  \u{b7}  ")),
                )
            })
            .when(is_replay, |line| {
                line.child(
                    gpui_component::button::Button::new("close-recording")
                        .label("Back to the run")
                        .on_click(cx.listener(|this, _, _, cx| {
                            if let Some(document) = &mut this.document {
                                document.close_recording();
                            }
                            cx.notify();
                        })),
                )
            })
    }

    /// While somebody flies: the keys, and what the sticks say.
    fn flight(&self, cx: &mut Context<Self>) -> Option<impl IntoElement + use<>> {
        let level = self.active()?.level()?;
        let theme = cx.theme();
        let pad = self.gamepads.as_ref().and_then(Gamepads::pad);
        let keys = |names: [&'static str; 4], what: &'static str| {
            let keys = names.into_iter().filter_map(key);
            div().h_flex().gap_1().children(keys).child(div().ml_1().child(what))
        };
        let Sticks { right, forward, turn, climb } = self.sticks;
        let stick = |x: f64, y: f64| {
            #[allow(clippy::cast_possible_truncation, reason = "a place on the screen")]
            let place = |value: f64| relative((0.5 + 0.42 * value) as f32);
            div()
                .relative()
                .size(px(44.0))
                .rounded_full()
                .border_1()
                .border_color(theme.border)
                .bg(theme.muted)
                .child(
                    div()
                        .absolute()
                        .left(place(x))
                        .top(place(-y))
                        .ml(px(-5.0))
                        .mt(px(-5.0))
                        .size(px(10.0))
                        .rounded_full()
                        .bg(theme.primary),
                )
        };
        let hands = match &pad {
            Some(pad) => pad.name.clone(),
            None => "No gamepad".into(),
        };
        let line = format!("{}: {}", level.title(), Level::description(level));
        Some(
            div()
                .absolute()
                .right(px(10.0))
                .bottom(px(10.0))
                .p_3()
                .v_flex()
                .gap_2()
                .max_w(px(420.0))
                .rounded(theme.radius)
                .bg(theme.popover)
                .text_color(theme.popover_foreground)
                .text_xs()
                .child(line)
                .child(
                    div()
                        .h_flex()
                        .gap_3()
                        .child(stick(turn, climb))
                        .child(stick(right, forward))
                        .child(
                            div()
                                .v_flex()
                                .gap_1()
                                .child(keys(["w", "s", "a", "d"], "climb, turn"))
                                .child(keys(["up", "down", "left", "right"], "go")),
                        ),
                )
                .child(
                    div()
                        .h_flex()
                        .gap_1()
                        .children(key("g"))
                        .child("next level")
                        .child(div().ml_3().text_color(theme.muted_foreground).child(hands)),
                ),
        )
    }

    pub(super) fn zoom(&mut self, factor: f64, cx: &mut Context<Self>) {
        if let Some(orbit) = self.orbit_mut() {
            orbit.zoom(factor);
            cx.notify();
        }
    }

    /// Flies while somebody does, and otherwise moves the camera.
    fn key_down(&mut self, event: &KeyDownEvent, _: &mut Window, cx: &mut Context<Self>) {
        let modifiers = event.keystroke.modifiers;
        if modifiers.control || modifiers.platform || modifiers.alt {
            return;
        }
        let number = event.keystroke.key.parse::<usize>().ok().and_then(|key| key.checked_sub(1));
        if let Some(mark) = number.and_then(|number| Mark::ALL.get(number)) {
            // While it is held, it would flicker.
            if !event.is_held {
                self.show_or_hide(*mark, cx);
            }
            cx.stop_propagation();
            return;
        }
        let Some(key) = FlightKey::from_name(&event.keystroke.key) else { return };
        if self.active().is_some_and(|document| document.level().is_some()) {
            self.hands.press(key);
        } else {
            let Some(orbit) = self.orbit_mut() else { return };
            let [right, down] = match key {
                FlightKey::Left => [-KEY_DRAG, 0.0],
                FlightKey::Right => [KEY_DRAG, 0.0],
                FlightKey::Forward => [0.0, -KEY_DRAG],
                FlightKey::Back => [0.0, KEY_DRAG],
                _ => return,
            };
            // The camera goes where the arrow points, so the things go the other way.
            if modifiers.shift {
                orbit.pan(-right, -down);
            } else {
                orbit.turn(-right, -down);
            }
            cx.notify();
        }
        cx.stop_propagation();
    }

    /// The pointer moved.
    pub(super) fn dragged(&mut self, event: &MouseMoveEvent, cx: &mut Context<Self>) {
        if self.drag.is_some() && event.pressed_button.is_none() {
            // It was let go outside of the window.
            self.drag = None;
        }
        match &mut self.drag {
            Some(Drag::Camera { is_pan, start, last, is_click }) => {
                let way = event.position - *start;
                if *is_click && f32::from(way.x).hypot(f32::from(way.y)) < STILL {
                    return;
                }
                *is_click = false;
                let way = event.position - *last;
                *last = event.position;
                let is_pan = *is_pan;
                let height = f32::from(self.place.size.height).max(1.0);
                let [right, down] = [way.x, way.y].map(|way| f64::from(f32::from(way) / height));
                if let Some(orbit) = self.orbit_mut() {
                    if is_pan { orbit.pan(right, down) } else { orbit.turn(right, down) }
                }
                cx.notify();
            }
            Some(Drag::Time) => self.look_at_place(event.position.x, cx),
            Some(Drag::Plot) => self.look_at_pointed(event.position.x, cx),
            None => {}
        }
    }

    /// A button of the mouse goes up.
    pub(super) fn let_go(&mut self, event: &MouseUpEvent, _: &mut Window, cx: &mut Context<Self>) {
        let Some(Drag::Camera { is_click: true, .. }) = self.drag.take() else { return };
        let Some(seen) = &self.seen else { return };
        let Bounds { origin, size } = self.place;
        let share = |at: Pixels, from: Pixels, length: Pixels| {
            f64::from(f32::from(at - from) / f32::from(length).max(1.0))
        };
        let at = [
            share(event.position.x, origin.x, size.width) * f64::from(seen.size[0]),
            share(event.position.y, origin.y, size.height) * f64::from(seen.size[1]),
        ];
        if let Some(importing) = &mut self.importing {
            importing.choose_at(&seen.camera, seen.size, at);
        } else if let (Some(document), Some(moment)) = (&mut self.document, &seen.moment) {
            document.choose_at(moment, &seen.camera, seen.size, at);
            if event.click_count == 2 && document.chosen().is_some() {
                document.follow_chosen();
            }
        }
        cx.notify();
    }
}
