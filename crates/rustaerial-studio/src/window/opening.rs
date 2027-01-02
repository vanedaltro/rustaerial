//! Opening files: from the command line, a dialog, or dropped on the window.

use std::path::{Path, PathBuf};

use gpui::prelude::*;
use gpui::{App, Context, PathPromptOptions, Window, div, px};
use gpui_component::button::{Button, ButtonVariants as _};
use gpui_component::spinner::Spinner;
use gpui_component::{ActiveTheme as _, StyledExt as _};
use rustaerial_session::SessionError;

use super::{Studio, teller};
use crate::{Document, OpenRequest, Recording};

/// What came of opening files.
enum Opened {
    Model(Box<Document>, Option<Recording>),
    Recording(Recording),
}

impl Studio {
    /// Opens a model, a recording, or both, by the names of the files. It loads them on
    /// another thread, and says what is wrong if that fails.
    pub fn open_paths(&mut self, paths: &[PathBuf], window: &mut Window, cx: &mut Context<Self>) {
        match OpenRequest::from_paths(paths) {
            Ok(request) => self.open(request, window, cx),
            Err(problem) => self.refuse("These files".into(), problem, cx),
        }
    }

    pub(super) fn refuse(&mut self, name: String, problem: String, cx: &mut Context<Self>) {
        self.opening = None;
        self.refused = Some((name, problem));
        cx.notify();
    }

    /// Opens what was asked for, see [`open_paths`](Self::open_paths).
    pub fn open(&mut self, request: OpenRequest, window: &mut Window, cx: &mut Context<Self>) {
        if let OpenRequest::Import(path) = &request {
            self.refused = None;
            self.opening = None;
            // Whatever is still loading comes too late.
            self.attempt += 1;
            self.import(path, window, cx);
            return;
        }
        let own = self.document.as_ref();
        let own = own.and_then(|open| Some((open.path()?.to_owned(), open.origin().clone())));
        let (OpenRequest::Model(path)
        | OpenRequest::Start(path, _)
        | OpenRequest::Recording(path, _)
        | OpenRequest::Import(path)) = &request;
        let name = path.file_name().unwrap_or(path.as_os_str()).to_string_lossy().into_owned();
        if matches!(request, OpenRequest::Recording(_, None)) && own.is_none() {
            let problem = "A recording has only numbers. Open the model that it was made with \
                           first, or drop both files together.";
            self.refuse(name, problem.into(), cx);
            return;
        }
        self.refused = None;
        self.opening = Some(name.clone());
        self.attempt += 1;
        let attempt = self.attempt;
        let tell = teller(&self.news);
        let load = move || match request {
            OpenRequest::Model(model) => {
                Ok(Opened::Model(Box::new(Document::open(&model, tell)?), None))
            }
            OpenRequest::Start(model, start) => {
                Ok(Opened::Model(Box::new(Document::open_at(&model, &start, tell)?), None))
            }
            OpenRequest::Recording(path, Some(model)) => {
                let document = Document::open(&model, tell)?;
                let recording = Recording::read(&model, &path)?;
                Ok(Opened::Model(Box::new(document), Some(recording)))
            }
            OpenRequest::Import(_) => {
                Err(SessionError::Request("a CAD file is opened by an import".into()))
            }
            OpenRequest::Recording(path, None) => {
                // Refused above if there is none.
                let Some((model, origin)) = own else {
                    return Err(SessionError::Request("no model is open".into()));
                };
                let recording = Recording::read(&model, &path)?;
                if *recording.origin() == origin {
                    return Ok(Opened::Recording(recording));
                }
                // Its shapes are not those that are shown.
                let mut document = Document::open(&model, tell)?;
                let text = "has changed since it was opened, so it was opened again.";
                document.warn(format!("{} {text}", document.title));
                Ok(Opened::Model(Box::new(document), Some(recording)))
            }
        };
        let load = cx.background_executor().spawn(async move { load() });
        cx.spawn_in(window, async move |this, cx| {
            let opened: Result<Opened, SessionError> = load.await;
            let _ = this.update_in(cx, |this, window, cx| {
                // Somebody opened something else meanwhile.
                if this.attempt != attempt {
                    return;
                }
                match opened {
                    Ok(opened) => this.show(opened, window, cx),
                    Err(error) => this.refuse(name, error.to_string(), cx),
                }
            });
        })
        .detach();
        cx.notify();
    }

    fn show(&mut self, opened: Opened, window: &mut Window, cx: &mut Context<Self>) {
        self.opening = None;
        self.leave_import(window);
        match opened {
            Opened::Model(mut document, recording) => {
                if let Some(recording) = recording {
                    document.show_recording(recording);
                }
                if let Some(before) = self.document.take() {
                    document.marks = before.marks;
                    // It cannot say this itself any more.
                    if let Some(problem) = before.close() {
                        document.complain(problem);
                    }
                }
                self.close_picture(window);
                self.document = Some(*document);
                self.found_for = None;
                self.value = None;
                self.hands.release_all();
                self.plant_tree(cx);
                self.view_focus.focus(window, cx);
            }
            Opened::Recording(recording) => {
                if let Some(document) = &mut self.document {
                    document.show_recording(recording);
                }
            }
        }
        if let Some(document) = &self.document {
            window.set_window_title(&document.title);
        }
        cx.notify();
    }

    /// Asks the system for files.
    pub(super) fn choose_files(window: &mut Window, cx: &mut Context<Self>) {
        let options = PathPromptOptions {
            files: true,
            directories: false,
            multiple: true,
            prompt: Some("Open".into()),
        };
        let chosen = cx.prompt_for_paths(options);
        cx.spawn_in(window, async move |this, cx| {
            // Without a choice, or if the window is gone, nothing happens.
            let Ok(chosen) = chosen.await else { return };
            let _ = this.update_in(cx, |this, window, cx| match chosen {
                Ok(Some(paths)) => this.open_paths(&paths, window, cx),
                Ok(None) => {}
                Err(error) => this.refuse("The dialog".into(), error.to_string(), cx),
            });
        })
        .detach();
    }

    /// Asks the system where to write a recording, or finishes the one that is being written.
    pub(super) fn record_or_finish(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let Some(document) = self.active_mut() else { return };
        if document.is_recording() {
            document.finish_recording();
            return;
        }
        let folder = document.path().and_then(Path::parent).map(Path::to_owned);
        let folder = folder.unwrap_or_default();
        let name = Path::new(&document.title).with_extension("parquet");
        let chosen = cx.prompt_for_new_path(&folder, name.to_str());
        cx.spawn_in(window, async move |this, cx| {
            let Ok(chosen) = chosen.await else { return };
            let _ = this.update_in(cx, |this, _, cx| match (chosen, &mut this.document) {
                (Ok(Some(path)), Some(document)) => document.start_recording(path),
                (Err(error), _) => this.refuse("The dialog".into(), error.to_string(), cx),
                _ => {}
            });
        })
        .detach();
    }

    /// What a window without a model says.
    pub(super) fn empty(&self, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let muted = cx.theme().muted_foreground;
        let content = if let Some(name) = &self.opening {
            let name = format!("Opening {name}");
            div().h_flex().gap_2().child(Spinner::new()).child(name).into_any_element()
        } else {
            div()
                .v_flex()
                .items_center()
                .gap_3()
                .child(div().text_xl().font_semibold().child("Open a model or a CAD file"))
                .child(div().max_w(px(420.0)).text_center().text_color(muted).child(
                    "Drop an MJCF or URDF file here, together with a recording of it if you \
                         have one. Or drop a STEP, glTF, STL or OBJ file to make a model of it. \
                         Or choose files:",
                ))
                .child(
                    open_button("open-first")
                        .primary()
                        .on_click(cx.listener(|_, _, window, cx| Self::choose_files(window, cx))),
                )
                .into_any_element()
        };
        div()
            .key_context("View")
            .track_focus(&self.view_focus)
            .size_full()
            .v_flex()
            .items_center()
            .justify_center()
            .child(content)
    }
}

/// The button that opens files.
pub(super) fn open_button(id: &'static str) -> Button {
    Button::new(id).label("Open")
}

/// Closes the window and the app, after everything that is written.
pub(super) fn quit(_: &super::help::Quit, cx: &mut App) {
    cx.quit();
}
