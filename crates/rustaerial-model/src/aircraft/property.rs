//! The names that an aircraft answers to.

use std::collections::{HashMap, HashSet};
use std::hash::{DefaultHasher, Hasher};

use super::geometry::Geometry;
use super::ground::{self, ContactSpec};
use super::names::{self, Behind, NAMES, Name};
use super::signal::Signal;
use super::view::{Register, Source, View};

/// A number that each copy of an aircraft keeps until it is changed.
#[derive(Clone, Debug, PartialEq)]
pub struct Stored {
    /// Its name in SI units. That of a property from a file is the one from the file.
    pub name: String,
    /// Its unit. Empty for a property from a file, which does not say it.
    pub unit: &'static str,
    /// What it is at the start, in SI units.
    pub start: f64,
}

/// Why a name stands for nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Missing {
    /// Another program knows it, and this change will bring it here.
    Later(&'static str),
    /// Nothing defines it.
    Unknown,
}

/// The named values of an aircraft.
///
/// A name is looked up once, while loading. What comes back is a [`View`], which costs a
/// multiplication when it is read.
#[derive(Clone, Debug, PartialEq)]
pub struct Properties {
    geometry: Geometry<f64>,
    stored: Vec<Stored>,
    /// The place of each stored number, by its name in SI units.
    places: HashMap<String, usize>,
    /// What functions give, by name.
    functions: HashMap<String, Register>,
    /// Further names of values, such as those of each wheel.
    views: Vec<Listed<'static>>,
    /// The place of each of them.
    view_places: HashMap<String, usize>,
    /// Names that come from a part of the file that is not simulated, and the change that
    /// brings it.
    promised: HashMap<String, &'static str>,
    /// Their hashes, as [`folders`] gives them.
    promised_hashes: HashSet<u64>,
}

impl Properties {
    /// The place of the wing area among the stored numbers.
    pub const WING_AREA: usize = 0;
    /// The place of the first of the three coordinates of the aerodynamic reference point.
    pub const REFERENCE_POINT: usize = 1;
    /// The name of the stored number with the angle of attack of the largest lift.
    pub(super) const STALL_ANGLE: &str = "aero/alpha-max";

    /// The names of an aircraft of this size.
    #[must_use]
    pub fn new(geometry: Geometry<f64>) -> Self {
        let mut properties = Self {
            geometry,
            stored: Vec::new(),
            places: HashMap::new(),
            functions: HashMap::new(),
            views: Vec::new(),
            view_places: HashMap::new(),
            promised: HashMap::new(),
            promised_hashes: HashSet::new(),
        };
        let point = geometry.reference_point;
        for (name, unit, start) in [
            ("metrics/wing-area", "m2", geometry.wing_area),
            ("metrics/aero-reference-x", "m", point.x),
            ("metrics/aero-reference-y", "m", point.y),
            ("metrics/aero-reference-z", "m", point.z),
        ] {
            properties.keep(name, unit, start);
        }
        properties
    }

    /// The numbers that each copy keeps.
    #[must_use]
    pub fn stored(&self) -> &[Stored] {
        &self.stored
    }

    /// The size of the aircraft.
    #[must_use]
    pub fn geometry(&self) -> &Geometry<f64> {
        &self.geometry
    }

    /// The place of a stored number by its name in SI units.
    pub(super) fn place_of(&self, name: &str) -> Option<usize> {
        self.places.get(name).copied()
    }

    /// Looks up a name of a value in SI units, as [`find`](Self::find) does for those of
    /// JSBSim.
    #[must_use]
    pub fn find_si(&self, name: &str) -> Option<View> {
        let name = &*tidy(name);
        let signal = Signal::ALL.iter().find(|signal| signal.name() == name).copied();
        signal.map(|signal| View::plain(Source::Signal(signal)))
    }

    /// Whether a function can have this name: nothing has it but maybe a property of the
    /// file, whose place the function takes then.
    #[must_use]
    pub fn is_free(&self, name: &str) -> bool {
        let name = &*tidy(name);
        let is_taken = self.functions.contains_key(name) || self.view_places.contains_key(name);
        !is_taken && !NAMES.iter().any(|known| known.name == name)
    }

    /// Keeps a number for each copy and returns its place. The next new one is after it. If
    /// there is one of this name, nothing changes.
    pub(super) fn keep(&mut self, name: &str, unit: &'static str, start: f64) -> usize {
        let name = &*tidy(name);
        if let Some(place) = self.places.get(name) {
            return *place;
        }
        self.stored.push(Stored { name: name.to_owned(), unit, start });
        self.places.insert(name.to_owned(), self.stored.len() - 1);
        self.stored.len() - 1
    }

    /// Gives a name to a value, unless it stands for something already.
    pub(super) fn add_name(&mut self, mut listed: Listed<'static>) {
        let name = tidy(&listed.name).into_owned();
        if !NAMES.iter().any(|known| known.name == name) && self.own(&name).is_none() {
            self.view_places.insert(name.clone(), self.views.len());
            listed.name = name.into();
            self.views.push(listed);
        }
    }

    /// Gives a name of JSBSim to a number that never changes, in the unit of the name. If the
    /// name stands for something already, nothing happens.
    pub fn name_constant(&mut self, name: &str, unit: &'static str, value: f64) {
        self.add_name(Listed {
            name: name.to_owned().into(),
            unit,
            description: "A number that never changes",
            view: View::plain(Source::Constant(value)),
            is_writable: false,
            is_si: false,
        });
    }

    /// Looks a name up. A number that is known but that nothing used so far is kept from
    /// now on. `contacts` are the points of the aircraft that touch the ground.
    ///
    /// # Errors
    ///
    /// If nothing stands behind the name.
    pub fn find(&mut self, name: &str, contacts: &[ContactSpec]) -> Result<View, Missing> {
        let name = &*tidy(name);
        if let Some(known) = NAMES.iter().find(|known| known.name == name) {
            let source = match known.behind {
                Behind::Stored(key, unit, start) => Source::Stored(self.keep(key, unit, start)),
                _ => self.present(known).ok_or(Missing::Unknown)?,
            };
            return Ok(known.view(source));
        }
        if let Some(view) = self.own(name).or_else(|| ground::find(name, contacts)) {
            return Ok(view);
        }
        // What a part of the file would give is better known than what a program has.
        // A component has values of its own below its name.
        let known = folders(name).filter(|(_, hash)| self.promised_hashes.contains(hash));
        let known: Vec<_> = known.map(|(folder, _)| folder).collect();
        let change = known.into_iter().rev().find_map(|folder| self.promised.get(folder).copied());
        let change = change.or_else(|| names::later(name));
        Err(change.map_or(Missing::Unknown, Missing::Later))
    }

    /// The same, but nothing that was not used so far is added.
    #[must_use]
    pub fn look_up(&self, name: &str, contacts: &[ContactSpec]) -> Option<View> {
        let name = &*tidy(name);
        match NAMES.iter().find(|known| known.name == name) {
            Some(known) => self.present(known).map(|source| known.view(source)),
            None => self.own(name).or_else(|| ground::find(name, contacts)),
        }
    }

    /// What stands behind a name of JSBSim here, if something does.
    fn present(&self, known: &Name) -> Option<Source> {
        match known.behind {
            Behind::Signal(signal) => Some(Source::Signal(signal)),
            Behind::Stored(key, ..) => self.places.get(key).copied().map(Source::Stored),
            Behind::Constant(value) => Some(Source::Constant(value)),
            Behind::Geometry(value) => Some(Source::Constant(value(&self.geometry))),
        }
    }

    fn own(&self, name: &str) -> Option<View> {
        let function = self.functions.get(name).copied().map(Source::Register);
        let stored = || self.places.get(name).copied().map(Source::Stored);
        let view = || self.view_places.get(name).map(|place| self.views[*place].view);
        function.or_else(stored).map(View::plain).or_else(view)
    }

    /// Defines a property with what it is at the start. Returns `false`, and changes
    /// nothing, if the name stands for something already.
    pub fn define(&mut self, name: &str, start: f64) -> bool {
        let name = &*tidy(name);
        let is_new = !NAMES.iter().any(|known| known.name == name) && self.own(name).is_none();
        if is_new {
            self.promised.remove(name);
            self.keep(name, "", start);
        }
        is_new
    }

    /// Changes what a number is at the start, in the unit of this name. Returns whether
    /// the name stands for one that can be changed.
    pub fn set_start(&mut self, name: &str, value: f64) -> bool {
        let Ok(view) = self.find(name, &[]) else { return false };
        let Source::Stored(place) = view.source else { return false };
        self.stored[place].start = view.back(value);
        true
    }

    /// The same, also by the name in SI units of a number that nothing used so far. A name that
    /// stands for nothing is [defined](Self::define).
    pub fn start_with(&mut self, name: &str, value: f64) -> bool {
        let name = &*tidy(name);
        for known in NAMES {
            if let Behind::Stored(key, unit, start) = known.behind
                && key == name
            {
                self.keep(key, unit, start);
                break;
            }
        }
        if let Some(place) = self.place_of(name) {
            self.stored[place].start = value;
            return true;
        }
        self.define(name, value) || self.set_start(name, value)
    }

    /// Gives a name to what a function computes. Returns `false`, and changes nothing, if
    /// the name [is not free](Self::is_free).
    pub fn name_function(&mut self, name: &str, register: Register) -> bool {
        let name = &*tidy(name);
        let is_new = self.is_free(name);
        if is_new {
            self.functions.insert(name.to_owned(), register);
        }
        is_new
    }

    /// Notes that a part of the file that is not simulated would give this name.
    pub fn promise(&mut self, name: &str, change: &'static str) {
        let name = tidy(name);
        self.promised_hashes.extend(folders(&name).last().map(|(_, hash)| hash));
        self.promised.entry(name.into_owned()).or_insert(change);
    }

    /// All names with their unit and whether they can be changed, those in SI units first:
    /// `is_si` tells them apart.
    pub fn names<'a>(&'a self, contacts: &'a [ContactSpec]) -> impl Iterator<Item = Listed<'a>> {
        let signals = Signal::ALL.iter().map(|signal| Listed {
            name: signal.name().into(),
            unit: signal.unit(),
            description: signal.description(),
            view: View::plain(Source::Signal(*signal)),
            // Whatever has a name of JSBSim that can be changed.
            is_writable: NAMES.iter().any(|known| {
                known.is_writable && matches!(known.behind, Behind::Signal(it) if it == *signal)
            }),
            is_si: true,
        });
        // A function can have taken the place of a property.
        let all = self.stored.iter().enumerate();
        let visible = all.filter(|(_, stored)| !self.functions.contains_key(&stored.name));
        let stored = visible.clone().map(|(place, stored)| Listed {
            name: stored.name.as_str().into(),
            unit: stored.unit,
            description: "A number that stays until it is changed",
            view: View::plain(Source::Stored(place)),
            is_writable: true,
            is_si: true,
        });
        let known = NAMES.iter().filter_map(|known| {
            let source = self.present(known)?;
            Some(Listed {
                name: known.name.into(),
                unit: known.unit,
                description: match source {
                    Source::Signal(signal) => signal.description(),
                    Source::Stored(_) => "A number that stays until it is changed",
                    _ => "A number that never changes",
                },
                view: known.view(source),
                is_writable: known.is_writable,
                is_si: false,
            })
        });
        // A map has another order in each run.
        let mut functions: Vec<_> = self.functions.iter().collect();
        functions.sort_unstable();
        let functions = functions.into_iter().map(|(name, register)| Listed {
            name: name.as_str().into(),
            unit: "",
            description: "What a function of the file gives",
            view: View::plain(Source::Register(*register)),
            is_writable: false,
            is_si: false,
        });
        let own = visible.filter(|(_, stored)| stored.unit.is_empty());
        let own = own.map(|(place, stored)| Listed {
            name: stored.name.as_str().into(),
            unit: "",
            description: "A property of the file",
            view: View::plain(Source::Stored(place)),
            is_writable: true,
            is_si: false,
        });
        signals
            .chain(stored)
            .chain(known)
            .chain(functions)
            .chain(own)
            .chain(self.views.iter().cloned())
            .chain(ground::names(contacts))
    }

    /// All names that a function could mean, for suggestions.
    pub fn all_names(&self) -> impl Iterator<Item = &str> {
        let known = NAMES.iter().map(|known| known.name);
        let own = self.functions.keys().chain(self.places.keys()).chain(self.promised.keys());
        let own = own.chain(self.view_places.keys());
        known.chain(own.map(String::as_str))
    }
}

impl Default for Properties {
    fn default() -> Self {
        Self::new(Geometry::default())
    }
}

/// A name of an aircraft, for lists.
#[derive(Clone, Debug, PartialEq)]
pub struct Listed<'a> {
    /// The name.
    pub name: std::borrow::Cow<'a, str>,
    /// Its unit. Empty if the file does not say it.
    pub unit: &'static str,
    /// What it means.
    pub description: &'static str,
    /// How it is read.
    pub view: View,
    /// Whether it can be changed.
    pub is_writable: bool,
    /// Whether it is a name in SI units, and not one of JSBSim.
    pub is_si: bool,
}

/// The folders around a name, the outermost first, and then the name itself, each with its hash.
///
/// Each hash goes on from the one before. To look every folder up from its start would take
/// minutes for a name with very many.
fn folders(name: &str) -> impl Iterator<Item = (&str, u64)> {
    let (mut hasher, mut end) = (DefaultHasher::new(), 0);
    name.split('/').map(move |part| {
        if end > 0 {
            hasher.write(b"/");
        }
        hasher.write(part.as_bytes());
        // The part before ended at the slash.
        let whole = &name[..end + part.len()];
        end += part.len() + 1;
        (whole, hasher.finish())
    })
}

/// The name without what makes no difference: spaces around it, a slash at its start, and
/// the number of the first of several.
#[must_use]
pub fn tidy(name: &str) -> std::borrow::Cow<'_, str> {
    let name = name.trim();
    let name = name.strip_prefix('/').unwrap_or(name);
    if name.contains("[0]") { name.replace("[0]", "").into() } else { name.into() }
}
