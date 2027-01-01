//! The names of the elements of a model, by which others refer to them.

use std::collections::{BTreeMap, HashMap};
use std::fmt::{self, Display, Formatter};
use std::rc::Rc;

use crate::compile::Scope;
use crate::document::Element;
use crate::report::{Place, Report};

/// What has names. Two elements of the same kind cannot have the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Kind {
    Body,
    Frame,
    Joint,
    Geom,
    Site,
    Camera,
    Light,
    Mesh,
    Texture,
    Material,
    HeightField,
    Pair,
    Exclusion,
    Equality,
    Tendon,
    Actuator,
    Sensor,
    /// Only in aerial blocks.
    Rotor,
    Key,
}

impl Kind {
    fn is_asset(self) -> bool {
        matches!(self, Self::Mesh | Self::Texture | Self::Material | Self::HeightField)
    }
}

impl Display for Kind {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Body => "body",
            Self::Frame => "frame",
            Self::Joint => "joint",
            Self::Geom => "geom",
            Self::Site => "site",
            Self::Camera => "camera",
            Self::Light => "light",
            Self::Mesh => "mesh",
            Self::Texture => "texture",
            Self::Material => "material",
            Self::HeightField => "hfield",
            Self::Pair => "pair",
            Self::Exclusion => "exclude",
            Self::Equality => "equality",
            Self::Tendon => "tendon",
            Self::Actuator => "actuator",
            Self::Sensor => "sensor",
            Self::Rotor => "rotor",
            Self::Key => "key",
        })
    }
}

/// How many letters all names of a model may have together. A few letters in a
/// file can ask for any number of long ones.
const MAX_LETTERS: usize = 100_000_000;

/// What copying puts around the names of elements: `attach` in front of them,
/// `replicate` behind.
#[derive(Clone, Debug, Default)]
pub(crate) struct Affixes {
    pub prefix: String,
    pub suffix: String,
    /// What stands in front of the names of meshes and other assets. Only
    /// attached models get copies of them.
    pub assets: String,
    /// Which copy it is: the numbers of the copies that it is in, the outermost
    /// first. A copy that is made later has a larger number.
    pub copies: Vec<usize>,
}

impl Affixes {
    /// Whether both change names in the same way.
    pub(crate) fn has_names_of(&self, other: &Self) -> bool {
        (&self.prefix, &self.suffix) == (&other.prefix, &other.suffix)
    }

    /// Whether something with these is in the innermost copy of something with the
    /// others, or in the same.
    pub(crate) fn is_inside(&self, other: &Self) -> bool {
        self.copies.starts_with(&other.copies)
            && self.prefix.starts_with(&other.prefix)
            && self.suffix.ends_with(&other.suffix)
    }

    /// How many letters they add to the name of an element.
    pub(crate) fn letters(&self) -> usize {
        self.prefix.len() + self.suffix.len()
    }

    /// The name in the compiled model. No name stays no name.
    pub(crate) fn name(&self, name: &str) -> String {
        if name.is_empty() {
            return String::new();
        }
        format!("{}{name}{}", self.prefix, self.suffix)
    }
}

/// An element with a name.
#[derive(Clone, Debug)]
pub(crate) struct Named {
    /// The number of the compiled body, joint and so on.
    pub index: usize,
    /// How its name differs from the one in the file.
    pub affixes: Rc<Affixes>,
    pub place: Place,
}

/// All names that were given so far.
#[derive(Clone, Debug, Default)]
pub(crate) struct Names {
    /// By full name. Sorted, so that suggestions do not depend on chance.
    full: HashMap<Kind, BTreeMap<String, Named>>,
    /// The full names of all copies, by the source file and the name in it.
    copies: HashMap<(Kind, usize, String), Vec<String>>,
    /// How many letters they have, see [`MAX_LETTERS`].
    letters: usize,
    /// How many copies were made.
    copy_count: usize,
}

impl Names {
    /// Counts the letters of a name that is about to be made, and says whether
    /// there is room for it.
    pub(crate) fn has_room(
        &mut self,
        letters: usize,
        element: Element<'_>,
        report: &mut Report,
    ) -> bool {
        let had_room = self.letters <= MAX_LETTERS;
        self.letters = self.letters.saturating_add(letters);
        let has_room = self.letters <= MAX_LETTERS;
        if had_room && !has_room {
            let text = format!("the names in the model have more than {MAX_LETTERS} letters");
            report.error(element, text);
        }
        has_room
    }

    /// The affixes of one more copy, which `element` makes. `around` is what
    /// `element` has itself, and `own` what the original has. `None` if there is no
    /// room for more names.
    pub(crate) fn copy(
        &mut self,
        element: Element<'_>,
        around: &Affixes,
        own: &Affixes,
        report: &mut Report,
    ) -> Option<Rc<Affixes>> {
        let numbers = (around.copies.len() + 1) * size_of::<usize>();
        let assets = around.assets.len() + own.assets.len();
        let letters = around.letters() + own.letters() + assets + numbers;
        if !self.has_room(letters, element, report) {
            return None;
        }
        self.copy_count += 1;
        let mut copies = around.copies.clone();
        // Those of the original are the same for everything in the copy.
        copies.push(self.copy_count);
        Some(Rc::new(Affixes {
            prefix: format!("{}{}", around.prefix, own.prefix),
            suffix: format!("{}{}", own.suffix, around.suffix),
            assets: format!("{}{}", around.assets, own.assets),
            copies,
        }))
    }

    /// Adds an element that has the number `index` among those of its kind.
    ///
    /// Returns its full name. That is empty if it has none, or if another element
    /// has the same, which is reported here.
    pub(crate) fn add(
        &mut self,
        kind: Kind,
        element: Element<'_>,
        scope: &Scope,
        index: usize,
        report: &mut Report,
    ) -> String {
        let written = element.value("name").unwrap_or_default();
        self.add_as(kind, written, element, scope, index, report)
    }

    /// The same for an element that gets its name in another way.
    pub(crate) fn add_as(
        &mut self,
        kind: Kind,
        written: &str,
        element: Element<'_>,
        scope: &Scope,
        index: usize,
        report: &mut Report,
    ) -> String {
        let affixes = &scope.affixes;
        let added = if kind.is_asset() { affixes.assets.len() } else { affixes.letters() };
        if !written.is_empty() && !self.has_room(added + written.len(), element, report) {
            return String::new();
        }
        let name = if kind.is_asset() {
            // An unnamed texture for the sky is possible, but has no use here.
            let prefix = if written.is_empty() { "" } else { &affixes.assets };
            format!("{prefix}{written}")
        } else {
            affixes.name(written)
        };
        if name.is_empty() {
            return name;
        }
        if kind == Kind::Body && name == "world" {
            report.error_at(element, "name", "only the world can have the name 'world'");
            return String::new();
        }
        let names = self.full.entry(kind).or_default();
        if let Some(first) = names.get(&name) {
            let place = &first.place;
            let text = format!("the name '{name}' is already that of the {kind} at {place}");
            report.error_at(element, "name", text);
            return String::new();
        }
        let affixes = Rc::clone(&scope.affixes);
        names.insert(name.clone(), Named { index, affixes, place: element.place().clone() });
        let copies = self.copies.entry((kind, scope.source, written.to_owned())).or_default();
        copies.push(name.clone());
        name
    }

    /// Changes the number of an element, after others were left out.
    pub(crate) fn renumber(&mut self, kind: Kind, name: &str, index: usize) {
        if let Some(named) = self.full.get_mut(&kind).and_then(|names| names.get_mut(name)) {
            named.index = index;
        }
    }

    /// Forgets an element that is not part of the model after all.
    pub(crate) fn remove(&mut self, kind: Kind, name: &str) {
        self.full.get_mut(&kind).and_then(|names| names.remove(name));
        // Its copies are looked up by full name later, so they can stay.
    }

    /// The element that an attribute means by its full name. If there is none,
    /// this is reported with the nearest name.
    pub(crate) fn find(
        &self,
        kind: Kind,
        name: &str,
        element: Element<'_>,
        attribute: &str,
        report: &mut Report,
    ) -> Option<&Named> {
        let names = self.full.get(&kind);
        if let Some(found) = names.and_then(|names| names.get(name)) {
            return Some(found);
        }
        let others = names.into_iter().flat_map(BTreeMap::keys).map(String::as_str);
        let text = format!("there is no {kind} '{name}'");
        report.unknown(element, attribute, name, others, text);
        None
    }

    /// The element that has this full name.
    pub(crate) fn get(&self, kind: Kind, name: &str) -> Option<&Named> {
        self.full.get(&kind)?.get(name)
    }

    /// The full names of all copies of the element that has this name in the file
    /// `source`. With `replicate` around it there are several. MuJoCo then copies
    /// also what refers to it.
    pub(crate) fn copies(&self, kind: Kind, source: usize, name: &str) -> &[String] {
        self.copies.get(&(kind, source, name.to_owned())).map_or(&[], Vec::as_slice)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::xml;

    #[test]
    fn elements_are_found_by_full_name_and_by_name_in_the_file() {
        let mut report = Report::default();
        let text = "<m><a name='left'/>\n<a name='left'/><a/><a name='rigth'/></m>";
        let document = xml::parse(text, &Place::start_of("m"), &mut report).unwrap();
        let elements: Vec<_> = document.root().children().collect();
        let mut names = Names::default();
        let scope = |suffix: &str| Scope {
            affixes: Rc::new(Affixes {
                prefix: "x_".into(),
                suffix: suffix.into(),
                ..Affixes::default()
            }),
            ..Scope::new(3)
        };
        assert_eq!(names.add(Kind::Site, elements[0], &scope("0"), 0, &mut report), "x_left0");
        assert_eq!(names.add(Kind::Site, elements[0], &scope("1"), 1, &mut report), "x_left1");
        assert_eq!(names.add(Kind::Site, elements[2], &scope("0"), 2, &mut report), "");
        assert_eq!(names.add(Kind::Joint, elements[0], &scope("0"), 0, &mut report), "x_left0");
        assert_eq!(names.copies(Kind::Site, 3, "left"), ["x_left0", "x_left1"]);
        assert_eq!(names.copies(Kind::Site, 2, "left"), [""; 0]);

        let found = names.find(Kind::Site, "x_left1", elements[0], "name", &mut report);
        assert_eq!(found.map(|found| (found.index, found.affixes.suffix.as_str())), Some((1, "1")));
        assert!(report.is_empty());

        assert_eq!(names.add(Kind::Site, elements[1], &scope("0"), 3, &mut report), "");
        assert!(names.find(Kind::Site, "x_lfet1", elements[3], "name", &mut report).is_none());
        let expected = "m:2:4: error: <a>: the name 'x_left0' is already that of the site at m:1:4\n\
                        m:2:24: error: <a>: there is no site 'x_lfet1'; did you mean 'x_left1'?";
        assert_eq!(report.to_string(), expected);
    }
}
