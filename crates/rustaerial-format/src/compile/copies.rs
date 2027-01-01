//! Equalities and tendons that name things which `replicate` or `attach` copied.
//!
//! There is one for each copy of what they name. Things outside of the copy stay the same in
//! all of them. This is what `mjCModel::CopyList` and `mjCTendon::ResolveReferences` of
//! MuJoCo 4.2.0 do, see THIRD-PARTY.md, with two differences: it does not matter in which
//! order the file has these things, and an equality can name something in a copy together
//! with something in a copy around that. MuJoCo refuses or leaves out both.

use std::collections::{HashMap, HashSet};
use std::rc::Rc;

use super::contact::meant;
use super::{Context, Scope};
use crate::document::Element;
use crate::names::{Affixes, Kind};

/// An attribute that names something.
#[derive(Clone, Copy, Debug)]
pub(super) struct Reference<'a> {
    pub kind: Kind,
    pub element: Element<'a>,
    pub attribute: &'static str,
}

/// An element for one copy of what it names.
pub(super) struct Copy<'a> {
    pub element: Element<'a>,
    /// Its names are those of the copy.
    pub scope: Scope,
    /// The number of what each reference means.
    pub targets: Vec<usize>,
}

/// What a reference can mean.
struct Choices {
    /// By the numbers of the copy that it is in.
    copies: HashMap<Vec<usize>, usize>,
    /// By prefix and suffix, for parts of a model that were attached one by one.
    names: HashMap<(String, String), usize>,
    /// If the name is the full one of a single thing.
    full: Option<usize>,
}

impl Choices {
    /// What it means in this copy: the thing in the innermost copy around it.
    fn within(&self, affixes: &Affixes, is_attached: bool) -> Option<usize> {
        let copies = &affixes.copies;
        let inner = (0..=copies.len()).rev().find_map(|depth| self.copies.get(&copies[..depth]));
        let by_name = || {
            let names = (affixes.prefix.clone(), affixes.suffix.clone());
            is_attached.then(|| self.names.get(&names)).flatten()
        };
        self.full.or_else(|| inner.or_else(by_name).copied())
    }
}

/// Adds an element of the file `source` to `all`, once for each copy. What it needs from an
/// attached model may not be attached, and then it is left out. In the main file this is
/// reported. Returns whether there is room for more elements.
pub(super) fn add<'a>(
    context: &mut Context<'a, '_>,
    source: usize,
    element: Element<'a>,
    references: &[Reference<'a>],
    all: &mut Vec<Copy<'a>>,
) -> bool {
    let mut candidates: Vec<Rc<Affixes>> = Vec::new();
    let mut choices = Vec::new();
    for reference in references {
        let Reference { kind, element, attribute } = *reference;
        let found = meant(context, source, kind, element, attribute);
        if found.is_empty() {
            return true;
        }
        let mut own = Choices { copies: HashMap::new(), names: HashMap::new(), full: None };
        for thing in found {
            let (index, affixes) = (thing.named.index, thing.named.affixes);
            if thing.is_full {
                own.full = Some(index);
                continue;
            }
            own.copies.insert(affixes.copies.clone(), index);
            own.names.insert((affixes.prefix.clone(), affixes.suffix.clone()), index);
            candidates.push(affixes);
        }
        choices.push(own);
    }
    // Only the innermost copies count. Of each there is one.
    let around: HashSet<Vec<usize>> = candidates
        .iter()
        .flat_map(|own| (0..own.copies.len()).map(|depth| own.copies[..depth].to_vec()))
        .collect();
    candidates.sort_by(|a, b| a.copies.cmp(&b.copies));
    candidates.dedup_by(|a, b| a.copies == b.copies);
    candidates.retain(|own| !around.contains(&own.copies));
    if candidates.is_empty() {
        candidates.push(Rc::default());
    }

    // Two parts of a model that were attached one by one give the same twice.
    let mut seen = HashSet::new();
    for affixes in candidates {
        let targets = choices.iter().map(|own| own.within(&affixes, source != 0));
        let Some(targets) = targets.collect::<Option<Vec<_>>>() else { continue };
        if !seen.insert(targets.clone()) {
            continue;
        }
        if !context.count(element) {
            return false;
        }
        all.push(Copy { element, scope: Scope { affixes, ..Scope::new(source) }, targets });
    }
    if seen.is_empty() && source == 0 {
        let text = "it names copies that <replicate> makes at different places; use the full names \
                    of single copies";
        context.report.error(element, text);
    }
    true
}

/// Puts them into MuJoCo's order: first what was not copied, then copy after copy.
pub(super) fn sort(all: &mut [Copy<'_>]) {
    all.sort_by(|a, b| a.scope.affixes.copies.cmp(&b.scope.affixes.copies));
}
