//! Changes of the states of copies, kept so that they can be made again after a reset.

use std::collections::BTreeMap;

use rustaerial::model::{BatchState, Quantity};

use crate::values::{Selected, Slots, for_copies};

/// Numbers that go into the state of one copy or all.
#[derive(Clone, Debug)]
pub(crate) struct StateChange {
    pub selected: Selected,
    pub slots: Slots,
    pub copy: Option<usize>,
    pub numbers: Vec<f64>,
}

/// What a change is about: the value, the copy or all, and the component or all.
type Place = (usize, Option<usize>, Option<usize>);

/// Changes in the order in which they were made, because two values can share numbers. A new one
/// takes the place of those that it makes meaningless. So there is at most one for each value,
/// copy and component, however often somebody changes them.
#[derive(Clone, Debug, Default)]
pub(crate) struct StateChanges {
    in_order: BTreeMap<u64, StateChange>,
    /// Where each is in the order.
    orders: BTreeMap<Place, u64>,
    next: u64,
}

impl StateChange {
    pub fn is_of_mass(&self) -> bool {
        self.slots.quantity == Quantity::Masses
    }

    fn place(&self) -> Place {
        (self.selected.value, self.copy, self.selected.component)
    }
}

impl StateChanges {
    /// About how many bytes of memory one takes, estimated from above.
    const EACH: usize = 400;

    pub fn add(&mut self, change: StateChange) {
        self.replace(change.selected, change.copy, &change.numbers);
        self.orders.insert(change.place(), self.next);
        self.in_order.insert(self.next, change);
        self.next += 1;
    }

    /// Forgets what is no longer true after a change of this value to these numbers. Of a change
    /// of all components, a later one of a single component replaces only its number.
    pub fn replace(&mut self, later: Selected, copy: Option<usize>, numbers: &[f64]) {
        let value = later.value;
        // Without a copy, it is about all of them, and so it is with components.
        let first = (value, copy, None);
        let last = (value, copy.or(Some(usize::MAX)), Some(usize::MAX));
        let mut replaced = Vec::new();
        for (&place, order) in self.orders.range(first..=last) {
            let component = place.2;
            if later.component.is_none() || later.component == component {
                replaced.push(place);
            } else if let (None, Some(component), [number]) = (component, later.component, numbers)
                && let Some(old) = self.in_order.get_mut(order)
                && let Some(old) = old.numbers.get_mut(component)
            {
                *old = *number;
            }
        }
        for place in replaced {
            if let Some(order) = self.orders.remove(&place) {
                self.in_order.remove(&order);
            }
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = &StateChange> {
        self.in_order.values()
    }

    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut StateChange> {
        self.in_order.values_mut()
    }

    /// How many bytes of memory they take, estimated from above.
    pub fn bytes(&self) -> u64 {
        self.in_order.len().saturating_mul(Self::EACH) as u64
    }
}

/// Makes these changes.
pub(crate) fn write_states<'c>(
    states: &mut BatchState<f64>,
    changes: impl IntoIterator<Item = &'c StateChange>,
) {
    for change in changes {
        for_copies(states, change.copy, |copy| {
            change.slots.write(copy, change.selected.component, &change.numbers);
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::values::Check;

    fn change(copy: Option<usize>, component: Option<usize>, numbers: &[f64]) -> StateChange {
        let slots =
            Slots { quantity: Quantity::Positions, first: 0, count: 3, check: Check::Finite };
        let selected = Selected { value: 7, component };
        StateChange { selected, slots, copy, numbers: numbers.to_vec() }
    }

    fn kept(changes: &StateChanges) -> Vec<(Option<usize>, Option<usize>, Vec<f64>)> {
        assert_eq!(changes.orders.len(), changes.in_order.len());
        let kept = |own: &StateChange| (own.copy, own.selected.component, own.numbers.clone());
        changes.iter().map(kept).collect()
    }

    #[test]
    fn a_change_takes_the_place_of_what_it_makes_meaningless() {
        let mut changes = StateChanges::default();
        for number in 0..1000 {
            let number = f64::from(number);
            changes.add(change(Some(1), None, &[number; 3]));
            changes.add(change(Some(1), Some(2), &[number]));
            changes.add(change(Some(4), Some(0), &[number]));
        }
        // The change of a component is also in that of all components.
        let one = vec![999.0; 3];
        let expected = [(Some(1), None, one), (Some(1), Some(2), vec![999.0])];
        assert_eq!(kept(&changes)[..2], expected);
        assert_eq!(kept(&changes).len(), 3);
        // The others of copy 1 stay as they are, and copy 4 had only this component.
        changes.add(change(None, Some(0), &[5.0]));
        let expected = [
            (Some(1), None, vec![5.0, 999.0, 999.0]),
            (Some(1), Some(2), vec![999.0]),
            (None, Some(0), vec![5.0]),
        ];
        assert_eq!(kept(&changes), expected);
        changes.add(change(None, None, &[1.0; 3]));
        assert_eq!(kept(&changes), [(None, None, vec![1.0; 3])]);
        // One copy says nothing about the others.
        changes.add(change(Some(0), None, &[2.0; 3]));
        assert_eq!(kept(&changes).len(), 2);
    }
}
