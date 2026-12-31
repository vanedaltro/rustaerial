//! How a session was at earlier moments.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use rustaerial::math::Frame;
use rustaerial::model::{BatchState, CopyRef, ModelBuilder, Quantity, Stages};
use rustaerial::{Model, State};

use crate::run::whole;
use crate::values::{Motions, Selected, Values};
use crate::{Data, Session, SessionError, ValueInfo};

/// The time between two moments at first, in seconds.
const SPACING: f64 = 0.01;
/// So many moments are always kept, however large they are.
const FEWEST: usize = 64;

/// A model, and everything needed to read its values. A change of a parameter makes a new
/// one, and moments before it keep the old one.
#[derive(Debug)]
pub(crate) struct Era {
    pub model: Arc<Model<f64>>,
    pub builder: Arc<ModelBuilder>,
    pub values: Arc<Values>,
}

/// Copy 0 at one moment, complete: every value can be read from it, and it can be drawn.
#[derive(Debug)]
pub struct Moment {
    /// Different for every moment.
    id: u64,
    time: f64,
    steps: u64,
    seed: u64,
    /// All quantities of the state, one after the other, and what a recording had.
    numbers: Box<[f64]>,
    era: Arc<Era>,
    /// What is known, if it comes from a recording.
    columns: Option<Arc<Columns>>,
}

/// What a recording says about each moment.
#[derive(Debug, Default)]
pub(crate) struct Columns {
    /// Which value each number is, in the order of the numbers.
    pub selected: Vec<Selected>,
}

impl Moment {
    pub(crate) fn new(
        era: &Arc<Era>,
        (time, steps, seed): (f64, u64, u64),
        numbers: Vec<f64>,
        columns: Option<Arc<Columns>>,
    ) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let (numbers, era) = (numbers.into(), Arc::clone(era));
        Self { id, time, steps, seed, numbers, era, columns }
    }

    /// A number that no other moment has.
    #[must_use]
    pub fn id(&self) -> u64 {
        self.id
    }

    /// The simulated time in seconds.
    #[must_use]
    pub fn time(&self) -> f64 {
        self.time
    }

    /// How many steps were made before it. In a recording, how many rows.
    #[must_use]
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// The model as it was then.
    #[must_use]
    pub fn model(&self) -> &Arc<Model<f64>> {
        &self.era.model
    }

    /// Whether it comes from a recording, which does not have all values.
    #[must_use]
    pub fn is_recorded(&self) -> bool {
        self.columns.is_some()
    }

    /// The values that can be read, in the order of the model.
    pub fn values(&self) -> impl Iterator<Item = &ValueInfo> {
        let entries = self.era.values.entries().iter().enumerate();
        entries.filter(|(value, _)| self.has(*value)).map(|(_, entry)| &entry.info)
    }

    fn has(&self, value: usize) -> bool {
        self.columns
            .as_ref()
            .is_none_or(|columns| columns.selected.iter().any(|selected| selected.value == value))
    }

    /// The memory that it needs, in bytes.
    fn size(&self) -> usize {
        size_of::<Self>() + size_of::<Arc<Self>>() + size_of_val(&*self.numbers)
    }

    /// Whether two moments are the same but for their number.
    fn is_same(&self, other: &Self) -> bool {
        self.steps == other.steps
            && self.time == other.time
            && self.seed == other.seed
            && Arc::ptr_eq(&self.era, &other.era)
            && self.numbers.len() == other.numbers.len()
            && self.numbers.iter().zip(&other.numbers).all(|(a, b)| a.to_bits() == b.to_bits())
    }
}

/// All numbers of a copy, in the order of [`Quantity::ALL`].
pub(crate) fn numbers_of(copy: &CopyRef<'_, f64>) -> Vec<f64> {
    let count = Quantity::ALL.iter().map(|quantity| copy.quantity(*quantity).len()).sum();
    let mut numbers = Vec::with_capacity(count);
    for quantity in Quantity::ALL {
        numbers.extend(copy.quantity(quantity).iter());
    }
    numbers
}

/// The moments of a run, from its start to now.
///
/// The memory is limited. At first there is a moment every 10 ms of simulated time, or
/// every step if steps are longer. When the memory is full, every second moment is given
/// up, and from then on they are kept twice as far apart. So the whole run can always be
/// seen, a long one only more coarsely. The first and the last moment are always there.
///
/// Copies of a history show the same moments. A session only holds it to add a moment, and
/// nobody else for longer than it takes to copy a list of pointers, so looking at a run
/// does not slow it.
#[derive(Clone, Debug)]
pub struct History(Arc<Mutex<Kept>>);

#[derive(Debug)]
struct Kept {
    moments: Vec<Arc<Moment>>,
    memory: usize,
    used: usize,
    /// How often every second moment was given up.
    thinned: u32,
    /// Another number whenever something else happened than new moments at the end.
    edition: u64,
}

impl History {
    /// An empty one that needs at most about this many bytes.
    pub(crate) fn new(memory: usize) -> Self {
        let kept = Kept { moments: Vec::new(), memory, used: 0, thinned: 0, edition: 0 };
        Self(Arc::new(Mutex::new(kept)))
    }

    fn kept(&self) -> MutexGuard<'_, Kept> {
        // It is whole at any time.
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// How often every second moment was given up, because the memory was full.
    #[must_use]
    pub fn thinned(&self) -> u32 {
        self.kept().thinned
    }

    /// How many moments there are.
    #[must_use]
    pub fn len(&self) -> usize {
        self.kept().moments.len()
    }

    /// Whether there are none, which is so only before anything is remembered.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The last moment.
    #[must_use]
    pub fn last(&self) -> Option<Arc<Moment>> {
        self.kept().moments.last().cloned()
    }

    /// Brings a list of its moments up to date. The list and its `edition`, both empty and
    /// zero at first, must be as the last call left them. Returns whether only new moments
    /// were added at the end.
    pub fn update(&self, moments: &mut Vec<Arc<Moment>>, edition: &mut u64) -> bool {
        let kept = self.kept();
        let only_adds = *edition == kept.edition && moments.len() <= kept.moments.len();
        if !only_adds {
            moments.clear();
            *edition = kept.edition;
        }
        moments.extend_from_slice(&kept.moments[moments.len()..]);
        only_adds
    }

    /// Adds a moment. One at the same step replaces the last, because something was changed
    /// between two steps.
    pub(crate) fn add(&self, moment: Moment) {
        let mut kept = self.kept();
        if let Some(last) = kept.moments.last().filter(|last| last.steps == moment.steps) {
            if last.is_same(&moment) {
                return;
            }
            kept.used -= last.size();
            kept.moments.pop();
            kept.edition += 1;
        }
        kept.used += moment.size();
        kept.moments.push(Arc::new(moment));
        if kept.used > kept.memory && kept.moments.len() > FEWEST {
            let last = kept.moments.len() - 1;
            let mut index = 0;
            kept.moments.retain(|_| {
                index += 1;
                // The first, the third and so on, and the last.
                index % 2 == 1 || index == last + 1
            });
            kept.used = kept.moments.iter().map(|moment| moment.size()).sum();
            kept.thinned += 1;
            kept.edition += 1;
        }
    }

    fn clear(&self) {
        let mut kept = self.kept();
        kept.moments.clear();
        (kept.used, kept.thinned) = (0, 0);
        kept.edition += 1;
    }
}

/// The history that a session writes.
pub(crate) struct Remembering {
    pub history: History,
    /// The steps of the session at the next moment.
    pub next: u64,
}

impl Era {
    pub fn new(
        model: &Arc<Model<f64>>,
        builder: &Arc<ModelBuilder>,
        values: &Arc<Values>,
    ) -> Arc<Self> {
        let (model, builder, values) = (Arc::clone(model), Arc::clone(builder), Arc::clone(values));
        Arc::new(Self { model, builder, values })
    }
}

impl Session {
    /// How copy 0 is now, to look at later or on another thread. Of a copy that failed, it
    /// is the last valid state.
    #[must_use]
    pub fn moment(&self) -> Moment {
        let states = self.simulation.states();
        // There is always a first copy.
        let copy = states.copy(0);
        let steps = copy.as_ref().map_or(0, CopyRef::steps);
        let numbers = copy.as_ref().map_or_default(numbers_of);
        Moment::new(&self.era, (self.clock.time(steps), steps, states.seed()), numbers, None)
    }

    /// Remembers from now on how copy 0 was, and lets others see it: see [`History`]. It
    /// needs about this many bytes at most. The results stay the same.
    ///
    /// A reset begins again with an empty history.
    pub fn keep_history(&mut self, memory: usize) -> History {
        let history = History::new(memory);
        self.remembering = Some(Remembering { history: history.clone(), next: 0 });
        self.remember();
        history
    }

    /// The steps at which the next moment is due.
    pub(crate) fn next_moment(&self) -> u64 {
        self.remembering.as_ref().map_or(u64::MAX, |remembering| remembering.next)
    }

    /// Adds the present moment to the history.
    pub(crate) fn remember(&mut self) {
        let Some(remembering) = &self.remembering else { return };
        remembering.history.add(self.moment());
        let timestep = self.simulation.model().options().timestep;
        let spacing = whole((SPACING / timestep * (1.0 + 1e-9)).floor()).max(1);
        let spacing = spacing.saturating_mul(1 << remembering.history.thinned().min(62));
        let next = self.steps.saturating_add(spacing);
        if let Some(remembering) = &mut self.remembering {
            remembering.next = next;
        }
    }

    /// After a change between two steps, the moment before it is no longer true.
    pub(crate) fn remember_change(&mut self) {
        let last = self.remembering.as_ref().and_then(|remembering| remembering.history.last());
        if last.is_some_and(|last| last.steps() == self.steps) {
            self.remember();
        }
    }

    /// Forgets everything but the present moment.
    pub(crate) fn begin_history_again(&mut self) {
        if let Some(remembering) = &self.remembering {
            remembering.history.clear();
            self.remember();
        }
    }
}

/// Reads values from moments. It keeps its memory, so use one for many of them.
#[derive(Debug)]
pub struct Reader {
    /// One copy.
    pub(crate) states: BatchState<f64>,
    pub(crate) motions: Motions,
    /// The forces of the model, once somebody asked for them.
    pub(crate) stages: Option<Stages<f64>>,
    model: Arc<Model<f64>>,
    /// The moment that is in `states`.
    loaded: u64,
    /// The moment that `motions` has seen.
    pub(crate) moved: u64,
}

impl Reader {
    /// A reader that begins with the model of this moment. It can read others too.
    ///
    /// # Errors
    ///
    /// When there is no memory for a state.
    pub fn new(moment: &Moment) -> Result<Self, SessionError> {
        let model = Arc::clone(moment.model());
        let states = BatchState::with_width(&model, 1, 1);
        Ok(Self {
            states: states.map_err(|error| SessionError::Engine(error.to_string()))?,
            motions: Motions::new(&model),
            stages: None,
            model,
            loaded: 0,
            moved: 0,
        })
    }

    pub(crate) fn load(&mut self, moment: &Moment) -> Result<(), SessionError> {
        if self.loaded == moment.id {
            return Ok(());
        }
        if !Arc::ptr_eq(&self.model, moment.model()) {
            *self = Self::new(moment)?;
        }
        let mut first = 0;
        for quantity in Quantity::ALL {
            let array = self.states.array_mut(quantity);
            if let Some(numbers) = moment.numbers.get(first..first + array.len()) {
                array.copy_from_slice(numbers);
            }
            first += array.len();
        }
        self.states.steps_mut().fill(moment.steps);
        self.states.set_seed(moment.seed);
        self.loaded = moment.id;
        Ok(())
    }

    /// Finds out where the bodies are at this moment.
    pub(crate) fn look_at(&mut self, moment: &Moment) -> Result<(), SessionError> {
        self.load(moment)?;
        if self.moved != moment.id
            && let Some(copy) = self.states.copy(0)
        {
            self.motions.look_at(moment.model(), &copy);
            self.moved = moment.id;
        }
        Ok(())
    }

    /// Reads a value, or one of its components, as it was at this moment.
    ///
    /// # Errors
    ///
    /// When there is no such value, or a recording does not have it.
    pub fn read(&mut self, moment: &Moment, path: &str) -> Result<Data, SessionError> {
        let selected = moment.era.values.find(path)?;
        if let Some(columns) = &moment.columns {
            return read_recorded(moment, columns, selected)
                .ok_or_else(|| SessionError::value(path, "it is not in the recording"));
        }
        let Era { model, builder, values } = &*moment.era;
        if values.needs_motions(selected) {
            self.look_at(moment)?;
        } else {
            self.load(moment)?;
        }
        let Some(copy) = self.states.copy(0) else {
            return Err(SessionError::Engine("no such copy".into()));
        };
        Ok(values.read(selected, builder, model, (&copy, moment.seed, 0), Some(&self.motions)))
    }

    /// The same for a single number. `None` also if the value is none.
    pub fn number(&mut self, moment: &Moment, path: &str) -> Option<f64> {
        match self.read(moment, path).ok()?.numbers()?[..] {
            [number] => Some(number),
            _ => None,
        }
    }

    /// Reads the whole state, for programs that draw it.
    ///
    /// # Errors
    ///
    /// When there is no memory for a state.
    pub fn state(&mut self, moment: &Moment, state: &mut State<f64>) -> Result<(), SessionError> {
        self.load(moment)?;
        self.states.load(0, state).map_err(|error| SessionError::Engine(error.to_string()))
    }

    /// Where a body is in the world at this moment, for example to look at it. `None` if
    /// there is no such body.
    pub fn body(&mut self, moment: &Moment, body: usize) -> Option<Frame<f64>> {
        self.look_at(moment).ok()?;
        self.motions.pose(body)
    }
}

/// The numbers that a recording has of a value.
fn read_recorded(moment: &Moment, columns: &Columns, wanted: Selected) -> Option<Data> {
    let first = moment.numbers.len() - columns.selected.len();
    let number = |wanted: Selected| {
        let column = columns.selected.iter().position(|selected| *selected == wanted)?;
        moment.numbers.get(first + column).copied()
    };
    let count = moment.era.values.entry(wanted).info.components.len();
    if wanted.component.is_some() || count == 0 {
        return number(wanted).map(Data::Number);
    }
    let of = |component| number(Selected { component: Some(component), ..wanted });
    // A recording can have some of the components. The others are then not a number.
    let numbers: Vec<Option<f64>> = (0..count).map(of).collect();
    numbers.iter().any(Option::is_some).then(|| {
        Data::Vector(numbers.into_iter().map(|number| number.unwrap_or(f64::NAN)).collect())
    })
}
