//! The interfaces of terms, and the lists in which a task finds them by name.

use std::fmt::{self, Debug, Formatter};

use rustaerial_math::Real;
use rustaerial_model::State;

use crate::own::OwnTerm;
use crate::{Draw, EnvError, Field, Settings, Setup, View, terms};

/// An action level: turns what an agent wants into control values.
///
/// This and the other terms keep nothing themselves, since all environments and threads share
/// them. They must not allocate memory while they work, and must give the same for the same
/// input.
pub trait Action<T: Real>: Send + Sync {
    /// The numbers of an action. Each needs a range.
    fn fields(&self) -> Vec<Field>;

    /// How many numbers it remembers for each agent from one engine step to the next, such as
    /// those of a controller. They are zero at the start of an episode.
    fn memory(&self) -> usize {
        0
    }

    /// The places in [`State::properties`] of this vehicle that it sets too, such as the commands
    /// of an aircraft. All vehicles have the same number of them.
    fn properties(&self, agent: usize) -> &[usize] {
        let _ = agent;
        &[]
    }

    /// The action that counts as the one before the first. Rotors begin with the speed
    /// that belongs to it.
    fn start(&self, action: &mut [T]);

    /// The same if a term such as `start_trim` has chosen the control values with which the
    /// episode begins: the action for what the vehicle `agent` does in `state`, or the nearest one.
    fn start_from(&self, setup: &Setup<T>, agent: usize, state: &State<T>, action: &mut [T]) {
        let _ = (setup, agent, state);
        self.start(action);
    }

    /// Writes the control value of each actuator of the vehicle into `controls`, and behind them
    /// those of its [`properties`](Self::properties). Called before every engine
    /// step, and once at the start of an episode. [`View::action`] is the action that has
    /// arrived at the vehicle, which can be an earlier one if actions take time.
    fn control(&self, view: &View<'_, T>, memory: &mut [T], controls: &mut [T]);
}

/// Something that tells a vehicle what to do, such as a target that moves. It is also the
/// place for whatever has to be remembered during an episode.
pub trait Command<T: Real>: Send + Sync {
    /// The numbers that it has for each agent. Those that no policy should see are fields too.
    fn fields(&self) -> Vec<Field>;

    /// Writes them at the start of an episode. All are zero before.
    fn start(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]);

    /// Changes them after each action, before observations, rewards and ends.
    fn update(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        let _ = (view, draw, values);
    }
}

/// A part of what an agent sees.
pub trait Observe<T: Real>: Send + Sync {
    /// Its numbers.
    fn fields(&self) -> Vec<Field>;

    /// Writes them.
    fn observe(&self, view: &View<'_, T>, values: &mut [T]);
}

/// A part of the reward of an agent. The task multiplies it with a weight.
pub trait Reward<T: Real>: Send + Sync {
    /// The reward for the last action.
    fn reward(&self, view: &View<'_, T>) -> T;
}

/// A reason to end an episode.
pub trait End<T: Real>: Send + Sync {
    /// Whether this agent ends the episode, for all agents of the environment.
    fn has_ended(&self, view: &View<'_, T>) -> bool;
}

/// Something that differs from one episode to the next.
pub trait Randomise<T: Real>: Send + Sync {
    /// Changes the state in which an episode begins, for all vehicles. It is that of the
    /// model, or what the terms before this one made of it.
    ///
    /// The result should be possible. If a mass is not, or a number is not finite, the first
    /// action ends the episode with the reason `not_finite`.
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>);

    /// Whether [`start`](Self::start) chooses control values, so that the episode begins with
    /// [the action for them](Action::start_from).
    fn sets_controls(&self) -> bool {
        false
    }

    /// Whether [`in_flight`](Self::in_flight) does anything. Every action takes a little
    /// longer then.
    fn acts_in_flight(&self) -> bool {
        false
    }

    /// Changes the state before each action, for example to let a motor fail. `actions_made`
    /// is zero before the first. `draw` gives the same numbers as at the start.
    fn in_flight(&self, setup: &Setup<T>, draw: &Draw, actions_made: u32, state: &mut State<T>) {
        let _ = (setup, draw, actions_made, state);
    }

    /// The most seconds that [`action_delay`](Self::action_delay) gives.
    fn most_action_delay(&self) -> f64 {
        0.0
    }

    /// How many seconds an action takes until it reaches the vehicle, in this episode. Those
    /// of all terms add up, and are rounded to whole engine steps. `draw` is that of the
    /// vehicle.
    fn action_delay(&self, draw: &Draw) -> f64 {
        let _ = draw;
        0.0
    }
}

/// Makes a term. It must read all its settings, also those that do not matter now.
pub type Make<T, D> = fn(&mut Settings, &Setup<T>) -> Result<Box<D>, EnvError>;

/// A kind of term that a task can name.
pub struct Entry<T, D: ?Sized> {
    /// Its name in a task.
    pub name: &'static str,
    /// What it does, in one sentence.
    pub summary: &'static str,
    /// Makes one.
    pub make: Make<T, D>,
}

impl<T, D: ?Sized> Debug for Entry<T, D> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.name, self.summary)
    }
}

/// All terms that a task can name. The default has those of this crate, and a caller can add
/// more to each list.
#[derive(Debug)]
pub struct Registry<T: Real> {
    /// What an action can mean.
    pub actions: Vec<Entry<T, dyn Action<T>>>,
    /// What a vehicle can be told.
    pub commands: Vec<Entry<T, dyn Command<T>>>,
    /// What can differ between episodes.
    pub random: Vec<Entry<T, dyn Randomise<T>>>,
    /// What an agent can see.
    pub observations: Vec<Entry<T, dyn Observe<T>>>,
    /// What an agent can be rewarded for.
    pub rewards: Vec<Entry<T, dyn Reward<T>>>,
    /// What can end an episode.
    pub ends: Vec<Entry<T, dyn End<T>>>,
    /// Terms that get whole batches, such as those written in Python.
    pub own: Vec<OwnTerm<T>>,
}

impl<T: Real> Default for Registry<T> {
    fn default() -> Self {
        Self {
            actions: terms::actions::list(),
            commands: terms::commands::list(),
            random: terms::random::list(),
            observations: terms::observations::list(),
            rewards: terms::rewards::list(),
            ends: terms::ends::list(),
            own: Vec::new(),
        }
    }
}
