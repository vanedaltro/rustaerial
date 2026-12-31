use std::ops::Range;

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::State;

use crate::{Setup, Touch, Vehicle};

/// What a term sees: one agent in one environment at one moment.
#[derive(Clone, Copy, Debug)]
pub struct View<'a, T> {
    /// What stays the same.
    pub setup: &'a Setup<T>,
    /// The state of the whole environment, with all vehicles.
    pub state: &'a State<T>,
    /// The number of the agent, which is that of its vehicle.
    pub agent: usize,
    /// How many actions this episode has had. One after the first.
    pub actions_made: u32,
    /// The present action of all agents, one after the other, within its limits.
    pub(crate) actions: &'a [T],
    /// The action before that.
    pub(crate) previous: &'a [T],
    /// The commands of all agents. Empty while commands are changed.
    pub(crate) commands: &'a [T],
    pub(crate) touches: &'a [Touch<T>],
}

impl<'a, T: Real> View<'a, T> {
    /// The same moment for another agent of this environment.
    #[must_use]
    pub fn of(self, agent: usize) -> Self {
        Self { agent, ..self }
    }

    /// What the agent flies.
    #[must_use]
    pub fn vehicle(&self) -> &'a Vehicle {
        &self.setup.vehicles[self.agent]
    }

    /// Where the vehicle is in the world.
    #[must_use]
    pub fn position(&self) -> Vec3<T> {
        vector(&self.state.positions, self.vehicle().positions)
    }

    /// Its attitude, which turns body axes into world axes.
    #[must_use]
    pub fn attitude(&self) -> Quat<T> {
        let start = self.vehicle().positions + 3;
        let q = &self.state.positions[start..start + 4];
        Quat::new(q[0], q[1], q[2], q[3])
    }

    /// Its velocity, in world axes.
    #[must_use]
    pub fn velocity(&self) -> Vec3<T> {
        vector(&self.state.velocities, self.vehicle().velocities)
    }

    /// How fast it turns, in body axes.
    #[must_use]
    pub fn turn_rate(&self) -> Vec3<T> {
        vector(&self.state.velocities, self.vehicle().velocities + 3)
    }

    /// Up as the vehicle sees it: its z axis, in world axes.
    #[must_use]
    pub fn up(&self) -> Vec3<T> {
        self.attitude().rotate(Vec3::new(T::ZERO, T::ZERO, T::ONE))
    }

    /// What the vehicle touched during the last action.
    #[must_use]
    pub fn touch(&self) -> Touch<T> {
        self.touches[self.agent]
    }

    /// What the agent does now.
    #[must_use]
    pub fn action(&self) -> &'a [T] {
        row(self.actions, self.agent, self.setup.vehicles.len())
    }

    /// What it did before that.
    #[must_use]
    pub fn previous_action(&self) -> &'a [T] {
        row(self.previous, self.agent, self.setup.vehicles.len())
    }

    /// The commands of the agent. A [`CommandPlace`](crate::CommandPlace) says where each is.
    #[must_use]
    pub fn commands(&self) -> &'a [T] {
        row(self.commands, self.agent, self.setup.vehicles.len())
    }

    /// Three of the commands, from [`Setup::position_command`].
    #[must_use]
    pub fn command_vector(&self, columns: &Range<usize>) -> Vec3<T> {
        vector(self.commands(), columns.start)
    }
}

fn vector<T: Real>(numbers: &[T], start: usize) -> Vec3<T> {
    Vec3::new(numbers[start], numbers[start + 1], numbers[start + 2])
}

fn row<T>(numbers: &[T], agent: usize, agents: usize) -> &[T] {
    let width = numbers.len() / agents;
    &numbers[agent * width..][..width]
}
