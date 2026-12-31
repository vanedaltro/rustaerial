//! What a batch keeps for each environment besides the states of the engine: flat arrays with
//! one row for each environment, so that threads can work on different rows.

/// One array.
#[derive(Clone, Debug)]
pub(crate) struct Table<X> {
    pub numbers: Vec<X>,
    /// The length of a row.
    pub width: usize,
}

impl<X> Default for Table<X> {
    fn default() -> Self {
        Self { numbers: Vec::new(), width: 0 }
    }
}

impl<X: Clone + Default> Table<X> {
    /// `None` when there is no memory.
    fn new(envs: usize, width: usize) -> Option<Self> {
        let length = envs.checked_mul(width)?;
        let mut numbers = Vec::new();
        numbers.try_reserve_exact(length).ok()?;
        numbers.resize(length, X::default());
        Some(Self { numbers, width })
    }
}

/// Some rows of a [`Table`].
pub(crate) struct Rows<'a, X> {
    numbers: &'a mut [X],
    width: usize,
}

impl<'a, X> Rows<'a, X> {
    /// Takes the first rows away.
    pub fn take(&mut self, rows: usize) -> &'a mut [X] {
        self.numbers.split_off_mut(..rows * self.width).unwrap_or_default()
    }
}

/// The numbers in the rows for each environment.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sizes {
    pub agents: usize,
    pub actions: usize,
    pub commands: usize,
    pub memory: usize,
    pub observations: usize,
    pub rewards: usize,
    pub ends: usize,
    pub inputs: usize,
    /// The numbers that observations remember.
    pub past: usize,
    /// How many earlier actions are kept, because they can arrive late.
    pub late: usize,
}

macro_rules! tables {
    ($sizes:ident: $($(#[$doc:meta])* $name:ident: $type:ty, $width:expr;)*) => {
        /// All arrays.
        #[derive(Clone, Debug)]
        pub(crate) struct Tables<T> {
            $($(#[$doc])* pub $name: Table<$type>,)*
        }

        impl<T> Default for Tables<T> {
            fn default() -> Self {
                Self { $($name: Table::default(),)* }
            }
        }

        /// Some rows of all arrays.
        pub(crate) struct TableRows<'a, T> {
            $($name: Rows<'a, $type>,)*
        }

        /// One row of each array.
        pub(crate) struct Row<'a, T> {
            $(pub $name: &'a mut [$type],)*
        }

        impl<T: Clone + Default> Tables<T> {
            /// `None` when there is no memory.
            pub fn new(envs: usize, $sizes: &Sizes) -> Option<Self> {
                Some(Self { $($name: Table::new(envs, $width)?,)* })
            }

            /// Copies all numbers, each to the place where it was. Returns whether the sizes
            /// are the same; nothing is copied otherwise.
            pub fn copy_from(&mut self, other: &Self) -> bool {
                let is_same = $(self.$name.width == other.$name.width
                    && self.$name.numbers.len() == other.$name.numbers.len())&&*;
                if is_same {
                    $(self.$name.numbers.clone_from_slice(&other.$name.numbers);)*
                }
                is_same
            }
        }

        impl<T> Tables<T> {
            pub fn rows(&mut self) -> TableRows<'_, T> {
                TableRows {
                    $($name: Rows {
                        numbers: &mut self.$name.numbers,
                        width: self.$name.width,
                    },)*
                }
            }
        }

        impl<'a, T> TableRows<'a, T> {
            /// The first rows, and those after them.
            pub fn split_at(mut self, envs: usize) -> (Self, Self) {
                let first = Self {
                    $($name: Rows { numbers: self.$name.take(envs), width: self.$name.width },)*
                };
                (first, self)
            }

            /// Takes the next row away.
            pub fn next_row(&mut self) -> Row<'a, T> {
                Row { $($name: self.$name.take(1),)* }
            }
        }
    };
}

tables! { sizes:
    /// What the caller wants the agents to do.
    actions: T, sizes.agents * sizes.actions;

    // The episode that runs.
    /// The seed.
    seeds: u64, 1;
    /// The number of the episode since the environment got its seed.
    episodes: u64, 1;
    /// How many actions it has had.
    actions_made: u32, 1;
    /// A [`Status`](crate::episode::Status).
    status: crate::episode::Status, 1;
    /// The last action, within its limits.
    applied: T, sizes.agents * sizes.actions;
    /// The one before.
    previous: T, sizes.agents * sizes.actions;
    commands: T, sizes.agents * sizes.commands;
    /// What the action term remembers.
    memory: T, sizes.agents * sizes.memory;
    /// For each agent, how many engine steps its actions take to arrive.
    delays: u32, sizes.agents;
    /// The earlier actions of all agents, the last ones first.
    late: T, sizes.agents * sizes.actions * sizes.late;
    /// Earlier observations.
    past: T, sizes.agents * sizes.past;
    /// What each agent touched during the last action, as [`Touch`](crate::Touch) has it.
    touches: crate::Touch<T>, sizes.agents;
    /// The sum of all rewards.
    returns: T, sizes.agents;
    /// The same for each reward term.
    term_returns: T, sizes.agents * sizes.rewards;

    // The result of the last call.
    observations: T, sizes.agents * sizes.observations;
    final_observations: T, sizes.agents * sizes.observations;
    rewards: T, sizes.agents;
    term_rewards: T, sizes.agents * sizes.rewards;
    /// Which agents each end term has caught.
    term_ends: bool, sizes.agents * sizes.ends;
    ended: bool, 1;
    timed_out: bool, 1;
    reasons: u32, 1;
    started: bool, 1;
    /// The sums and the length of the last episode that was over.
    final_returns: T, sizes.agents;
    final_term_returns: T, sizes.agents * sizes.rewards;
    final_lengths: u32, 1;
    /// What own terms asked for.
    inputs: T, sizes.agents * sizes.inputs;
}
