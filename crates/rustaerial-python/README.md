# rustaerial for Python

A simulator for robots that fly, for reinforcement learning. It needs NumPy, and nothing else unless you want it.

There is no release yet. To build a wheel from the repository you need Rust, and to install that wheel you do not:

```sh
pip install maturin==1.17.3
maturin build --release -m crates/rustaerial-python/Cargo.toml -o wheels
pip install "wheels/<the file>.whl[gymnasium,pettingzoo]"
```

One wheel fits all versions of Python from 3.11 on, except those without the global lock.

## A model alone

```python
import matplotlib.pyplot as plt
import rustaerial

drone = rustaerial.Simulation(rustaerial.example("quadrotor.xml"), {"actuator/*/control": 3.0})
times, heights = [], []
for _ in range(200):
    times.append(drone.step(5).time)
    heights.append(drone["body/chassis/position/z"])
plt.plot(times, heights)
plt.show()
```

`drone.search("battery")` finds the names of values, and `drone.start_recording("flight.csv", hertz=100)` writes them into a file. Names, units and rules are those of the command line.

`drone.trim({"speed": 8})` finds a steady flight and the controls for it, `drone.sweep` those over a grid, and `drone.linearize` the linear model around one. [Steady flight and linear models](https://github.com/vanedaltro/rustaerial/blob/main/docs/trim.md) has examples.

## Many learning environments

```python
batch = rustaerial.Batch("hover", envs=1024)
for _ in range(100):
    batch.step(policy(batch.observations))
    learn(batch.rewards, batch.ended, batch.timed_out)
```

A task is the name of one that comes with the package (`rustaerial.tasks()`), a TOML or JSON file, or a dictionary. `rustaerial.load_task("hover")` gives one to change. [Learning to fly](https://github.com/vanedaltro/rustaerial/blob/main/docs/learning.md) explains tasks and trains a first policy.

**The arrays are shared with the simulator.**

- They stay the same objects, and every `step`, `reset`, `reset_some` and `restore` overwrites them. Only `actions` stays as you wrote it, except after `restore`. Copy what you want to keep.
- `torch.from_dlpack(batch.observations)` is a tensor on the same memory. `torch.from_numpy` works too, but warns once that the array is read-only.
- Only `actions` and `commands` are for writing; to NumPy all others are read-only. PyTorch does not know that mark. If you write to another array through a tensor, you change what you see until the next call, but nothing in the simulator. Writing into `batch.actions` and calling `step()` saves the copy that `step(actions)` makes.
- An array keeps its memory, also when the batch is gone.
- Other Python threads run during a step. If they use the arrays then, they find some numbers from before the step and some from after it. A second `step` at the same time is refused.
- Threads do not survive `os.fork`. In the new process, a batch or simulation from before says so when it is used, and can be dropped. Make a new one there, or start processes with `spawn`.

`ended` and `timed_out` are never both true. After a time limit the episode could have gone on, so learning has to estimate what would have come from `final_observations`.

## Gymnasium and PettingZoo

```python
import gymnasium
import rustaerial.gymnasium  # registers the tasks

env = gymnasium.make("rustaerial/Hover-v0")
envs = gymnasium.make_vec("rustaerial/Hover-v0", num_envs=1024)
```

- The vector environment begins the next episode in the step after the end (`AutoresetMode.NEXT_STEP`), as those of Gymnasium do and as its wrappers for observations need. That step ignores the action and has no reward, so leave it out when learning. `autoreset_mode="SameStep"` wastes no step and puts the last observation into `infos["final_obs"]`. `"Disabled"` waits for `reset(options={"reset_mask": ...})`. The mode is in `envs.metadata["autoreset_mode"]`.
- It returns copies, so that two observations in a row can be compared. `copy=False` gives the shared arrays.
- `rustaerial.pettingzoo` has the same tasks with one agent for each vehicle: `pettingzoo.make("parallel", "rustaerial/Hover-v0")`. An episode is over for all agents at once, and `infos[agent]["caught"]` says who caused it. Tasks with several vehicles work only here and in `Batch`.

## Watching a training

```python
broadcast = rustaerial.Broadcast("hover, seed 1")
broadcast.show(batch)
```

From then on, `rustaerial tui --training` shows this training in another terminal of the same machine: steps in a second, returns, how long episodes are and why they end, and one environment as it flies.

- Nothing is open to others unless you make a `Broadcast`. It is a local socket that only your own user can open, not a network port.
- It only reads. Results are the same to the last bit, and whoever watches, stops reading or crashes does not hold up the training.
- If the training goes on with another `Batch`, call `show` again. With `rustaerial.gymnasium`, the batch is `env.unwrapped.batch`.

## Rewards, observations and ends in Python

[`examples/own_reward.py`](https://github.com/vanedaltro/rustaerial/blob/main/crates/rustaerial-python/examples/own_reward.py) has a complete one. The function gets all environments at once, as arrays [envs, agents, numbers], and is called once for each step:

```python
near = rustaerial.RewardTerm("near", is_near, inputs=["target_offset"])
batch = rustaerial.Batch(task, envs=16, terms=[near])
```

What a function raises is the `__cause__` of the `EngineError` from `step`; the batch then needs a `reset`. A function that itself refers to its batch keeps both in memory for ever.

## Mistakes

All exceptions are a `rustaerial.Error` and also one of Python's own: `ModelError`, `TaskError` and `RequestError` are a `ValueError`, `UnknownValueError` a `KeyError`, `RecordingError` an `OSError`, and `EngineError` a `RuntimeError`. What a model file has and the simulator ignores gives a `SimulationWarning`.
