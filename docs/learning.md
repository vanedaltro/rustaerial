# Learning to fly

How to train a policy in Python: a first training, your own task, and what to know before you trust the result. You need no Rust, except to build the package, because there is no release yet.

## A first training

In a folder with this repository, with Python 3.11 or later:

```sh
python -m venv ~/rustaerial-venv && . ~/rustaerial-venv/bin/activate
pip install -r crates/rustaerial-python/tests/requirements.txt
maturin build --release -m crates/rustaerial-python/Cargo.toml -o wheels
pip install wheels/*.whl
python training/train.py training/hover.toml --seed 1 --out hover-1
```

On Linux and Windows, add `--extra-index-url https://download.pytorch.org/whl/cpu` to the second line. PyTorch is then much smaller.

This trains a network of two layers with 64 numbers each to hold a quadrotor at a point by the thrust of its four rotors, with the PPO of [Stable-Baselines3](https://stable-baselines3.readthedocs.io). Now and then it says how the policy does without the noise of the training. At the end the policy flies 1,000 other episodes. It succeeds in one if it is never further than 0.1 m from the target after the first two seconds.

To watch it while it learns, add `--watch`, and run `rustaerial tui --training` in another terminal of the same machine. It shows the returns, why episodes end, and how one of the environments flies. The training goes on as it would without, to the last bit. [The terminal app](terminal.md#watch-a-training) says more, also for programs of your own.

The settings, curves and policies of eight of the nine tasks are published, see [below](#the-published-policies). For `wind` there are the settings.

The folder `hover-1` has everything to repeat it:

| File | What it has |
|---|---|
| `settings.json` | The seed, the settings of the training, the task with every default written out, and the versions |
| `curve.csv` | What PPO reports while it learns, and `test/success`, `test/return` and `test/seconds` of the tests in between |
| `evaluation.json` | The 1,000 episodes: how many succeed, the parts of the reward, and why episodes ended |
| `policy.npz` | The network as plain numbers. `python training/evaluate.py hover-1` flies it again, and needs only NumPy |

The same seed and settings give the same training on the same machine with the same number of threads for PyTorch. The simulator itself gives the same with any number.

A settings file can also change how a task is taught, not what is tested:

| Setting | Meaning |
|---|---|
| `episodes` | In how many episodes the policy is judged at the end, 1,000 if not given |
| `most_log_std = [first, last]` | A limit for the noise of the actions, which falls evenly. PPO explores with noise, and a policy can come to need it |
| `[[lesson]]` | Changes the task for training only, until the part `until` of all steps is over. The next lesson follows, or the real task. In `lesson.random` one names a term and the settings of it that change |

[`training/train.py`](../training/train.py) is short and made to be changed. Its class `Environments` shows how the simulator meets a learning library: `rustaerial.Batch` has the arrays, and what remains is to copy them. Other libraries can use the environments of [Gymnasium and PettingZoo](../crates/rustaerial-python/README.md#gymnasium-and-pettingzoo).

## The published policies

With its published settings, each task was trained with three seeds, and `slung_load` and `grasp` with one. The settings are in [`training`](../training), and what came out in [`training/results`](../training/results). The table says how many of 1,000 episodes succeed that training had not seen, flown without noise. The first number is for the episodes by which we also chose the settings, the second for 1,000 fresh ones, which were flown once after everything was settled. For all but `hover`, whose settings are older, what a success is and the goal were written down before the first training. They did not change afterwards, but some rewards and settings did, see [below](#what-it-took).

**One of the three seeds of `landing` misses its goal**, with both sets of episodes, **and `grasp` has not been learned**: its policy never lifts the box. It is published as it came out.

| Task | An episode succeeds if the drone is, or has | Goal | Seed 1 | Seed 2 | Seed 3 |
|---|---|---|---|---|---|
| `hover` | within 0.1 m of the point at every moment from 2 s to the end, at 5 s | 95 % | 100.0 / 100.0 % | 100.0 / 100.0 % | 100.0 / 100.0 % |
| `trajectory` | within 0.3 m of the moving point at every moment from 2 s to the end, at 10 s | 90 % | 98.0 / 98.6 % | 99.4 / 99.2 % | 96.4 / 97.5 % |
| `race` | 12 gates or more in the right order in 15 s, and no crash | 90 % | 95.8 / 98.2 % | 92.3 / 94.0 % | 96.4 / 96.0 % |
| `landing` | stands on the place at every moment from 5 s to the end, at 8 s, and never met the ground with more than 1 m/s | 90 % | 97.2 / 97.1 % | 96.4 / 96.7 % | **89.8 / 89.2 %** |
| `motor_failure` | within 0.5 m of the point at every moment from 2 s to the end, at 8 s, also while a rotor fails | 90 % | 100.0 / 100.0 % | 99.3 / 98.9 % | 99.8 / 99.7 % |
| `slung_load` | the load within 0.1 m of its place at every moment from 5 s to the end, at 8 s | 90 % | 100.0 / 99.6 % | not trained | not trained |
| `grasp` | the box within 0.1 m of its place in the air at every moment from 6 s to the end, at 8 s | 90 % | **0.0 / 0.0 %** | not trained | not trained |
| `formation` | all 32 drones within 0.2 m of their places at every moment from 5 s to the end, at 8 s, and no two touched | 90 % | 99.0 / 100.0 % | 100.0 / 100.0 % | 99.0 / 100.0 % |

An episode of `formation` has 32 drones and succeeds only if all of them do, so it was judged by 100 episodes, not 1,000. One of them is a whole percent there.

One command flies all of them again and compares. It needs only NumPy and the package:

```sh
python training/evaluate.py --check training/results/*/*
```

The numbers are from an Apple M2. On another kind of processor, add `--other-processor`. It rounds differently, and in a race this grows until the flight is another one: commands that we changed by one part in ten million ended about 40 of 1,000 races differently. So there the results may differ by as much as those of 1,000 other episodes would. On Linux and Windows with x86 processors, the largest difference so far was 1.6 points, for `race`.

The policy is always the one at the end of the training, not the best one on the way. No seed was left out. The fresh episodes are those of `--seed 58204000`. They remove the luck of choosing by the first ones, but not that of the training: with other seeds, the same settings can give better or worse policies.

This matters most for `landing`, which depends strongly on the seed. We tried twelve variants of its rewards and settings with the present controller, and looked at the published episodes each time. In the eight that were trained to the end, single seeds reached 72 to 98 %, and in none did all of them reach 90 %. What we publish is one of these, not a recipe that works reliably. We stopped there instead of going on until three seeds pass, which would only have found luck. It is an open point. [Benchmarks](benchmarks.md#trainings) has the time, the load of the machine and the attempts that failed.

### How they fly

Rewards can hide a policy that cheats, so we looked at the flights as well:

- **Hover** stays within 7 cm after 2 s, and typically within 2 to 3 cm. The four commands never rest: between two actions they change by 0.08 to 0.14 on average, and by up to 0.9.
- **Trajectory** is typically 3 to 4 cm from the point. Nearly all failures are at more than 2 m/s, where 88 to 98 % succeed.
- **Race** goes through the gates in the right order in every episode, in one direction, with a round of four gates in about 3 s and up to 11 m/s. It typically passes 20 to 22 gates in 15 s. More than half of the crashes are at one of the first three gates, before the drone has found its rhythm. We also compared the place of the rotors with that of the bars at every action: in no successful episode does one touch the other. The commands jump a lot, by up to 0.72 between two actions on average, because nothing in this task costs that. A real drone would not like it.
- **Landing** first touches the ground after about 1.7 s, typically at 0.4 to 0.6 m/s, and has stood for half a second after 2.5 to 2.7 s. Of the failures, a third to two thirds end outside of the 0.3 m, typically by 3 cm. Most of the others touch the ground but do not rest, or moved once more. 1 to 10 of 1,000 meet it with more than 1 m/s.
- **Motor failure** holds its place when a rotor stops, typically never further than 7 to 12 cm away after 2 s. It then turns slowly about the vertical, as the task allows.
- **Slung load** holds the load typically 4 cm from its place after 5 s, and in 99 % of the moments within 7 cm.
- **Formation** holds its places typically within 2 cm after 5 s, and in 99 % of the moments within 4 cm. Of the two failures among the first episodes, one was two drones that touched, and in the other a drone was further than 0.2 m away.
- **Grasp** flies to the box, and then stands on the ground beside it, in 96 % of the episodes. It gets the reward for touching something there, and never lifts the box. So this reward has to change: it must tell the box from the ground. A simple controller earns half as much again by lifting it.

A policy can also live from the errors of a simulation. `evaluate.py --precise` flies the same episodes in 64 bit with Runge-Kutta 4 and steps of 0.5 ms instead of Euler's method and 2 ms. The success of each policy changes by at most 1.3 points, up or down. `grasp` was not flown in this way. Contact is calculated in the same way in both, so this does not say how real a landing is.

### What it took

- **A way out that costs nothing will be found.** In the first version of `race`, a crash cost 10 but leaving the box cost nothing. Policies learned to fly through one gate and away. Now both cost the same.
- **Look at the horizon.** At 100 actions in a second, `gamma = 0.99` looks 1 s ahead. In the race that is about the time from one gate to the next, too short to care for what comes after. With 0.997, one seed learned to race.
- **Teach the slow version first.** The other two seeds still rushed to the second gate and crashed. With thicker air for the first part of the training, which slows the drone, all three learned it. Landing needs no lesson, but motor failure does: with rotors that lose only a part of their thrust first, the policy went from surviving no failure to nearly all.
- **Give the hard part more episodes.** Most crashes of the race came in the first seconds. Training with episodes of 5 s instead of 15 s raised the success of one seed from 82 to 99 %.
- **Check that the simulator notices what you forbid.** The first drone of the race had a shape only for its body. Policies saved way by flying their rotors through the bars, in up to 97 % of the episodes that counted as a success, and nothing told us. With shapes for the rotors the gates are narrower, and the training needed half as many steps again.
- **Look at your controllers when learning becomes worse.** For a while the loop for the heading answered to every change of thrust. Step responses of one axis alone looked better than before, but `trajectory` fell from 99 to 75 % with two of three seeds.
- **Pay for the first step to what is rare, and for rest.** Standing counts only after half a second, so one policy hovered a centimetre above the place for ever. A reward for touching the ground led it down. Others stood and rocked on an edge until steering cost something.
- **Test without noise.** Noise in the thrust lifts a drone a little, because the range above hovering is larger than the one below, and because rotors gain thrust faster than they lose it. A policy learns to count on it. So the noise has to be small at the end.
- **Let commands rest when many numbers jump.** With 50 velocities in a second, the noise of the training made drones climb at many metres per second. `grasp` and `formation` act ten times in a second and begin with less noise.
- **One bad drone must not end the lesson of all.** In the first versions of `formation`, drones flew fast and began far from their places, so two of the 32 touched after about a second, and nobody learned what comes later. Slower flight and a wide `closeness` beside the narrow ones solved it.
- **A reward for touching must say what to touch.** In `landing` it led policies to the ground. In `grasp` it did too, and there the ground is the wrong place.
- **Say in the reward what counts.** A wide `closeness` hardly tells 5 cm from the middle. A narrow one beside it helped in hover and landing, and a wide one beside the narrow one helped in motor failure.

## Your own task

A task is a file in TOML or JSON, or a dictionary in Python. Nine come with the package: `hover`, [`wind`](#wind-in-training), `trajectory`, `race`, `landing`, `motor_failure`, `slung_load`, `grasp` (not solved by a policy yet) and `formation`. Each file in [`examples`](../examples) says how a policy could cheat, and why that does not pay.

```python
import numpy as np
import rustaerial

task = rustaerial.load_task("hover")
task["action"] = "velocity"
task["time_limit"] = 8
task["random"] += [
    {"term": "mass", "factor": [0.8, 1.2]},
    {"term": "wind", "speed": [0, 3]},
]

# A reward of your own. It gets all environments at once, as arrays [envs, agents, numbers].
def is_near(inputs):
    return np.linalg.norm(inputs["target_offset"], axis=-1) < 0.1

task["reward"].append({"term": "near", "weight": 0.5})
near = rustaerial.RewardTerm("near", is_near, inputs=["target_offset"])

batch = rustaerial.Batch(task, envs=64, terms=[near])
for _ in range(100):
    batch.step(np.zeros(batch.actions.shape))
print(batch.reward_names, batch.returns.mean())
```

`batch.task` is the task with every setting, also those you did not give. `batch.observation_fields` says what each number is and its unit. A wrong setting is an error that names it and what would be right.

To train a task of your own with `train.py`, copy `training/hover.toml` and write the path of your file at `task`. The program does not take terms written in Python; give them to `Batch` in its class `Environments`.

### The settings of a task

| Setting | Meaning |
|---|---|
| `model` | The model file, relative to the file of the task |
| `timestep`, `integrator` | Those of the model if not given. `integrator = "euler"` is 2.5 times as fast as `rk4` |
| `contact` | `off`, `detect` or `solve`; that of the model if not given. `detect` notices a touch but no force acts, which is enough if a touch ends the episode |
| `sensors` | `false` leaves the sensors of the model out. A step is then up to twice as fast, but no term can show one |
| `steps_per_action`, `time_limit` | How many engine steps an action lasts, at most 10,000, and how many seconds an episode |
| `vehicles` | The bodies that the policy flies, one for each agent. All that fly freely if not given |
| `action` | One term, see below |
| `command`, `random`, `observation`, `reward`, `end` | Lists of terms, each a name or a table with `term` and its settings |

All observations can have a `scale`, and a `history` of so many values.

| List | Terms |
|---|---|
| `command` | `position`, `trajectory`, `gates`, `landing`, `body`, `formation` |
| `observation` | `target_offset`, `targets_ahead`, `gates`, `position`, `attitude`, `velocity`, `velocity_offset`, `turn_rate`, `last_action`, `touching`, `others`, `nearest`, `sensor`, `rotor_health` |
| `reward` | `closeness`, `velocity_match`, `upright`, `alive`, `turning`, `speed`, `action_change`, `effort`, `touching`, `outside`, `impact`, `gate_passed`, `gate_progress`, `landed`, `crowding` |
| `end` | `too_far`, `outside`, `tilted`, `touching`, `impact`, `gate_missed`, `landed` |

## What an action means

All numbers of an action are from -1 to 1.

| Level | Numbers | Good for |
|---|---|---|
| `motor` | One for each actuator, from its least to its greatest control value | Everything that the vehicle can do. The hardest to learn |
| `rates` | Thrust, and the turn rate about each body axis | Racing and other fast flight; what most real flight controllers accept |
| `attitude` | Thrust, roll, pitch, and how fast the heading changes | Calm flight |
| `velocity` | The velocity in world axes, and how fast the heading changes | Finding ways, when flying itself is not the question |
| `position` | A place in a box, and the heading | The same, more slowly |
| `properties` | One for each name of an aircraft in `names`, from `low` to `high` | Aircraft with the elements of JSBSim |

All but `motor` and `properties` use controllers inside the engine. Their gains follow from the mass, the inertia and the rotors of the model, so another drone needs no tuning. Drones with [tilted rotors](model-format.md#controllers) can turn more slowly about z. A thrust of 0 carries the vehicle. `batch.task["action"]` shows gains and limits, and each can be set.

In `velocity` and `position`, `tools = true` adds a number for each actuator that is not part of the flight, such as an arm or a suction cup, from its least to its greatest control value.

`properties` sets numbers of an [aircraft of JSBSim](jsbsim-aircraft.md). With commands such as `fcs/elevator-cmd-norm` in `names`, a policy is the pilot of its control system. It can also take the place of one channel, while all others go on: `off` has the switches of what it replaces.

```python
import numpy as np
import rustaerial

task = {
    "model": str(rustaerial.example("aircraft/courier/courier.xml")),
    "action": {
        "term": "properties",
        "names": ["fcs/elevator-pos-rad"],
        "off": ["hold/pitch-is-on"],
        "low": -0.4,
        "high": 0.4,
    },
    "random": [
        {"term": "start_place", "places": [[0, 0, 120, 30]]},
        {"term": "start_speed", "speed": [13, 15]},
    ],
    "observation": ["attitude", "velocity", "turn_rate"],
    "time_limit": 20,
}
batch = rustaerial.Batch(task, envs=8)
for _ in range(50):
    batch.step(np.zeros(batch.actions.shape))
```

## Carry and fly together

Three tasks are about more than one drone alone in the air. [Ropes, grippers and loads](manipulation.md) says how to build such models.

| Task | What the policy gets and does |
|---|---|
| `slung_load` | The way of the load to its place, and where it hangs. Gives velocities |
| `grasp` | The way to the box and the way of the box to its place, and whether the drone touches something. Gives velocities, and how hard the cup pulls |
| `formation` | Each of 32 drones gets the way to its own place in the grid and where its four nearest neighbours are. Each gives its own velocity and has its own reward |

These settings are made for them, and work in your own tasks too:

- The command `body` is the place of a body, with an `offset`, so that a drone can find a box that moves. The command `formation` gives each agent a place in a grid that moves and turns.
- `body` in `target_offset`, `closeness`, `speed` and `too_far` looks at that body instead of the vehicle. `spread` in `position` draws another place in every episode.
- `nearest` shows the `count` nearest other vehicles, the nearest first. `crowding` counts how far others are inside of a `distance`.

An environment with several vehicles is over for all at once. `train.py` lets each vehicle learn as if it were an environment of its own, and all share one policy. An episode then succeeds only if it does for every vehicle.

## What differs between episodes

A policy that has seen one drone in still air flies only that one. The terms in `random` draw new values for every episode:

| Terms | What they change |
|---|---|
| `start_place`, `start_position`, `start_attitude`, `start_motion`, `start_speed` | How the episode begins. `start_speed` is forward, for aircraft with wings |
| `start_trim` | The episode begins in a [steady flight](trim.md#episodes-that-begin-in-a-steady-flight), such as a cruise, a climb or a turn |
| `mass`, `inertia`, `center_of_mass` | The body |
| `motor`, `battery`, `rotor_failure` | The drive |
| `air`, `wind`, `turbulence`, `gust`, `weather` | The air, see [below](#wind-in-training). A `wind` stays the same during an episode |
| `sensor_bias`, `sensor_delay`, `action_delay` | What the policy sees, and when its action arrives |

A value is a number, `[low, high]`, or `{ mean = 1, deviation = 0.1, limits = [0.7, 1.3] }`. What is drawn depends on the seed, the environment and the number of its episode, and on nothing else: not on threads, nor on how long other episodes were.

## Wind in training

```python
import rustaerial

task = rustaerial.load_task("hover")
task["random"] += [
    {"term": "wind", "speed": [0, 12]},
    {"term": "turbulence", "wind_speed": [0, 12]},
    {"term": "gust", "speed": [0, 8], "time": [1, 4], "rise": [0.2, 0.5]},
    {"term": "weather", "temperature_offset": [-15, 20]},
]
batch = rustaerial.Batch(task, envs=64)
```

| Term | Settings, with what they are if not given |
|---|---|
| `wind` | `speed`, from any side, and `climb = 0` |
| `turbulence` | `wind_speed = [0, 8]`, the wind near the ground that makes it, and `severity = 3`, from 0 to 7, which counts above 600 m. It rolls a drone that hovers only together with `wind`, see [the guide](wind.md#how-far-to-trust-it). A model with `culp` is refused, because that has no such settings |
| `gust` | `speed = [0, 5]` from any side, `climb = 0`, its `time` in the episode `[0, 5]`, `rise` and `fall = [0.2, 1]`, `hold = [0, 1]`. `number` says which gust of the model it is, so several terms make several gusts |
| `weather` | `temperature_offset = [-15, 20]` K and `sea_level_pressure = [98000, 104000]` Pa. Then the density also follows the altitude |

The model needs none of these parts; what it has already, such as the kind of turbulence, stays. [Wind and weather](wind.md) says what the models are good for and what they cost in every step. The policy does not see the wind. It can have a `sensor` for that, or a `history`.

The task `wind` is `hover` with the first three of these. To train it: `python training/train.py training/wind.toml --seed 1 --out wind-1`. We did this once, in 5.5 minutes on a busy Apple M2. With 1,000 episodes that training had not seen, and 1,000 more, this many succeed, which means within 0.1 m of the point from 2 s to the end:

| Policy | In the wind | In still air |
|---|---|---|
| Trained in the wind, seed 1 | 94.6 / 95.1 % | 100.0 / 100.0 % |
| The published `hover`, seed 1 | 80.6 / 80.7 % | 100.0 / 100.0 % |
| The published `hover`, seed 2 | 67.3 / 65.8 % | 100.0 / 100.0 % |
| The published `hover`, seed 3 | 76.0 / 76.2 % | 100.0 / 100.0 % |

One seed says little about the next one. Much weaker wind would show no difference: this drone has little drag, and with a steady wind, turbulence and gusts of up to 5, 8 and 4 m/s the policies from still air succeed in 99.9 to 100 %.

## When an episode is over

`ended` means that a term in `end` was true. What would come after has no value. `timed_out` means only that the time was up, and the episode could have gone on. Learning has to treat them differently: after a time limit it adds what it expects from `final_observations`. The two are never both true.

`Batch` begins the next episode in the same step. `observations` then has the first of the new episode, and `final_observations` the last of the old one. The vector environment of Gymnasium begins it in the step after, as Gymnasium's own do; leave that step out when you learn. `autoreset` chooses, and with `"disabled"` you call `reset_some`.

If the numbers of an environment are no longer finite, it ends with the reason `not_finite` and begins again. If already the first observation of an episode is not, the next step ends it. The others go on. `batch.reasons` and `batch.reason_names` say why each episode was over. Look at them first when a policy does not learn.

## Known limits

- The controllers use the true state of the vehicle, not its sensors. A policy sees sensors only if the task has the observation `sensor`.
- The controllers reach a turn rate about x or y within 5 % after 0.2 s, for every command that the default settings allow, and hardly overshoot. With drones that differ widely from the model, all are within 13 % then, and within 5 % after 0.5 s. The fastest turns also disturb the other axis for a moment, by up to 0.8 rad/s.
- About z the rotors have little torque. The fastest turn that the settings allow takes the example quadrotor about 0.35 s and the hexarotor about 0.5 s to within 5 %, without overshoot. With little thrust the rotors have less torque still: it takes longer, and small turns overshoot.
- Rotors gain thrust faster than they lose it, because the air alone slows them down. So a drone climbs when the commands jump all the time: in `rates` with noise of 0.15 by about 2 m/s in each second.
- A thrust of 0 in `rates` and `attitude` carries the drone of the model in the air of the model. With another mass or battery it sinks or climbs; the policy, or `velocity`, has to correct that.
- Only the drone of `race` has shapes for its rotors. That of the other tasks has one for its body, so a rotor could pass through something beside it. In `formation` the shape is a ball around the whole drone. There is no downwash yet: a drone below another one flies as in still air, and so does a load below its drone.
- `sensor_delay` can shorten the delay in the model, not lengthen it. So write the longest into the model.
- Until its first measurement, a sensor shows the true value without errors. A barometer does not notice another `density` of `air`.
- The `inputs` of a term written in Python cannot have `history` or `scale`. Its function runs on one thread, and makes a step as slow as itself.
- When other programs keep the processor busy, a small batch can be slower with all threads than with one, because every step waits for the last thread. Give `threads` (`--threads` of `train.py`) fewer than there are cores.
- A function that refers to its own batch keeps both in memory for ever.
- [The desktop app](viewer.md) shows models and recordings, but not a policy while it flies; [the terminal app](terminal.md) shows one while it learns. Observations have no pictures of cameras. There is no GPU yet. [The roadmap](../ROADMAP.md) says when.

[Benchmarks](benchmarks.md#learning-environments) says how many steps these environments make in a second.
