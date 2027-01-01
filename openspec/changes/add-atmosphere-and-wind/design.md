# Design

## Context

JSBSim offers five turbulence settings, a cosine gust and downburst cells. It applies one wind to the whole aircraft. For a VTOL near a building, the wind differs between the rotors.

## Goals / Non-Goals

**Goals:**

- Published turbulence spectra, repeatable for each copy.

**Non-Goals:**

- Computing air flow around buildings; results from other programs can be read.

## Decisions

- **Wind is a function of position and time.** Uniform wind is the simple case and costs nothing extra.
- **Dryden turbulence by the military specification is the default,** with JSBSim's other models available by their numbers.
- **Von Kármán turbulence as an addition,** approximated by filters.
- **Turbulence for hovering uses the wind speed instead of the airspeed,** because the usual filters stop working at zero airspeed.
- **Wind files are a regular grid in space, optionally over time.**

### How the air is stored and computed

- **One function gives the air.** `rustaerial_flight::air_at(input, body, position)` returns the velocity with all wind, the turning by turbulence, and temperature, pressure, density, speed of sound and viscosity. Rotors, drag areas, MuJoCo's simple fluid, aircraft, airspeed sensors and barometers use the same code through `Flow`, which adds up the steady wind once for several places. The time is that of the state, also within a step.
- **The description is `ModelBuilder::air`, the compiled data `Model::air()`.** Both have one part for each topic: profile, atmosphere, turbulence, gusts, downbursts, fields. Compiled parts are plain numbers, and places in two flat lists, one in the model for grids and one in the state. There are no boxes and no functions, so a GPU can read them.
- **The steady wind stays where it was:** the option of the model and `air/added_wind` of the copy. A profile only multiplies it by a factor for the height, so everything that sets the wind also works with a profile: files with initial conditions, the named values, and the term `wind` of environments. A `<wind>` with a velocity writes it into the option.
- **Uniform wind is a flag that is found while building.** If it is set, the old sum is used as it is, and the results are the same to the last bit. Without `<atmosphere>` the density is the old constant, also to the last bit.
- **Each copy has `State::air`,** a list whose size follows from the parts of the air, so it is empty for a model without them. Each part first has what a user may change, then what it remembers. `Plan::keep` gives out the places.
- **The list changes once in a step,** in `ForceStage::advance_air`, after everything was computed at its start. All parts of a step of Runge and Kutta see the same turbulence, as in JSBSim. A step that fails leaves the list as it was. The workspace has the memory for it, so a step allocates nothing.
- **Random numbers come from stream 250** (`AIR_STREAM`) of `State::random`. They depend on the seed, the copy and the step, and not on threads or on how copies are grouped.
- **Each vehicle has turbulence of its own.** A vehicle is a child of the world with all that hangs on it, if something in it can move. Copies differ by their key. Two vehicles in one world feel different turbulence even when they fly side by side, and a load on a rope is a vehicle of its own.
- **An `<atmosphere>` is asked for.** Rotors and drag areas had one density so far, and a model must not change because of an update. A commanded thrust still means that of a rotor in `air/density`, as it is with the density factor of a copy.
- **The ground is at z = 0** for profiles, as it is for aircraft.

### Weather, downbursts and wind fields

- **A day differs by two offsets, a pressure and a share of vapour,** the same four things as in JSBSim, in `State::air` of each copy. The gradient of the temperature is an offset at sea level that fades to nothing at 91 km. The gradient of the pressure over the height follows from the temperature, so what can be given is the horizontal one, in Pa per metre. It is a number of the model, and makes no wind.
- **On a standard day the standard code runs,** found by comparing the four numbers, so the results are the same to the last bit. Other days have one formula for layers with and without a gradient. At 1,000 m it is within 1e-5 of JSBSim. From -4 to 80 km it is within 5e-5 on days that are up to 60 K too cold, and within 7e-5 on colder ones. The cause is one number: JSBSim has 28.9645 for the molecular weight of air and the standard 28.9644. The test takes it into account, and then allows 1e-8 for the pressure and 2e-7 for the density.
- **Nearly saturated air can differ by 5e-4** from JSBSim if the pressure at sea level is low, because JSBSim limits new vapour by the pressure altitude. Here the limit is that at the real altitude, and no order of events matters.
- **Vapour does not change the pressure,** as in JSBSim. In truth, the pressure at 1,000 m would be larger by up to 0.3 percent in the most humid air.
- **The air forgets no vapour.** JSBSim lowers the mixing ratio for good when a flight passes cold air. Here the limit holds where the air is cold, and the order of a flight does not matter.
- **`humidity` in a file is relative humidity at the origin of the world,** because weather reports give that, and is turned into the share of vapour once.
- **Weather in a file outside of the limits is refused; a copy that is given one gets the nearest possible.** A randomised value must not stop a batch.
- **A lone aircraft of JSBSim has an `<atmosphere>`,** so the names `atmosphere/delta-T` and so on can be set as in JSBSim. This costs 0.6 percent of the instructions of a step of our sailplane.
- **`atmosphere/rho-sl-slugs_ft3` can differ by one last digit in 32 bit** from the constant that it was, because it follows the weather now. In 64 bit it is the same.
- **Downbursts are those of Oseguera and Bowles (NASA TM-100632, 1988).** JSBSim's cells have no effect in 1.3.3, so there is nothing to compare with. The tests use what the paper promises: the place and size of the strongest wind, and that no air gets lost. The height of the boundary layer is 0.08 of the outflow scale, so a single `height` describes both.
- **Wind files are text with one line for each place.** It can be written by hand, by a spreadsheet and by any program, and needs no new dependency. NetCDF and VTK would each bring a large one. Distances may be 2 % off, because files have rounded numbers.
- **Fields have limits:** 2^22 places in all, and 16 fields. The reader asks for 250 bytes for each line before it takes them.

### Turbulence and gusts

- **The filters are exact for every step.** Each spectrum is a linear filter with two or three states. What a step keeps of them and the covariance of its noise are computed for the distance that was flown, so neither the strength nor the spectrum depends on the length of a step or on the airspeed. JSBSim has two approximations, as types 3 and 4; both numbers give the one filter here. Type 3 of JSBSim has a third more power in short waves across the path than the spectrum, and ours does not.
- **Turbulence has always been there.** The first step is as if it were infinitely long, so the strength is right from the beginning. In JSBSim the first seconds are calm.
- **Von Kármán is the published filter of third and second order,** scaled to a variance of one. It is within 6.2 % of the spectrum for wave numbers times length from 0.1 to 10.
- **For hovering, the speed of the pattern is the largest of three:** the airspeed, the wind at 6 m, and the strength of the turbulence. The last one is for turbulence high up without a wind at the ground. The specification of this change asks for the wind speed; only the strength does not depend on this rule.
- **The states of the filters are vectors in the world.** They are split along and across the level path in every step. A vehicle that turns around keeps the gust that it is in, and one that hovers and trembles has no jumps.
- **The height is that above z = 0.** JSBSim uses the altitude above the sea. The specification means the ground.
- **The turning shrinks with the airspeed** below the speed at which the pattern passes, and is zero in still air, where no direction of the path is known. So nothing jumps when a vehicle turns around. The guides say that a hovering drone needs a `<wind>` to be rolled.
- **The air turns by the slope of the gusts behind the vehicle,** with the filters of the specification for the span. Its front meets a gust first, and the signs of pitch and yaw follow from this. JSBSim's are the opposite. Every rotor and sensor gets the velocity of the turning air at its place, so a drone rolls in turbulence although it has no wing.
- **The roll has the spectrum of the specification.** JSBSim uses a formula for its strength that fits high up. At 300 ft ours is 0.73 of it, which is the ratio of the two formulas.
- **Culp's spikes decay with time and not with steps.** At 120 steps a second it is the same.
- **The names of turbulence and gusts need the element.** An aircraft file of JSBSim has no wind, and numbers for every vehicle cost time. So `atmosphere/turb-type` can only be set if the model has a `<turbulence>`; otherwise the names can only be read, and say what JSBSim says at its start: type 3 with a severity of 0.
- **The gusts are those of JSBSim,** with the same moments. That includes the end of a gust that somebody starts: a step that reaches beyond it has no gust, although a part of the gust is left. A gust that starts at a time has its closed form to the end, since it can begin within a step and would lose a part of its push at both ends. `GustMemory::CALLED` says which of the two it is. In addition they can start at a time, also within a step, can have the axes of the world, and there can be several. JSBSim's names mean the first. The flow for the axes is that of the start, not of the step before, and a rise of 0 s is allowed.
- **Tests do not depend on luck:** they have fixed seeds, and each limit is at least five standard errors, computed from the spectrum. The filters are also tested without random numbers, by their covariance.

### Aircraft in wind that differs along the wing

- **Tables know one place.** An aircraft of JSBSim has coefficients for the whole of it, so the wind at its centre of mass is the only velocity they can use. But they do say what a rotation does, and a wing whose left half is in rising air is like one that rolls. So the roll and yaw rates in `velocities/p-aero-rad_sec` and `r-aero-rad_sec` are less those of the air, which is how turbulence reaches such an aircraft too.
- **Four places along the span, and least squares.** They are the middles of four equal parts, at the height and station of the reference point. A linear change of the wind gives its slope exactly. More places would cost more in each part of a step and find narrower jets.
- **No pitch,** because the file does not say how far the tail is from the wing.
- **Turbulence has its own turning,** by its specification. Uniform wind and gusts have none, and for them nothing is asked.

### Wind in tasks, runs and pictures

- **The terms add what a model lacks.** A task with the term `turbulence` or `gust` works with every vehicle, without a copy of its file. What the model has stays as it is.
- **The term `turbulence` refuses a model with `culp`,** whose strength depends on neither setting of the term. Without an error the term would do nothing.
- **A gust of a term has a time in the episode.** The state of a gust begins anew with each episode, as all of `State::air`.
- **Changes during a run are runs with changes between,** so a flight with `--at` is the same to the last bit as one by hand. All paths, values and times are checked before the first step; what can fail later, such as a mass that is impossible together with another, stops the run at that moment.
- **`run --at` has one text for time, path and value,** because one option for each would have to be matched by their order.
- **Pictures of the command line can have the marks of the desktop app** (`render --show`). They come from the same code.
- **The names `RH`, `dew-point-R`, `vapor-pressure-psf`, `wind-mag-fps` and `psiw-rad` can only be read.** In JSBSim they can be set. A value that is set here is one number of a list, without a program behind it; each of these follows from several. `vapor-fraction-ppm` and the three components of the wind set the same things.

### What it costs a model without wind

Measured against the commit before this change, with the program built in the same way, in instructions for each step. They vary by about 1 % from run to run; times on the busy machine varied more.

| Model | Before | After |
|---|---|---|
| Quadrotor in the air | 26,000 | 25,800 |
| Race drone in the air | 27,200 | 26,300 |
| Race drone on the ground | 135,200 | 136,300 |
| Sailplane of JSBSim | 55,500 | 56,600 |

At first the rotors were 6 % slower, because the compiler no longer put the air of a rotor into the loop. The air of each rotor is also computed once less in a step now. The sailplane pays 2 % for asking about its weather and for the rates against the air. The flights of eight examples are the same to the last bit, with and without a uniform wind.

### How JSBSim maps to this

| JSBSim | Here |
|---|---|
| `atmosphere/wind-north-fps`, `-east-`, `-down-` | the steady wind, at the reference height |
| `atmosphere/total-wind-north-fps` and so on | all wind at the centre of mass |
| `velocities/p-aero-rad_sec`, `q-`, `r-` | the turning of the body less that of the air |
| `atmosphere/psiw-rad`, `wind-mag-fps` | direction and speed of the steady wind |
| `atmosphere/gust-north-fps` and so on, `cosine-gust/...` | `GustValue` in `air/gust.rs` |
| `atmosphere/turb-type` by its numbers, `turbulence/...`, `p-turb-rad_sec` | `TurbulenceValue` in `air/turbulence.rs` |
| `atmosphere/delta-T`, `SL-graded-delta-T`, `P-sl-psf`, `RH`, `dew-point-R` | `WeatherValue` in `air/atmosphere.rs` |
| `atmosphere/updownburst/number-of-cells` | nothing: it has no effect in JSBSim 1.3.3 |

A value with such a name belongs to the topic, not to the long list of names: `AirValue` says what it is, its topic computes it, and `slot` says which number of `State::air` changes when somebody writes it. [The note](../../../docs/notes/jsbsim-air.md) has the numbers of the turbulence types and the frames.

## Risks / Trade-offs

- [Military models are meant for larger aircraft at speed] → the documentation states the range of each model.
- [Another program gives wind for one place, we ask at each rotor] → a wind field costs a look into a table for each rotor; uniform wind does not pay for it.
- [The factor of a logarithmic profile is zero at the roughness length and below] → a vehicle on the ground feels no wind with its lowest parts, which is what the formula says.
