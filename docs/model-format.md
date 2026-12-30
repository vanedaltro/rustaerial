# Model format

A rustaerial model is a MuJoCo XML file with one extra block, `<aerial>`. MuJoCo describes bodies, joints, shapes, motors and sensors. The aerial block adds what MuJoCo has no words for: rotors, batteries, wings, aerodynamic tables and control systems.

`add-model-format` reads and writes this format. Elements that later changes bring are marked below. An editor that knows XML schemas can check the block and explain its attributes with [`schema/aerial.xsd`](../schema/aerial.xsd).

## Two ways to write it

MuJoCo refuses a file with elements it does not know, including elements in another XML namespace. The block itself has no namespace; its attributes can, such as the one that tells an editor where the schema is. It does accept custom text and keeps it when saving. So the block can be written in two places:

| Form | Where the block is | Opens in MuJoCo |
|---|---|---|
| **Portable** (default) | In `<custom><text name="rustaerial">`, as CDATA | Yes |
| **Plain** | Directly under `<mujoco>` | No |

Both mean the same. `Document::converted` changes one into the other, `Loader::convert_file` does it with all models that a file attaches, and so does `rustaerial convert` on the command line. The plain form is easier to edit, because editors can check and colour it. A third option keeps the block in its own file, which opens in MuJoCo too: `<text name="rustaerial" data="file:quad.aerial.xml"/>`. The path is seen from the main file, or else from the file that names it. `<aerial>` is the root of that file. Alone it is not a model, because it only refers to bodies and never describes them.

Checked with MuJoCo 4.2.0: [`examples/quadrotor.xml`](../examples/quadrotor.xml) loads, and still has its aerial block after MuJoCo saves it again. With a quarter of its weight as the control value of each motor, its height changes by less than 1 mm in 5 seconds, in MuJoCo and here. Tests check both, and the [first tutorial](tutorial.md) shows it here.

A model has one block. MuJoCo reads only CDATA in a text, so the block must be in `<![CDATA[...]]>` or, with `<` as `&lt;`, in the attribute `data`. Mistakes are always shown with their line in the real file.

Writing keeps the order of everything, all attributes and all comments. Indentation, empty lines, the XML declaration and a document type are not kept. `]]>` would end the CDATA. In attributes it is written as `]]&gt;`, which means the same. In a comment inside the block it becomes `]] >`, the only change of content.

## Joining the two halves

The aerial block refers to MuJoCo elements by name. It never repeats a position or a mass.

| Aerial element | Refers to | Effect |
|---|---|---|
| `rotor` | an `actuator` | Replaces the plain thrust of that motor with a rotor model |
| `rotor` | a `site` | A rotor without a counterpart in MuJoCo |
| `wing`, `drag`, `aerodynamics` | a `body` | Forces on that body |
| `surface` | a `joint` | The joint angle is the deflection |
| `battery` | a `body` | The body that carries it |
| `tank` | a `body` | Its mass changes that body |

When a rotor replaces an actuator, the control value keeps its meaning. If the MuJoCo motor takes newtons, so does the rotor: it finds the speed that would give this thrust in still air. A policy can therefore move between the two simulators. `command="speed"` (in rad/s) or `command="throttle"` (from 0 to 1, needs an electric motor) choose another meaning.

Some things differ from the plain motor of MuJoCo:

- The thrust becomes less when air flows through the rotor, as in a climb.
- A rotor does not turn backwards. A control value below zero means zero, and a control range that goes below zero gives a warning.
- The torque on the body comes from `ct`, `cp` and `diameter`, not from the `gear` of the actuator. If the two differ by more than 5 %, there is a warning. In `examples/quadrotor.xml` they differ by 2.3 %. If the signs disagree about the direction of `spin`, that is an error.
- Rotors stand still at the start and after a reset. `Simulation::settle_rotors` gives them the speed that belongs to their control values, for a start in flight.

A rotor at a `site` has no actuator in MuJoCo. It gets a control value of its own, with the name of the rotor. These come after those of all MuJoCo actuators, and are 0 in the keyframes of the file.

A tilting rotor needs nothing special. Its site is on a body with a hinge joint, and the thrust turns with it.

If `replicate` or `attach` copies what an element refers to, the element is copied as well and gets the same addition to its name. A battery with a `body` is copied with that body, and each rotor uses the battery of its own vehicle. A battery without a `body` is shared by all copies that `replicate` makes, but each attached model has its own.

## Elements

| Element | Purpose | Change |
|---|---|---|
| `default` | Shared values, also by class, as in MuJoCo | `add-model-format` |
| `rotor`, `motor`, `battery`, `drag` | Electric propulsion and simple drag | `add-rotor-propulsion` |
| `atmosphere`, `wind` | Air and its movement | `add-flight-core`, `add-atmosphere-and-wind` |
| `aerodynamics` with `axis`, `function`, `table` | JSBSim aerodynamics | `add-jsbsim-models` |
| `flight_control`, `autopilot`, `system` | JSBSim control systems | `add-flight-control` |
| `wing`, `surface`, `airfoil`, `interaction` | Wings by strips and rotor wash | `add-vtol-aerodynamics` |
| `engine`, `tank` | Fuel engines | `add-engine-library` |
| `gas_cell` | Airships and balloons | `add-lighter-than-air` |
| `task` | Learning task defaults | `add-rl-environments` |

Until its change is done, an element is an error, because the model would not fly as written.

JSBSim's elements keep their names and structure, so they can be pasted in. In a pasted JSBSim part, `<aerodynamics units="jsbsim">` keeps JSBSim's own defaults.

## Attributes

| Element | Needed | Optional |
|---|---|---|
| `aerial` | `version` | |
| `default` | `class`, except for the outermost | |
| `rotor` | `actuator` or `site`, `spin`, `diameter`, `ct` and `cp` or their tables | `name`, `class`, `command`, `inertia`, `battery` |
| `motor`, inside `rotor` | `kv` and `resistance`, or `time_constant` | with `kv`: `no_load_current`, `current_limit` |
| `table`, inside `rotor` | `name` (`C_THRUST` or `C_POWER`), `file` | `speed` |
| `battery` | `cells`, `capacity` | `name`, `class`, `body`, `resistance` |
| `drag` | `body`, `area` (three numbers), `cd` | `name`, `class` |

`spin` is `cw` or `ccw`, seen from where the thrust points to. `command` is `thrust`, `speed` or `throttle`. `ct` is thrust / (density · n² · diameter⁴) and `cp` is power / (density · n³ · diameter⁵), where n is in turns per second. They are used at every advance ratio. A table gives them over the advance ratio instead.

The density of the air is the `density` of MuJoCo's `option`. If that is 0 or missing, it is 1.225 kg/m³ for rotors and `drag`. A body with a `drag` element does not also get the simple fluid forces of MuJoCo.

Defaults work as in MuJoCo: `<default class="small">` inside the outermost `<default>` begins with the values around it, and `class="small"` uses it. Names, and references to MuJoCo elements, cannot be defaults.

### Motors and batteries

What turns a rotor is described in one of three ways:

| In the `rotor` | Speed of the rotor |
|---|---|
| No `motor` | Follows the control value at once |
| `<motor time_constant="50 ms"/>` | Follows it with this delay |
| `<motor kv="920 rpm/V" resistance="120 mOhm"/>` | Comes from the voltage, the current and the load. The rotor also needs `inertia` and `battery` |

If the classes of a rotor use both `time_constant` and `kv`, the class nearest to the rotor decides. In one `motor` element, the two are an error. So is a `current_limit` or `no_load_current` nearer to the rotor than a deciding `time_constant`, because it would have no effect.

`inertia` is that of the propeller and the turning part of the motor. The mass and inertia of the body in MuJoCo must include them, as for a rotor that stands still.

A cell of a `battery` has 4.2 V when full and 3.2 V when empty, with a straight line between them. These are usual values for lithium polymer cells, and cannot be changed in the file yet. The voltage also falls with the current, by `resistance`, which is that of the whole battery.

### Table files

The path in `file` is seen from the file with the block. Three kinds of files are read, all with the advance ratio J = speed of the air through the rotor / (n · diameter):

| Kind | Content |
|---|---|
| Rows | Two numbers in each row: J and the coefficient |
| With a heading | A heading with `J`, and with `CT`, `CP` or both, in any order. Other columns are ignored. The [propeller database of the University of Illinois](https://m-selig.ae.illinois.edu/props/propDB.html) has this form |
| APC | The [performance files of APC](https://www.apcprop.com/technical-information/performance-data/), as they are, with one table for each speed |

Spaces, tabs, commas or semicolons stand between values, and a line that begins with `#` is a comment, even if it looks like a heading. J must grow from row to row. Between rows the coefficient follows a straight line, and beyond the first and last row it keeps their value. `RotorState::steps_outside` counts the steps in which that happened.

An APC file has tables for many speeds. `speed` chooses one, and the nearest is used at all speeds of the rotor:

```xml
<table name="C_THRUST" file="PER3_10x5E.dat" speed="6000 rpm"/>
<table name="C_POWER" file="PER3_10x5E.dat" speed="6000 rpm"/>
```

It is an error if `speed` is missing in such a file, or is outside of its speeds. No data of propeller makers is part of this repository.

## Contacts

Shapes, friction, softness, pairs, exclusions, limits of joints and the settings of the solver stand where MuJoCo has them, and mean the same. So the block says nothing about them. [MuJoCo XML and URDF support](mjcf-support.md) lists what is read.

Two settings belong to a task and not to the vehicle. They are options of the engine, which every program can set for a run, and are not saved in the file:

| Value | Option in Rust | Meaning |
|---|---|---|
| `contact/mode` | `ConstraintOptions::contact` | `solve` is the normal way. With `detect`, "a touch means a crash": contacts are found and reported, but have no force and cost no solver. `off` does not look for them; `<flag contact="disable"/>` in the file does the same |
| `contact/most` | `ConstraintOptions::contact_capacity` | The most contacts of a copy at one moment, instead of a number that fits the model. The file can give it too, as `<size nconmax="50"/>`. If there are more, the deepest stay, and there is one warning |

```sh
rustaerial run examples/quadrotor.xml --set contact/mode=detect
```

After a run, the program prints what touches and what touched first. `Session::contacts` gives for each contact both bodies and shapes, the position, the normal and the force; `Session::first_touch` gives the first pair since the start.

## Units

Numbers are SI. Another unit stands behind the number, as in `diameter="10 inch"` or `area="150 150 400 cm2"`. A unit of the wrong kind is an error.

| Kind | Units |
|---|---|
| Length | `m`, `cm`, `mm`, `inch` or `in`, `ft` |
| Area | `m2`, `cm2`, `mm2`, `in2`, `ft2` |
| Moment of inertia | `kg*m2`, `kg*cm2`, `g*m2`, `g*cm2`, `g*mm2` |
| Time | `s`, `ms` |
| Speed of rotation | `rad/s`, `rpm` |
| Speed constant | `rad/s/V`, `rpm/V` |
| Resistance | `Ohm`, `mOhm` |
| Current | `A`, `mA` |
| Charge | `C`, `Ah`, `mAh` |

So the capacity of a battery is `1.5 Ah`: without the unit it would be 1.5 C. JSBSim parts keep JSBSim's `unit` attribute.

## A VTOL in outline

`wing`, `airfoil`, `surface` and `interaction` are not read yet.

```xml
<aerial version="1">
  <rotor name="tilt_left" actuator="left_motor" spin="cw" diameter="0.4">
    <table name="C_THRUST" file="apc_16x8_ct.csv"/>
    <table name="C_POWER"  file="apc_16x8_cp.csv"/>
  </rotor>
  <airfoil name="wing_section" file="mh60.csv"/>
  <wing name="left_wing" body="fuselage" airfoil="wing_section"
        root="0.05 0.1 0" tip="0.0 0.9 0.03" chord="0.24 0.18" strips="12"/>
  <surface name="left_aileron" wing="left_wing" joint="aileron_l" span="0.6 0.95" chord="0.25"/>
  <interaction rotor="tilt_left" wing="left_wing"/>
</aerial>
```

## JSBSim files

An `fdm_config` file loads directly, with its engine, system and initial-condition files. `rustaerial convert` turns it into this format. JSBSim has no shapes for display or collision, so the result has contact points at the landing gear, and a mesh can be added from CAD.

The other direction, writing JSBSim files, works only for a single body and is refused with the reason otherwise.

## Versions

`version` is required, and is 1. A newer major version is refused. A second number, as in `1.2`, counts additions: such a file is read if it uses nothing that is unknown here. Unknown elements and attributes are errors, with the nearest known name as a suggestion.

One table in [`crates/rustaerial-format/src/aerial/table.rs`](../crates/rustaerial-format/src/aerial/table.rs) defines elements, attributes and units. The reader follows it, and the schema is written from it. After a change:

```sh
cargo run -p rustaerial-format --example schema > schema/aerial.xsd
```
