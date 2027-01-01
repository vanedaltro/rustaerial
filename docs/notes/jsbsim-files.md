# Files of a JSBSim aircraft

What an `fdm_config` file means, in our own words. Observed with JSBSim 1.3.3 and its Python package, and read in `src/input_output/FGModelLoader.cpp`, `FGPropertyReader.cpp`, `FGXMLElement.cpp`, `src/models/FGModel.cpp`, `FGPropulsion.cpp` and `FGMassBalance.cpp` at commit `66f7fafc` (tag `v1.3.3`). The code in `crates/rustaerial-format/src/jsbsim` follows this note.

## Where parts are

An aircraft is `aircraft/<name>/<name>.xml` below a root folder. A section can have `file="..."` instead of content. The ending `.xml` may be missing. The first of these folders that has the file counts:

| Part | Folders, seen from that of the aircraft |
|---|---|
| All sections | its own |
| `system` | its own, `Systems`, `systems`, then `systems` in the root |
| `engine` and `thruster` | `Engines`, `engines`, `Engine`, `engine`, then `engine` in the root |

Files of files are not followed, except the thruster of an engine. If the root element of the file has the name of the section, its content is added after what the section holds itself. A file with another root is that one element.

`metrics`, `mass_balance` and `ground_reactions` must be there. They can be empty, except that something must have a mass.

## Units

Numbers have the attribute `unit`, and each quantity has a usual one: ft, ft2, rad, lb and slug ft2. A `location` without a unit is in inches. A mass is a "weight" in `LBS`, `KG` or `SLUG`. The factors in JSBSim are rounded, for example 3.2808399 ft per metre and 1.35594 kg m2 per slug ft2, which is 9e-5 too much. We use the exact ones.

## Axes

Places are in the axes of the drawing: x to the tail, y to the right, z up, from any origin.

The moments of inertia are those of the empty aircraft about its own centre of mass. Point masses add to them around the common centre. About the axes x forward, y right, z down, the products of inertia of a file are the sums of mass times xy and yz, and minus the sum of mass times xz. `negated_crossproduct_inertia="false"` turns all three signs. Ten of the published aircraft have a moment of inertia that is larger than the sum of the others, which no real body has. JSBSim takes it, and so do we, with a warning.

## Properties of a file

`<property value="2">name</property>` in a section, or in the file of a section, makes a property. Without a value it is 0. If the name exists, it keeps its value, with a warning. One exception: the properties in the section itself win over those in its file, so that several aircraft can share the file. Directly in `fdm_config`, a property has no effect.

A component of a control system writes its result to a property with its name. If the name has a slash, it is used as it is. Otherwise it is in small letters, with `-` for spaces, in the folder `fcs/`. Each `<output>` is one more.

Functions find their properties when they run first. One that does not exist stops the program then, so with us it stops the loading.
