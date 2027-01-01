# MuJoCo XML and URDF support

The table says which change reads what. The same table in code, with every attribute, is [`crates/rustaerial-format/src/known`](../crates/rustaerial-format/src/known/mod.rs); the warnings come from there. A test compares both with the [schema that MuJoCo 4.2.0 prints](../crates/rustaerial-format/tests/data/schema.py).

| MJCF | Read in | Notes |
|---|---|---|
| `compiler`, `size`, `statistic`, `include` | `add-model-format` | Of `size` only `nconmax` counts, the most contacts at one moment. Memory is computed |
| `option` | `add-model-format` | `timestep`, `gravity`, `wind`, `density`, `viscosity`, `integrator`. With `add-contact` also those for contact and the solver, with `add-sensors` also `magnetic` |
| `default`, `frame`, `replicate`, `attach` | `add-model-format` | |
| `asset`: `mesh`, `texture`, `material`, `model` | `add-model-format` | Meshes are loaded here, drawn by `add-viewer`, collide with `add-contact`. `add-viewer` draws [textures and materials](#what-is-drawn) |
| `asset`: `hfield` | `add-contact` | Terrain, from `elevation` or MuJoCo's binary files |
| `asset`: `skin` | `add-viewer` | Ignored |
| `worldbody`, `body`, `inertial`, `joint`, `freejoint`, `geom`, `site`, `camera`, `light` | `add-model-format` | Mass from shapes included |
| `actuator`: `general`, `motor`, `position`, `velocity`, `intvelocity`, `damper` | `add-model-format` | On joints and sites |
| `actuator`: `pid`, `dcmotor`, `orientation` | `add-aerial-manipulation` | On joints, sites and tendons |
| `actuator`: `adhesion` | `add-aerial-manipulation` | Suction grippers. It pulls at what its body touches |
| `actuator`: `cylinder`, `muscle`, `plugin` | Not planned | |
| `sensor`: `accelerometer`, `velocimeter`, `gyro`, `magnetometer`, `rangefinder`, `insidesite`, `clock` | `add-sensors` | At a site |
| `sensor`: `jointpos`, `jointvel`, `jointactuatorfrc`, `ballquat`, `ballangvel`, `actuatorpos`, `actuatorvel`, `actuatorfrc` | `add-sensors` | Of joints and actuators |
| `sensor`: `framepos`, `framequat`, `framexaxis`, `frameyaxis`, `framezaxis`, `framelinvel`, `frameangvel`, `framelinacc`, `frameangacc`, `subtreecom`, `subtreelinvel`, `subtreeangmom`, `e_potential`, `e_kinetic` | `add-sensors` | Of bodies and the whole model |
| `sensor`: `touch`, `force`, `torque`, `contact`, `distance`, `normal`, `fromto`, `jointlimitpos`, `jointlimitvel`, `jointlimitfrc` | `add-sensors` | Of contacts and limits |
| `sensor`: `tendonpos`, `tendonvel`, `tendonactuatorfrc`, `tendonlimitpos`, `tendonlimitvel`, `tendonlimitfrc` | `add-aerial-manipulation` | Of tendons |
| `sensor`: `camprojection`, `tactile`, `user`, `plugin` | Not planned | |
| `keyframe` | `add-model-format` | Starting states |
| `custom` | `add-model-format` | Carries the aerial block |
| `contact` | `add-contact` | `pair`, `exclude`. The values of `geom` and `joint` for contacts, limits and friction loss too |
| `equality`: `connect`, `weld`, `joint`, `tendon` | `add-aerial-manipulation` | `active` can change while the simulation runs, and `connect` and `weld` can take a body where it is. See [below](#equalities-and-tendons) |
| `equality`: `flex`, `flexstrain` | Not planned | Soft bodies |
| `tendon` | `add-aerial-manipulation` | `fixed` and `spatial`, with pulleys, spheres and cylinders, springs, damping, limits, friction loss and armature. See [below](#equalities-and-tendons) and [Ropes and grippers](manipulation.md) |
| `visual` | `add-viewer` | `headlight` is used. The rest is about MuJoCo's own window |
| Fluid forces: inertia and ellipsoid models | `add-flight-core` | The forces work and agree with MuJoCo. Off for a body with a `drag` element, so that drag is not counted twice. Later also for bodies with wings |
| `deformable`: `flex` | Not planned | Soft bodies |
| `deformable`: `skin` | `add-viewer` | Ignored |
| `flexcomp` | Not planned | Soft bodies |
| `extension`, `plugin` | Not planned | Compiled code for MuJoCo |

What is not read yet, not simulated yet or not planned gives a warning that names the file, line and element, or an error in strict mode. What only changes how a model looks, how fast MuJoCo is, or its own files gives no warning.

## What is drawn

`rustaerial render`, the desktop app and simulated cameras draw these. What a model asks for and does not get is said when it is drawn, not when it is read, because it changes no flight.

| What | Drawn | Not drawn |
|---|---|---|
| `geom` | All shapes, meshes with their normals and places in textures, height fields, planes without end, transparency, `castshadow` | Shadows of transparent shapes; MuJoCo has those |
| `texture` | PNG files, all of `builtin` and `mark`, one file for each side of a cube, `gridlayout`, `hflip`, `vflip`; as a picture, on a cube or as the sky | KTX files. Of several skies only the first |
| `material` | `rgba`, `emission`, `specular`, `shininess`, `metallic`, `roughness`, `texrepeat`, `texuniform`, and a `layer` for `rgb` or `rgba` | `reflectance`, and a `layer` for anything else, such as `normal` or `orm` |
| `light` | `spot`, `directional` and `point`, with colours, `attenuation`, `cutoff`, `exponent`, `active` and `mode`; up to 16. The first one with `castshadow` casts a shadow | The type `image`, `intensity`, and other shadows. `range`, `bulbradius` and `softness` have no effect in MuJoCo's own renderer either |
| `camera` | Place, `mode`, `fovy`, and both numbers of `focal` or `focalpixel` with `sensorsize`, for the angle and for pixels that are not square | `orthographic`, fisheye lenses, `distortion` and `principal`: such a camera sees straight ahead with its angle. A picture of another shape than `resolution` shows more or less at its sides; MuJoCo stretches it |
| `headlight` in `visual` | All of it | |

The colours are not exactly those of MuJoCo: light is added up as amounts of light, not as values of a screen, and a little light comes from the sky and the ground. If a model has no light at all, a sun shines. [A test](../crates/rustaerial-render/tests/render/mujoco.rs) compares where shapes are, how far away they are and how textures lie on them with MuJoCo's renderer.

All textures of a model together can have up to 1 GiB. More is an error with its place in the file, as is a file that is missing or broken.

## Equalities and tendons

| What | Here | In MuJoCo |
|---|---|---|
| `connect` or `weld` between a site in a `replicate` and one outside of it | One for each copy | Left out without a message |
| Infinite numbers, and a negative `stiffness`, `damping` or `armature` | An error | Accepted |
| `armature` of a tendon that joins two branches of a body | Complete | Without what couples the branches, with a warning |
| Sensors of an `orientation` actuator | One number, with a warning: the angle, the turning speed or the size of the torque | Three numbers |
| Velocity in the bias of a `general` actuator with `body` | Acts, but is no part of the implicit damping | The same force, as implicit damping |

How hard an equality holds follows from `solref` and `solimp`, as in MuJoCo. With the normal values, the light four-bar linkage of our tests opens by 10 mm when it turns fast, here and there; with `solref="0.004 1" solimp="0.9999 0.9999"` by 0.02 mm.

## Attributes that stay without effect

| Attribute | Where | When it comes |
|---|---|---|
| Second and third number of `damping` and `stiffness`, `springyield`, `actuatorgravcomp` | `joint` | Not planned |
| Shapes with an `sdf`, `adhesion`, `surfacevel` | `geom` | Not planned |
| `adhesion` | `pair` | Not planned |
| `file` with a PNG picture | `hfield` | Not planned. Write the heights into `elevation` or a binary file |
| `solver` other than `Newton`, `noslip_iterations` | `option` | Not planned |
| `nativeccd`, `diagexact`, `ipc`, `speculative`, `primalnoslip` | `flag` | Not planned |
| `builtin`, and meshes made by a plugin | `mesh` | Not planned |
| `maxhullvert` | `mesh` | Not planned. Contact takes the whole hull, as does the mass with `inertia` as `convex` |
| `noise` | sensors | Not planned. MuJoCo only stores it too. [`sensor_errors`](model-format.md#errors-of-sensors) adds noise |
| `interval` without `nsample` | sensors | As in MuJoCo, the sensor then measures in every step |
| `cutoff` | `contact` in `sensor` | As in MuJoCo |
| `camera` | `rangefinder` | Not planned. The sensor is left out |
| `enclosed` | `insidesite` | Not planned. The sensor is left out |
| Cameras that follow something | `framepos` and others | Not planned. The sensor is left out |
| `cranksite`, `delay` | actuators | Not planned |
| `capstan`, `turns`, `springyield` | `tendon` | Not planned |
| Types of `general`: `muscle`, `user` | actuators | Not planned |
| `gravcomp` | `body` | Not planned |
| `scale`, `massscale` | `frame` | Not planned |
| `conflict` other than `warning` | `compiler` | Not planned |
| `integrator` with `implicit` or `discrete` | `option` | Not planned. `implicitfast` is used instead |

More things to know:

- A `pair` of two planes or height fields, or of a shape with itself, gives a warning and is left out.
- `solmix` of a `geom` has no effect, as in MuJoCo 4.2.0. The one of `option` counts.
- Mocap bodies load, but nothing moves them.
- The keyframes of attached models are left out, with a warning.
- MuJoCo 4.2.0 can turn bodies wrongly if `fusestatic` joins them in a main file whose `compiler` has another `angle` or `eulerseq` than an attached model: it reads the angles again with the settings of the main file. Here they keep the settings of their own file.
- If a model is attached twice with the same `prefix`, MuJoCo adds the actuators without a name again for the part that came first. Here each part has them once.
- Contact between two round shapes, of which one is an ellipsoid or a cylinder, is more exact. With the usual 35 iterations MuJoCo can be 6 mm off for shapes of half a metre, and this program 0.05 mm.
- A cylinder that stands on a box, and a mesh whose edge lies on a face, can touch at other points than in MuJoCo. Several choices are equally good there: which four of the 16 points around the end of the cylinder count, and which of the edges that are nearly level. The weight that they carry is the same, but how they move right after they land can differ.
- Where shapes are deep in rough terrain, the points can differ, because there are several ways out.
- If more than 50 points of a shape touch terrain, those stay that are the farthest apart.
- `nconmax` is a limit here: if there are more contacts, the deepest stay, with a warning after the run. MuJoCo 4.2.0 reads it but keeps all contacts. If an old file has a number that is too small, remove it, or use `--set contact/most=none`.
- The solver never makes more than 10,000 iterations, also if `iterations` asks for more.
- A contact that is only to be noticed, and not to push, is no setting of the file: see [Contacts](model-format.md#contacts).

- Sensors stand in the order of MuJoCo's `sensordata`, also those that `replicate` and `attach` copy. Two things differ. A sensor that is left out has no place, so the readings behind it begin earlier. And MuJoCo repeats a sensor of the whole model, such as `clock` or `e_kinetic`, with every copy that these elements make; here each attached model brings it once. Both give a warning.
- `<flag sensor="disable"/>` leaves all sensors out. MuJoCo keeps their places and shows zeros.
- Rays of `rangefinder` see a mesh without its hollows, as contacts do. MuJoCo sees its triangles. A mesh that is not convex gives a warning if there is such a sensor on another body, because rays never meet their own.

An actuator without effect keeps its place, so that control values have the same order as in MuJoCo.

## Where we refuse what MuJoCo accepts

- `nan` as a number, infinite positions and attitudes, a time step of zero, and negative damping or armature.
- Negative friction, and softness, margins or friction loss that are not finite.
- Declarations of XML entities, and a second root element.
- Hexadecimal numbers, such as `0x1p-3`.
- Two `inertial` in one body, when one of them is in a `frame`.
- `fullinertia` together with an attitude, when the `inertial` is in a `frame`. Elsewhere MuJoCo refuses it too.
- A body that attaches a copy of itself.
- A class of an attached model by its name with the prefix.
- Meshes so large that their volume is no longer a number.
- More than 500 levels of elements, counted with all includes, more than a million elements after copying, more than 1000 attached models or 50 levels of them, more than 16,777,216 numbers in all keyframes, and files above 1 GiB.
- More than 8,388,608 pairs of shapes to look at: the shapes that can move, times all shapes, without those whose collision type and affinity are both 0. Free bodies with one shape each reach this at about 2,900. MuJoCo needs no list of the pairs.
- More than 8,388,608 as the number of velocities times the number of tendons with `damping` or `armature`, or times that of actuators that act on a tendon or have a `refsite`. An `orientation` counts three times.
- More than 33,554,432 heights in all height fields together, and heights that differ by more than 32 bits can hold.
- A negative `delay` of a sensor, `num` above 65535 for `contact`, more than 1,048,576 numbers of all sensors together, and more than 16,777,216 that they must remember for their delays.
- Names with more than 100,000,000 letters together after copying, more than 10,000,000 defaults that act on all elements together, and more than 2000 XML namespaces in a file. The last counts the word `xmlns`.

If `replicate` or `attach` copies only one of `site` and `refsite` of an actuator, the actuator is left out with a warning. MuJoCo leaves it out or refuses the file, depending on the order. The same holds for a `refsite` of an attached model that is outside of the attached part.

## Where we accept what MuJoCo refuses

What has no effect here is not checked further: the inside of elements that give a warning, how many `user` values there are, `sleep`, and the drawing of cameras. Wrong normals in an OBJ file are accepted, as is a default class that nothing uses, if it is wrong only together with a class around it or has a negative `damper` range. A moment of inertia may be above the sum of the other two by a part of 1e-5, because files hold rounded numbers.

Unknown attributes inside `frame` and `replicate` give a warning, because MuJoCo does not check them there. Everywhere else they are errors, as in MuJoCo.

## URDF

A file that begins with `<robot>` is read as URDF. It becomes the same kind of model, and what it means follows MuJoCo 4.2.0: links are bodies, and `revolute`, `continuous`, `prismatic`, `floating`, `planar` and `spherical` joints are supported.

**The first link is fixed to the world**, as in MuJoCo. For a vehicle that flies, add a link with the name `world` and a joint of the type `floating`:

```xml
<link name="world"/>
<joint name="air" type="floating">
  <parent link="world"/>
  <child link="base_link"/>
</joint>
```

| URDF | What happens |
|---|---|
| `inertial`, `origin`, `axis`, `damping`, `friction` | Read and simulated |
| `lower`, `upper` | Read and simulated. Without `lower` or `upper`, or with `lower` not below `upper`, a joint has no limits |
| `effort` | Limits the force of actuators on the joint. URDF itself has none |
| `velocity` | Not planned |
| `mimic` | Becomes a joint equality, as in MuJoCo. Only between `revolute`, `continuous` and `prismatic` joints. Otherwise, or if the other joint is not there, it has no effect and gives a warning |
| `visual`, `collision`, `material` | Read as shapes. Those of `collision` can touch others |
| `mujoco` with `compiler`, `option` and `size` | Read as MuJoCo does. Angles stay in radians |
| `calibration`, `safety_controller` | Ignored: they are for the real robot |
| `transmission`, `gazebo` and elements of other programs | Ignored, with one warning for each name |

Files of the program `xacro` must be converted with it first.

Meshes can be named by a path beside the model or by `file://`, `package://` and `model://`. A package is looked for beside the model and in the five folders above it. A visual mesh that is missing, or in a format other than STL, OBJ and MSH, gives a warning and is left out; for a collision mesh this is an error.

### Differences from MuJoCo

- Every link stays a body with its name, so that others can refer to it. MuJoCo joins links that a fixed joint holds, unless `fusestatic` is `false`. The motion is the same, except that MuJoCo then drops moments of inertia of links without mass.
- A link without `inertial` has no mass, as the description of URDF says, and gives a warning if it moves and can collide. MuJoCo takes its mass from its collision shapes with the density of water, which makes some robots heavier than their files say. `<mujoco><compiler inertiafromgeom="auto"/></mujoco>` does the same here.
- Visual shapes are kept. MuJoCo leaves them out unless `discardvisual` is `false`.
- MuJoCo does not know `package://`, and silently ignores names it does not know. Here they give a warning.
- Two joints with the same name, a link `world` that is not the root, infinite positions, and files that `xacro` has not converted are errors here.
