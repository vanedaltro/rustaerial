# Third-party notices

Code and data in this repository that come from other projects. Crates that Cargo downloads are not listed here; they bring their own licences.

## rustscape

Parts of the workspace setup, `xtask` and `crates/rustaerial-conformance` are adapted from [rustscape](https://github.com/vanedaltro/rustscape), commit `4493996bbcbf7c14968573f35c75cf5e0c133c3d`.

```text
MIT License

Copyright (c) 2026 The rustscape contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## MuJoCo

`crates/rustaerial-flight/src/ellipsoid.rs` adapts parts of `engine_passive.c` and `engine_setconst.c` from [MuJoCo](https://github.com/google-deepmind/mujoco) 4.2.0: the angular drag of an ellipsoid, the limits below which something counts as zero, and the quadrature of the added mass. They were rewritten in Rust for any number type.

`crates/rustaerial-dynamics/src/actuation.rs` adapts `mj_transmission`, `mj_fwdActuation`, `mj_nextActivation` and `mjd_actuator_vel`: the lengths, forces, activations and damping of actuators. `actuation/laws.rs` adapts `actDynamics`, `dcmotorVoltage`, `actForceDCMotorMech` and `mj_fwdActuation` from `engine_forward.c`, `mj_nextActivation` from `engine_support.c` and `mjd_actuatorVelDeriv` from `engine_derivative.c`: what controllers and motors do. `actuation/turning.rs` and `actuation/suction.rs` adapt the cases `mjTRN_SO3` and `mjTRN_BODY` of `mj_transmission`, and the first also `advanceStart` from `engine_forward.c`.

In the same folder, `tendon.rs` adapts `mj_tendon`, `mj_tendonDot` and `mj_tendonBias` from `engine_core_smooth.c`, `mj_tendonSpringDamper` and `mj_tendonCable` from `engine_core_util.c`, and what `engine_setconst.c` does with tendons. `tendon/wrap.rs` adapts `mju_wrap`, and `tendon/chain.rs` `mju_wrapChain`, both from `engine_util_misc.c`: the way around a sphere or a cylinder, and around several. `crates/rustaerial-model/src/tendon/chain.rs` follows `mjCTendon::CheckChainGeom`: which cylinders can stand in a row.

`crates/rustaerial-dynamics/src/sensors/delay.rs` adapts `mj_readSensor`, `mju_historyRead` and `mju_historyInsert` from `engine_support.c` and `engine_util_misc.c`: when readings of sensors arrive, and what is shown between two of them.

The true values of sensors follow `engine_sensor.c`. In `crates/rustaerial-dynamics/src/sensors`, `truth.rs` and `subtree.rs` follow what each sensor means there, `touch.rs` the rules of the sensors `touch` and `contact`, `load.rs` the function `mj_rnePostConstraint` from `engine_core_smooth.c`, and `ray.rs` the rules of `engine_ray.c` on which shapes a ray meets and which it ignores; the ways to find the points are our own.

`crates/rustaerial-render/src/views.rs` follows `mj_camlight` from `engine_core_smooth.c`: how cameras and lights follow bodies. The pictures in `crates/rustaerial-render/tests/data/mujoco` were drawn by MuJoCo from our own scenes.

Contact follows it closely. `crates/rustaerial-model/src/contact/choose.rs` adapts `mj_collision`, `filterBodyPair` and `mj_maxContact` from `engine_collision_driver.c`: which shapes can touch, and at how many points. `crates/rustaerial-model/src/contact/mix.rs` adapts `mj_contactParam`, `mj_mixFriction`, `mj_mixSolRef`, `mj_mixSolImp` and `mj_assignFriction` from `engine_core_constraint.c`: what holds for two shapes together. In `crates/rustaerial-dynamics/src`, `collision/plane.rs` and `collision/round.rs` adapt `engine_collision_primitive.c`, `mjc_PlaneConvex` from `engine_collision_convex.c` and `mjc_segWeights` from `engine_util_misc.c`, `collision/boxes.rs` adapts `engine_collision_box.c`, `collision/convex.rs` and `collision/faces.rs` parts of `engine_collision_gjk.c`, `collision/height_field.rs` the rules of `engine_collision_nonconvex.c`, `collision/point.rs` the function `mju_makeFrame` from `engine_util_spatial.c`, and `constraint/softness.rs`, `constraint/weights.rs` and `constraint/cost.rs` how `engine_core_constraint.c` and `engine_setconst.c` turn contacts, joint limits and friction loss into constraints, and their costs. `constraint/equality.rs` adapts `mj_instantiateEquality` from `engine_core_constraint.c`: the lines of all equalities. `constraint/tendon.rs` adapts the tendon parts of `mj_instantiateLimit`, `mj_instantiateFriction` and `mj_instantiateEquality` from the same file. `constraint/newton.rs` and `constraint/cost.rs` adapt `mj_solNewton` and `primalConeFactor` from `engine_solver.c`: the search for the forces, and how the cost of an elliptic cone bends.

`crates/rustaerial-format` follows its reader: `src/pose.rs` adapts `ResolveOrientation` and `mjuu_z2quat` from `user_objects.cc` and `user_util.cc`, `src/paths.rs` the class `FilePath` from `user_util.cc`, `src/compile/joints.rs` the checks of `mjCJoint::Compile`, `src/compile/mass.rs` those of `mjCBody::Compile` and the function `mjuu_eig3`, `src/compile/shapes.rs`, `src/compile/sites.rs` and `src/compile/views.rs` the formulas and checks of `mjCGeom`, `mjCSite`, `mjCCamera` and `mjCLight`, `src/compile/assets.rs` and `src/compile/assets/mesh.rs` those of `mjCMesh` in `user_mesh.cc`, `src/compile/assets/field.rs` those of `mjCHField`, `src/compile/assets/texture.rs` and the files in `src/compile/assets/texture` those of `mjCTexture`, with its formulas for `builtin` and `mark`, `src/compile/contact.rs` those of `mjCPair` and `mjCBodyPair`, `src/compile/sensors.rs` those of `mjCSensor` and of `mjXReader::Sensor` in `xml_native_reader.cc`, and from `mjCModel::CopyList` which sensors are copied, `src/compile/bodies/reduce.rs` the functions `mjCModel::DiscardVisual` and `mjCModel::FuseStatic`, `src/compile/actuators.rs` the function `OneActuator`, `xml_shortcut.cc` and the checks of `mjCActuator::Compile`, `src/compile/actuators/servos.rs` the functions `mjs_setToPID`, `mjs_setToOrientation`, `mjs_setToDCMotor` and `mjs_setToAdhesion`, `src/compile/equalities.rs` the function `OneEquality`, the checks of `mjCEquality` and the anchors of `setFixed`, `src/compile/tendons.rs` the function `OneTendon` and the checks of `mjCTendon`, with those of paths in `crates/rustaerial-model/src/tendon.rs`, `src/compile/copies.rs` from `mjCModel::CopyList` which of both are copied, `src/compile/tuning.rs` the functions `AutoSpringDamper` and `setDampRatio`, `src/urdf` follows `xml_urdf.cc` in what a URDF file means, and the names in `src/known` are those of its schema.

```text
Copyright 2021 DeepMind Technologies Limited

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
```

The licence is in [licenses/Apache-2.0.txt](licenses/Apache-2.0.txt).

## tinyobjloader

`crates/rustaerial-format/src/compile/assets/read.rs` adapts from [tinyobjloader](https://github.com/tinyobjloader/tinyobjloader), commit `2945a967c5303b2c8c14174117c45f3302591150`, which MuJoCo uses, how numbers and faces of OBJ files are read and how faces with more than three corners are cut into triangles.

```text
The MIT License (MIT)

Copyright (c) 2012-Present, Syoyo Fujita and many contributors.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
```

## World Magnetic Model

`crates/rustaerial-flight/src/data/WMM2025.COF` has the coefficients of the World Magnetic Model 2025, and `crates/rustaerial-flight/tests/data/wmm2025-test-values.txt` its published test values, both as they are in [WMM2025COF.zip](https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip), downloaded on 30 December 2026. The zip file has the SHA-256 `2e76569370d081f2cd7919490218bd094ca9afde347b198eff5621e0af460d03`, the coefficients `dfa8597825af4e0b87ff4198a5b4fb661b3c49f4cd090cd0164e0259b075582f` and the test values `e6975b093dddeb6153e0b23cc418425c438167e7c5b1dd795da379cb654f5819`. The code that evaluates them is our own.

They hold from 2025.0 to 2030.0, after which NOAA publishes new ones. The [page of the model](https://www.ncei.noaa.gov/products/world-magnetic-model) says: "The WMM source code is in the public domain and not licensed or under copyright. The information and software may be used freely by the public." 17 U.S.C. 403 asks works that consist mostly of such material for a notice: these two files are by the US government and not subject to copyright protection.

A. Chulliat et al. (2025), The US/UK World Magnetic Model for 2025-2030: Technical Report, National Centers for Environmental Information, NOAA, doi 10.25923/prbc-s316.

## UIUC Propeller Database

`conformance/cases/propeller-wind-tunnel` cites the 17 measured points of one propeller, the APC Slow Flyer 10x4.7 at 5018 turns per minute (volume 1, run kt0837), to compare our propellers with a wind tunnel. The site names no licence, so no file of it is stored here.

J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, and M.S. Selig (29 December 2026), UIUC Propeller Database, Vols 1-4, University of Illinois at Urbana-Champaign, Department of Aerospace Engineering, retrieved from https://m-selig.ae.illinois.edu/props/propDB.html.

## APC propeller data

A test in `crates/rustaerial-format/src/aerial/curves.rs` quotes a few numbers from five rows of `PER3_10x5E.dat`, dated 22 September 2022, of the [performance files of APC Propellers](https://www.apcprop.com/technical-information/performance-data/), to show that we read this form. The site names no licence, so no file of it is stored here.

## Lucide icons

The desktop app in `crates/rustaerial-studio` shows icons of [Lucide](https://lucide.dev), version 1.43.0. They are not in this repository: Cargo downloads them with `gpui-kit-assets` 1.2.0, and they are part of the program that it builds. Whoever passes that program on has to pass on these notices too.

```text
ISC License

Copyright (c) 2026 Lucide Icons and Contributors

Permission to use, copy, modify, and/or distribute this software for any
purpose with or without fee is hereby granted, provided that the above
copyright notice and this permission notice appear in all copies.

THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
```

Some of them, such as `moon`, `search` and `x`, come from [Feather](https://feathericons.com):

```text
The MIT License (MIT)

Copyright (c) 2013-present Cole Bemis

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## The website

`website/public` has files of other projects, unchanged and with their licences beside them:

- `vendor/three.module.min.js` and `vendor/three.core.min.js` are [three.js](https://threejs.org) 0.180.0, under the MIT licence in `vendor/three-LICENSE.txt`.
- `fonts/` has the typefaces [Overpass and Overpass Mono](https://github.com/RedHatOfficial/Overpass), in the files of Fontsource 6.0.2, under the SIL Open Font License 1.1 in `fonts/OFL.txt`.
