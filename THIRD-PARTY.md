# Third-party notices

Code in this repository that was adapted from other projects. Crates that Cargo downloads are not listed here; they bring their own licences.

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
