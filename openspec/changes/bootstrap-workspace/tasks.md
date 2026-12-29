# Tasks

## 1. Workspace

- [ ] 1.1 Create the workspace with `rustaerial-math`, `rustaerial-model` and `rustaerial-conformance`, shared lints and a pinned minimum Rust version, and verify it builds on three platforms
  - Built and tested on macOS only. Linux and Windows need the first CI run.
- [x] 1.2 Add the MIT licence to the package metadata, `CONTRIBUTING.md` with the steps for learning from JSBSim, a third-party notice for code from rustscape, and `deny.toml`, and verify that a GPL dependency is rejected

## 2. Checks

- [x] 2.1 Add `cargo xtask check` with independent checks run in parallel, and verify that each one can fail
- [ ] 2.2 Add CI for Linux, macOS and Windows, and verify that a broken specification fails it
  - The workflow is written but has never run. A broken specification fails `cargo xtask check`, the command that CI runs, on macOS.
  - No test needs a GPU yet, so that such tests are reported as skipped can only be shown by the change that adds the first one, `prove-gpu-backend`.

## 3. Comparison

- [x] 3.1 Add scripts that run pinned JSBSim and MuJoCo versions and store results with their origin, and verify that a second run agrees
- [x] 3.2 Add the case format, comparison and report, and verify them with a falling body in MuJoCo, JSBSim and closed form
