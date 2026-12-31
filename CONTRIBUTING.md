# Contributing

## Getting started

You need the current stable Rust, `cargo-deny`, and OpenSpec (which needs Node.js):

```sh
cargo install --locked cargo-deny@0.22.0
npm install -g @fission-ai/openspec@2.0.0
cargo xtask check
```

`cargo xtask check` runs every check and names the ones that failed. CI runs the same command on Linux and Windows. macOS is not in CI, so run it on a Mac before a push if you can. It also runs the tests on the minimum Rust version, and makes the [reference results](conformance/README.md) again with JSBSim and MuJoCo.

`cargo xtask` lists the checks, and `cargo xtask <name>` runs one of them.

Tests that draw need a graphics card or a driver that draws with the processor: on Linux the package `mesa-vulkan-drivers`, on Windows a part of the system. Without one they say so and test nothing, unless `REQUIRE_GPU` is set, as in CI.

The desktop app in `crates/rustaerial-studio` has a workspace of its own, because GPUI takes longer to build than everything else here. Commands in the root folder leave it out; `cargo xtask check` covers both. Run it from its folder, `cargo run -- ../../examples/race.xml`. On Ubuntu it needs `clang cmake pkg-config libfontconfig-dev libwayland-dev libx11-xcb-dev libxkbcommon-dev libxkbcommon-x11-dev libudev-dev`.

Tests of the app draw its window into memory. To see it, set `RUSTAERIAL_PICTURES` to a folder and run `cargo test --test window`: it writes pictures in light and in dark. One test opens a real window for some seconds, and only runs with `cargo test --test start -- --ignored`. CI does that on Linux, in a display in memory, and on Windows.

The terminal app is `cargo run -p rustaerial-cli -- tui examples/quadrotor.xml`. What it shows is compared with the screens in `crates/rustaerial-tui/screens`. After a wanted change, store them again and look at what is different:

```sh
STORE_SCREENS=1 cargo test -p rustaerial-tui
git diff crates/rustaerial-tui/screens
```

`crates/rustaerial-cli/tests/terminal.rs` runs the program in a real pseudo terminal and reads it through another terminal emulator. `trainings.rs` beside it does that with trainings in other processes. Real terminals differ, above all in how they show images, so try a change of those in the ones that you have.

The server for assistants is `cargo run -p rustaerial-cli -- mcp --folder examples`. It speaks JSON on standard output, so nothing else may be printed there. After a change of a tool, try it as a client sees it, with the official inspector, which needs Node.js:

```sh
npx @modelcontextprotocol/inspector@2.21.0 --cli target/debug/rustaerial mcp --folder examples --method tools/list
```

A new limit or tool belongs into [docs/assistants.md](docs/assistants.md) too. [Ten tasks](examples/assistant-tasks/README.md) show whether an assistant understands the tools; let one solve them after a change of names, descriptions or answers. One test calls the server with a Python script. Without Python it says so and tests nothing, unless `REQUIRE_PYTHON` is set, as in CI.

More than half of the time of `cargo xtask check` goes to the app. The [design of the change](openspec/changes/add-viewer/design.md#building) has the times.

Work follows the changes in `openspec/changes/`, in the order given by [ROADMAP.md](ROADMAP.md). If a requirement needs to change, change the specification first.

## Learning from JSBSim

JSBSim is under the LGPL. Its source may be read, but not copied, or translated line by line. Do not add its aircraft, engine or script files either.

1. Look first in the paper or textbook that the source cites.
2. If that does not settle it, read the source and write down the behaviour in your own words and equations in `docs/notes/`, with the file and commit that you read.
3. Write the Rust code from the note, with our own structure and names, not with the source open beside it.
4. Check it against results from running JSBSim.

[docs/architecture.md](docs/architecture.md#independence-and-licences) has the reasons, and the rules for MuJoCo and rustscape.

## Dependencies

Linked dependencies must use a licence on the allow-list in `deny.toml`; adding a licence needs a reason in the pull request. JSBSim and MuJoCo run as separate programs and are never linked.

Crates come from crates.io. The only exception is rustscape, as a git dependency at a fixed commit. If you copy code from another project instead, add its notice to [THIRD-PARTY.md](THIRD-PARTY.md).

The minimum supported Rust version is the latest stable release minus two. It is set once, in `Cargo.toml`.

## Commands and the tutorial

What a person can do is an operation of `rustaerial-session`, with plain data in and out. `rustaerial-cli` only reads arguments and prints results, so that other interfaces can offer the same.

A test runs every command of [docs/tutorial.md](docs/tutorial.md) and [docs/cad-import.md](docs/cad-import.md) and compares the output that the page shows, in which `...` stands for anything. It also runs the examples in the help. Two tests are too slow for `cargo xtask check`, and CI runs them:

```sh
cargo test -p rustaerial-cli --test tutorial -- --ignored   # installs the program
cargo test -p rustaerial-session --test runs -- --ignored   # 10 s in real time
```

## The Python package

`cargo xtask check` also builds and checks the Rust code of `crates/rustaerial-python`, and needs no Python for it: `.cargo/config.toml` tells PyO3 not to look for one. The tests of the package are in Python and are not part of the check. After a change of the package, or of what it uses, run them in a virtual environment outside of the repository:

```sh
python -m venv ~/rustaerial-venv && . ~/rustaerial-venv/bin/activate
pip install -r crates/rustaerial-python/tests/requirements.txt
maturin build --release -m crates/rustaerial-python/Cargo.toml -o /tmp/wheels
pip install --force-reinstall --no-deps /tmp/wheels/*.whl
pytest crates/rustaerial-python/tests
```

They run on every task in `examples/`, with the checkers of Gymnasium, PettingZoo and Stable-Baselines3. The versions are fixed in `tests/requirements.txt`.

The workflow *Python* does the same on Linux and Windows: it builds a wheel, installs it on a machine without Rust, runs the first example there, and runs the tests. It publishes nothing. macOS is built only when somebody starts the workflow by hand, because GitHub had no runner for it before and a pull request would wait for ever. So run the commands above on a Mac before a release.

## Fuzzing

The normal tests load 5000 damaged models. After a change of a reader, try more:

```sh
cargo run -p rustaerial-format --example fuzz -- --minutes 60 --jobs 4 --seed 1
```

A failure prints its seed and number, and `--seed 1 --input <number>` repeats it. Use another seed to try other damage.

## Reference data

Physics needs a comparison with a reference that does not come from our own code. [conformance/README.md](conformance/README.md) explains how to add one.

The drawing `examples/cad/quadcopter.step` is written by `make_quadcopter.py` beside it, which also says its volumes in closed form. `crates/rustaerial-cad/tests/data/hanging.py` loads a model that was imported from it into MuJoCo. Both check with `--check` that their files are up to date; after a change of what an import writes, the text of the second says how to make its model again.

## Licence

Contributions are licensed under the [MIT licence](LICENSE).
