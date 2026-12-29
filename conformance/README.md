# Conformance

Each case compares a result of ours with files that JSBSim or MuJoCo made. The comparison itself needs no Python:

```sh
cargo run -p rustaerial-conformance
```

It prints every result, writes `report.md` and `report.json` to `target/conformance/`, and exits with an error if a case fails, cannot be read, or if there are no cases. To use other folders, name the suite and then the report folder: `cargo run -p rustaerial-conformance -- <suite> <report>`.

## What is here

| Path | Content |
|---|---|
| `features.toml` | The features whose status is reported |
| `cases/<case>/case.toml` | What is tested, against what, and how exactly |
| `cases/<case>/<program>.xml` | Model for the reference program, written by us |
| `cases/<case>/<program>.toml` | How to run it: duration, sample interval, start values |
| `cases/<case>/reference-<program>.csv` | Its results |
| `cases/<case>/reference-<program>.toml` | Where they come from: program, version, script, input files, integrator, step, number of samples |
| `references/` | The script that makes the results, and the pinned versions |

## Adding a case

1. Create a folder in `cases/`. Write the model and the run settings for each reference program yourself; `falling-body` is an example. Never add JSBSim's own aircraft, engine or script files: they are under the LGPL.
2. Write `case.toml`:

   ```toml
   description = "A body falls without air"
   features = ["free-fall"]            # ids from features.toml

   [subject]
   kind = "closed-form"                # the only kind so far
   parameters = { g = 9.81, h = 100.0 }
   signals = { "body.z" = "h - g*t^2/2", "body.vz" = "-g*t" }

   [[reference]]                       # one for each program
   program = "mujoco"
   file = "reference-mujoco.csv"

   [reference.tolerance."body.z"]      # one for each signal
   absolute = 1e-9                     # in the unit of the signal
   relative = 0.0                      # share of the reference value
   reason = "why this size"

   [reference.tolerance."body.vz"]
   absolute = 1e-9
   relative = 0.0
   reason = "why this size"
   ```

3. Make the reference files. This needs Python 3.12 or newer. Install the pinned programs in a virtual environment, then name the case:

   ```sh
   python -m pip install -r conformance/references/requirements.txt
   python conformance/references/generate.py --write <case>
   python conformance/references/generate.py --check <case>
   ```

4. Run the comparison. Then change a formula slightly and see the case fail, so that you know the tolerance is not too wide.

## Rules

- A value passes when `|ours - reference| <= absolute + relative * |reference|`. Give the reason for the size, such as the error of the integrator at that step. "It passes" is not a reason.
- The CSV header is `time,<signal>,...`. Values are in SI units, with x forward, y left and z up. Times increase from row to row, and the number of rows must match `samples` in the origin file.
- The subject, the CSV file and the tolerances must name the same signals. Anything missing is an error, so that nothing is skipped unseen.
- Formulas may use `t`, `pi`, the parameters, `+ - * / ^`, brackets, and `sin`, `cos`, `tan`, `sinh`, `cosh`, `tanh`, `atan`, `exp`, `ln`, `sqrt` and `abs`.

## Reading the report

For each reference, the report gives the largest error and the value that comes closest to its own limit, with their time and share of the tolerance.

| Status of a feature | Meaning |
|---|---|
| unverified | No case covers it, or a case that does is not passing |
| harness only | Its cases pass, but their subject is a closed form |

A closed form shows that the references and this harness are right. It runs none of our simulation code, so it proves nothing about the engine. That is why there is no status "verified" yet: it comes with `add-flight-core`, which adds the engine as a subject.
