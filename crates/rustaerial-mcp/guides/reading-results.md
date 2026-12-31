# Reading results

## The answer of run

- `is_complete` says whether all steps were made. If it is false, `end` is `paused`, when the time
  limit of the call was reached, or `failed`, when a number was not finite any more. A run that was
  paused can go on: call `run` again with `steps` = `steps_left`.
- `state_at_end` is the state after the last step. `end_s` is the simulated time since the start of
  the model, not of this run.
- `first_touch` names the two bodies and shapes that touched first. For a drone in the air, that
  is most often a crash. `contacts` is what touches at the end.
- `failures` says for each copy when and where the first number was not finite.

## Curves

`run` keeps curves under a name such as `result-1`. The last 16 results and the last 8 models stay;
to keep a result for longer, write it to a file with `save_result`.

- `read_result` without `values` lists all curves in short. Choose with paths or patterns:
  `body/chassis/position/z`, `rotor/*/speed`. A path also chooses everything below it:
  `sensor/gyro` has many curves, `sensor/gyro/value` only those of the reading.
- `min` and `max` are of all rows, with their times. `points` are only some of the rows if
  `is_thinned` is true, but always with the peaks.
- With `full`, every row is shown, in parts. Ask for a few curves and a short time.
- An answer has at most 32 KiB. If a list was cut, what stands beside it, such as
  `curves_shown`, has `next`: call again with `from` = that number.
- A sensor shows 0 until its first reading arrives, for example during its `delay`. That is no
  measurement, but it counts for `min`, `max` and `mean`: choose a later `start_s`. A sensor
  without errors has its first reading after the first step.
- If `rows_were_given_up` is true in the answer of `run`, the curves needed too much memory, and
  there are fewer rows than usual. Choose fewer `values` to get all.
- Null means that there is no number. A limit that is not set is null in `list_values`, such as
  `rotor/front_left/motor_current_limit` of a motor without one.

## How exact it is

The numbers are those of `rustaerial run` with the same model and values, to the last digit. That
does not make them true: the model is only as good as its masses, `ct` and `cp`. Compare two time
steps before you trust a small difference.
