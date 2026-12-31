# The terminal app

It shows a flight in a terminal while it is simulated, a recording, or a training that runs. You can change values, plot them and go back in time. It needs no graphics card and no display, so it also works on another computer over SSH. For light and shadow, and flying by hand, there is [the desktop app](viewer.md).

```text
 quadrotor.xml  paused                                               0.20 s  x1
── Flight ──────────────────── ── View with trails ─────────────────────────────
 chassis
 Height           0.98 m
 Speed            0.06 m/s
 Climb           -0.06 m/s                           ⣀⣀⣀
 Roll              0.0 deg                         ⢎⣉⣁⣠⣀⣉⠵⢀⡤⠤⠤⠤⢄⣀
 Pitch             0.0 deg                  ⡠⠔⠊⠉⠉⠉⢩⣝⣪⠁ ⠠ ⠉⡫⣶⣀   ⢀⡱
 Heading           0.0 deg                  ⠓⠤⢄⣀⡠⠤⠬⠚⢥⢭⣓⠛⡝⡩⠓⠓⠤⣉⠉⠉⠉
 Turning           0.0 deg/s              ⢀⣠⠔⣚⠥⣊⣑⠶⢮⣩⡇⢣⠬⠉⠉⠶⠭⣱⡚⠈⡇⣑⡒⡦⠤⣀⡀
 At x 0.00      y 0.00                ⢀⡠⠔⢮⣡⠒⠉⡲⠴⣉⡩⠒⠥⣤⠈⠒⠤⣄⣀⣀⣀⣠⠤⠊⠒⢤⢎⣉⢲⠣⠬⣉⡖⠒⢤⢄⣀
── Rotors ────────────────────    ⢀⣠⡔⠊⡩⠶⢎⢁⡠⠓⢫⣠⠒⠉⢑⠶⢎ ⡨⠓⠣⣀⠔⠉⠒⡴⢅⡈⢱⠓⠤⣀⡏⠑⠒⡼⣈⡉⢺⠢⠤⣹⡉⠒⠢⣤
 pack             99.8 % left  ⡠⡔⠊⢁⠤⠓⢍⢀⠤⠊⠑⢢⡔⠁ ⡩⠪⢅ ⡠⠋⠒⢤⡔⠁⠉⢲⠮⣀ ⡸⠑⠲⢄⡎⠈⠉⢲⠥⢄⠈⡏⠒⠢⠤⣏⠉⠒⢺
     16.70 V       7.6 A       ── Plots, last 10 s ─────────────────────────────
 front_left  ████  523 rad/s    1 body/chassis/position/z 0.979 m
 rear_left   ████  523 rad/s
 rear_right  ████  523 rad/s    1.00 ⡀
 front_right ████  523 rad/s         ⡇
                                     ⢱
                                     ⢸
                                0.98 ⠈⠂ 1

                                    0 s                 5 s                10 s
 Space run or pause  . step  r reset  w wind  Tab panels  ? help  q quit
```

## Start

It is a part of the program `rustaerial`, which [the tutorial](tutorial.md#install) installs. From the folder of this repository:

```sh
rustaerial tui examples/quadrotor.xml --set "actuator/*/control=2.943" --settle-rotors
```

The terminal needs at least 80 by 24 characters. With 160 by 48 everything is there at once; with less, some panels wait behind Tab.

A model opens paused. Space runs it, `?` shows all keys, and `q` ends the app. `--set`, `--settle-rotors`, `--timestep`, `--seed`, `--keyframe` and `--strict` mean the same as for `rustaerial run`, and so do the results, to the last bit.

**Only macOS has been tried, and there only by programs.** On Linux and Windows, CI has to run the tests first.

## Fly

| Key | What it does |
|---|---|
| Space | Run or pause |
| `.` and `>` | One step, or 100 |
| `r` | Back to the start |
| `-` and `+` | Slower, faster |
| `w` | Change the wind: type for example `5 0 0` for 5 m/s along x |
| `s` | Set any value as after `--set`: `actuator/*/control=3` |
| Left and Right | Look at an earlier or later moment, while the run goes on |
| Home and End | The start, and the present |

## Values and plots

Tab goes to the next panel: view and plots, parts and values, contacts and sensors. In a list, the arrows move and Enter opens a part or changes a value. `/` searches by words of the path or of the description. `p` plots the chosen value, and a `*` stands before those that are plotted. `t` changes how much time the plots show.

The mouse works too: click what you want to choose, and click the first line to run or pause. To select text for the clipboard, most terminals want Shift held down, and those of macOS Option (iTerm2) or Fn (Terminal).

## The 3D view

| Key | What it does |
|---|---|
| `h` `j` `k` `l` | Turn the camera |
| `H` `J` `K` `L` | Move it |
| `i` and `o` | Closer, farther |
| `f` | Follow the vehicle, or stop |
| `a` | See everything |
| `m` | Trail, forces, torques and so on, one by one |
| `v` | An image, lines, or lines of simple characters |

The view is made of lines, which every terminal can show. It is an image where the terminal and a graphics card allow it: in Kitty, Ghostty, WezTerm, iTerm2, and terminals that say they know Sixel. Over SSH, only Kitty and Ghostty get images by themselves, because their images are small. In the others `v` asks for them.

If the app is wrong about your terminal, set `TERMITE_IMAGE_PROTOCOL` to `kitty`, `iterm2`, `sixel`, or `cells` for none.

## Colours

The app uses the colours that the terminal has for its own text, so it fits dark and light ones. `--colours dark`, `--colours light` and the key `T` choose others, if the terminal has 256 colours or more. With `NO_COLOR` set, there are none.

## Look at a recording

A recording has only numbers, so it needs the model that it was made with:

```sh
rustaerial run examples/quadrotor.xml --seconds 5 --record flight.csv
rustaerial tui examples/quadrotor.xml flight.csv
```

The keys are the same, but nothing can be changed.

## Watch a training

A training can be watched if it allows it. [`training/train.py`](../training/train.py) does with `--watch`:

```sh
python training/train.py training/hover.toml --seed 1 --out hover-1 --watch
```

In another terminal on the same machine:

```sh
rustaerial tui --training
```

It lists all trainings. Enter opens one, Tab goes between its numbers and one of its environments, and `e` chooses another environment. `--training hover` opens the first whose title has this word, as soon as it is there.

```text
 hover, seed 1  running                                              task hover
── Training ────────────────────── ── Return of an episode ─────────────────────
 Environments       1 024           400
 Threads                8                                        ⢀⣀⣀⣀⣀
 Watched for    2 min 0 s           200            ⣀⣀⡠⠤⠤⠔⠒⠒⠒⠊⠉⠉⠉⠉⠁
 Steps         25 165 824                   ⢀⡠⠤⠤⠒⠉⠉
 Speed            209 715 steps/s     0 ⢀⠤⠒⠉⠁
 Simulated          4 194 s/s          0 s        50 s         100 s       150 s
 Episodes           6 000          ── Actions in an episode ────────────────────
 Return            257.78           400
 Length               310 actions                              ⣀⣀⡠⠤⠒⠒⠊
                      6.2 s         200               ⢀⣀⡠⠤⠔⠒⠒⠉⠉
                                              ⣀⣀⠤⠤⠔⠒⠒⠉⠁
                                      0 ⠠⠤⠒⠒⠉⠉
── Why episodes end ──────────────     0 s        50 s         100 s       150 s
                   lately  always  ── Steps in a second ────────────────────────
 time              54.5 %  29.5 %   300 000 ⣀⣀⢀⣀⣀⣀⡀⣀⣀⣀⣀⢀⣀⢀⣀⡀⣀⡀⣀⣀⢀⣀⢀⣀⡀⣀⡀
 crashed            5.5 %  30.5 %            ⢸⢸ ⣿ ⡇⡇⢸⡇⢸⢸⢸⢸ ⡇⡇⡇⡇⢸⢸⢸⢸ ⡇⡇⡇
 tilted            40.0 %  40.0 %   200 000  ⢸⢸ ⣿ ⡇⡇⢸⡇⢸⢸⢸⢸ ⡇⡇⡇⡇⢸⢸⢸⢸ ⡇⡇⡇
                                    100 000  ⠈⡞ ⡟ ⢱⠃⢸⠃⠈⡞⠈⡞ ⢱⠃⢱⠃⠈⡞⠈⡞ ⢱⠃⢱
                                              ⡇ ⡇ ⢸ ⢸  ⡇ ⡇ ⢸ ⢸  ⡇ ⡇ ⢸ ⢸
                                          0   ⡇ ⡇ ⢸ ⢸  ⡇ ⡇ ⢸ ⢸  ⡇ ⡇ ⢸ ⢸
                                           0 s       50 s       100 s      150 s
 Tab one environment  e another  Esc list  ? help  q quit
```

In your own program, two lines are enough:

```python
broadcast = rustaerial.Broadcast("my training")
broadcast.show(batch)
```

- **Watching changes nothing.** The policy is the same to the last bit, and the training goes on when the app is closed, hangs or crashes.
- **Only your own user can watch,** on the same machine, through a local socket. There is no network port. On another computer, log in there with SSH and start the app there.
- **You see samples of a flight,** at most 30 in a second. A training flies much faster than real time, so what lies between them is not shown.
- `RUSTAERIAL_TRAININGS` names another folder for the sockets, for both sides. It has to belong to your user alone.

[`rustaerial-watch`](../crates/rustaerial-watch/src/lib.rs) describes the format, for programs of your own.

## When it ends

The terminal is as it was before, also after an error, a crash or Ctrl+C. What went wrong is then below your command.

| Exit code | Meaning |
|---|---|
| 0 | You ended it |
| 1 | No terminal, one that cannot do what is needed, or a mistake in the app |
| 2 | The options or files do not fit together |
| 3 | The model cannot be read |
| 4 | The simulation had failed, and you did not reset it |

If the terminal looks wrong because another program wrote into it, Ctrl+L draws everything again.
