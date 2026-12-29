# Benchmarks

How long a step takes on one machine. The numbers say nothing about other machines, and they change with the code.

## Setup

| | |
|---|---|
| Machine | Apple M2 with 4 fast and 4 slow cores, 24 GB, on mains power |
| System | macOS 26.7 |
| Versions | rustaerial at change `add-flight-core`, Rust 1.101.0, default release settings; MuJoCo 4.2.0 from PyPI |
| Date | 29 December 2026 |
| Integrator | Semi-implicit Euler, 2 ms, without air |

```sh
cargo bench -p rustaerial-sim --bench stepping
python crates/rustaerial-sim/benches/free_body_mujoco.py
```

Each takes less than a minute. The second needs the packages of `conformance/references/requirements.txt`.

- **Free body:** a free joint and nothing else.
- **Tree of 10:** a free body with three arms of three damped hinges each, 15 velocities in all.
- A call makes 10 steps with every copy of a batch, or 1,000 steps with a single copy. The time includes reading and writing the stored states.
- A number is the time of a call divided by copies and steps. With several threads it is therefore not the time that one step takes, but the time after which the next one is done.
- There are 25 rounds. In each round every line is measured once, for about 30 ms and from the same start, so that a disturbance does not hit one line alone. The table has the median, the range of the middle half of the rounds, and the least.

**The machine was not idle.** Other programs kept about five of its eight cores busy all the time. So the lines with 8 threads say little: on a quieter machine they were up to 40 % lower. With one thread, compare the least times, which such disturbances hardly change.

Everything was run twice, and the tables show the first run. In the second, our medians differed by -2 to +3 % with one thread and by -10 to +17 % with eight; those of MuJoCo by -17 to +8 % and by +20 to +82 %.

## Results

Times are in ns for each step of a copy.

| Model | Copies | Bits | Threads | Median ns | Middle half | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| free body | 1 | 64 | 1 | 121 | 120 to 128 | 119 | 8.3 |
| free body | 64 | 64 | 1 | 130 | 128 to 131 | 127 | 7.7 |
| free body | 64 | 64 | 8 | 194 | 162 to 208 | 134 | 5.1 |
| free body | 1024 | 64 | 1 | 131 | 129 to 134 | 127 | 7.6 |
| free body | 1024 | 64 | 8 | 78 | 71 to 85 | 49 | 12.8 |
| free body | 16384 | 64 | 1 | 132 | 131 to 144 | 127 | 7.6 |
| free body | 16384 | 64 | 8 | 48 | 42 to 58 | 33 | 21.0 |
| tree of 10 | 1 | 64 | 1 | 1725 | 1698 to 1845 | 1679 | 0.6 |
| tree of 10 | 64 | 64 | 1 | 1755 | 1717 to 1900 | 1700 | 0.6 |
| tree of 10 | 64 | 64 | 8 | 1159 | 952 to 1265 | 742 | 0.9 |
| tree of 10 | 1024 | 64 | 1 | 1744 | 1709 to 1862 | 1689 | 0.6 |
| tree of 10 | 1024 | 64 | 8 | 630 | 489 to 707 | 411 | 1.6 |
| tree of 10 | 16384 | 64 | 1 | 1777 | 1743 to 1869 | 1715 | 0.6 |
| tree of 10 | 16384 | 64 | 8 | 440 | 420 to 497 | 344 | 2.3 |
| free body | 1 | 32 | 1 | 136 | 134 to 155 | 132 | 7.3 |
| free body | 64 | 32 | 1 | 143 | 141 to 146 | 139 | 7.0 |
| free body | 64 | 32 | 8 | 192 | 160 to 217 | 134 | 5.2 |
| free body | 1024 | 32 | 1 | 144 | 141 to 153 | 140 | 6.9 |
| free body | 1024 | 32 | 8 | 78 | 64 to 84 | 49 | 12.8 |
| free body | 16384 | 32 | 1 | 143 | 141 to 158 | 139 | 7.0 |
| free body | 16384 | 32 | 8 | 45 | 39 to 58 | 33 | 22.4 |
| tree of 10 | 1 | 32 | 1 | 1705 | 1664 to 1830 | 1647 | 0.6 |
| tree of 10 | 64 | 32 | 1 | 1727 | 1684 to 1980 | 1662 | 0.6 |
| tree of 10 | 64 | 32 | 8 | 1129 | 905 to 1237 | 675 | 0.9 |
| tree of 10 | 1024 | 32 | 1 | 1696 | 1672 to 1896 | 1651 | 0.6 |
| tree of 10 | 1024 | 32 | 8 | 583 | 451 to 706 | 396 | 1.7 |
| tree of 10 | 16384 | 32 | 1 | 1750 | 1699 to 1843 | 1679 | 0.6 |
| tree of 10 | 16384 | 32 | 8 | 420 | 400 to 446 | 342 | 2.4 |

What this shows:

- The time for the tree is about 170 ns for each body, more than the 121 ns of a single free body on its shorter path.
- One thread needs the same time for each copy from 64 to 16,384 copies.
- With 8 threads, 16,384 copies run 2.8 times (free body) and 4.0 times (tree) as fast as with one.
- Threads need work: 64 free bodies for 10 steps take 0.08 ms in all, and 8 threads make that slower.
- 32 bit is not faster than 64 bit. Physics handles one copy at a time, so the processor probably cannot use that twice as many small numbers fit into its registers.

## Free body in MuJoCo

The same body, step, integrator and number of steps for each call. The start speeds are random numbers from the same range. From an equal start, the two programs differ by less than 1e-13 after 1,000 steps. The loops over steps and copies run in MuJoCo's C and C++ code: `mj_step(model, data, nstep)` for one copy and `rollout` for many. Python makes one call for each call of ours.

| Parts | Copies | Bits | Threads | Median ns | Middle half | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| all parts | 1 | 64 | 1 | 1301 | 1263 to 1502 | 1250 | 0.8 |
| all parts | 64 | 64 | 1 | 1337 | 1317 to 1535 | 1307 | 0.7 |
| all parts | 64 | 64 | 8 | 765 | 743 to 868 | 432 | 1.3 |
| all parts | 1024 | 64 | 1 | 1771 | 1358 to 1783 | 1309 | 0.6 |
| all parts | 1024 | 64 | 8 | 508 | 445 to 592 | 277 | 2.0 |
| all parts | 16384 | 64 | 1 | 1449 | 1402 to 1487 | 1326 | 0.7 |
| all parts | 16384 | 64 | 8 | 334 | 319 to 356 | 266 | 3.0 |
| unused parts off | 1 | 64 | 1 | 1250 | 1080 to 1283 | 1073 | 0.8 |
| unused parts off | 64 | 64 | 1 | 1160 | 1142 to 1236 | 1135 | 0.9 |
| unused parts off | 64 | 64 | 8 | 708 | 671 to 977 | 615 | 1.4 |
| unused parts off | 1024 | 64 | 1 | 1316 | 1157 to 1417 | 1134 | 0.8 |
| unused parts off | 1024 | 64 | 8 | 452 | 395 to 544 | 277 | 2.2 |
| unused parts off | 16384 | 64 | 1 | 1269 | 1181 to 1350 | 1137 | 0.8 |
| unused parts off | 16384 | 64 | 8 | 290 | 267 to 315 | 210 | 3.4 |

"Unused parts off" switches off constraints, contact, springs, dampers, actuators and sensors, which this model does not have.

With those parts off, MuJoCo takes 9 times as long as rustaerial for one copy (least times, 1073 ns and 119 ns), and 6 times as long for 16,384 copies with 8 threads (medians, 290 ns and 48 ns). Read this with care:

- A single free body is the best case for us, because we have a path made for it. MuJoCo sends it through its general steps, and prepares data that users of its other functions expect.
- It says nothing about models with joints or contact. Contact does not exist here yet, and trees were not compared.
- `rollout` stores the state after each of the 10 steps, and we store the last. This costs MuJoCo little: with one thread, `rollout` takes 5 to 6 % longer for each step than `mj_step` alone, by the least times and everything included.
- MuJoCo was used as published on PyPI, not compiled for this machine.
