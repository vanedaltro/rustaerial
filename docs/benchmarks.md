# Benchmarks

How long a step takes on one machine. The numbers say nothing about other machines, and they change with the code.

The first parts are from before there were rotors. [A later one](#quadcopter-with-rotors) is about a quadcopter, beside MuJoCo, JSBSim and our targets, [the next](#when-threads-gain) is about threads, [another](#contact) about contact, [one](#learning-environments) about learning environments in Python, and [one](#drawing) about pictures. [The last](#your-own-machine) tells how to measure your own model and machine.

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
- It says nothing about models with joints or contact. Contact did not exist here then, and trees were not compared.
- `rollout` stores the state after each of the 10 steps, and we store the last. This costs MuJoCo little: with one thread, `rollout` takes 5 to 6 % longer for each step than `mj_step` alone, by the least times and everything included.
- MuJoCo was used as published on PyPI, not compiled for this machine.

## Quadcopter with rotors

Measured on 30 December 2026 at change `add-rotor-propulsion`, on the same machine and system.

```sh
cargo bench -p rustaerial-sim --bench stepping -- quadrotor
cargo bench -p rustaerial-sim --bench stepping -- "free body"
python crates/rustaerial-sim/benches/quadrotor_references.py
```

- **Ours** is `examples/quadrotor.xml` with its aerial block: a free body with four rotors, four motors, a battery and a drag area, at 2 ms. It has no sensors, because we had none yet, and no floor. Each motor carries a quarter of the weight, and the rotors turn from the start.
- The file asks for Runge-Kutta 4, which calculates all forces four times in a step. Euler does it once.
- These three programs ran in turns, four times. The tables have the median of the four medians, the smallest and largest of them, and the least time of all.
- The machine was busy with other programs, as before: its load average was about 12, for 8 cores.

| Model | Copies | Bits | Threads | Median ns | Range | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| quadrotor, Euler | 1 | 64 | 1 | 452 | 447 to 455 | 441 | 2.2 |
| quadrotor, Euler | 64 | 64 | 1 | 480 | 478 to 486 | 467 | 2.1 |
| quadrotor, Euler | 64 | 64 | 8 | 331 | 288 to 376 | 233 | 3.0 |
| quadrotor, Euler | 1024 | 64 | 1 | 479 | 474 to 510 | 465 | 2.1 |
| quadrotor, Euler | 1024 | 64 | 8 | 152 | 134 to 182 | 119 | 6.6 |
| quadrotor, Euler | 16384 | 64 | 1 | 482 | 474 to 505 | 466 | 2.1 |
| quadrotor, Euler | 16384 | 64 | 8 | 110 | 105 to 123 | 91 | 9.0 |
| quadrotor, Runge-Kutta 4 | 1 | 64 | 1 | 1076 | 1070 to 1099 | 1059 | 0.9 |
| quadrotor, Runge-Kutta 4 | 64 | 64 | 1 | 1113 | 1102 to 1130 | 1085 | 0.9 |
| quadrotor, Runge-Kutta 4 | 64 | 64 | 8 | 630 | 575 to 727 | 476 | 1.6 |
| quadrotor, Runge-Kutta 4 | 1024 | 64 | 1 | 1120 | 1101 to 1177 | 1085 | 0.9 |
| quadrotor, Runge-Kutta 4 | 1024 | 64 | 8 | 308 | 274 to 368 | 243 | 3.2 |
| quadrotor, Runge-Kutta 4 | 16384 | 64 | 1 | 1129 | 1111 to 1184 | 1089 | 0.9 |
| quadrotor, Runge-Kutta 4 | 16384 | 64 | 8 | 258 | 240 to 278 | 218 | 3.9 |
| quadrotor, Euler | 1 | 32 | 1 | 414 | 412 to 414 | 406 | 2.4 |
| quadrotor, Euler | 64 | 32 | 1 | 440 | 436 to 444 | 428 | 2.3 |
| quadrotor, Euler | 64 | 32 | 8 | 303 | 281 to 381 | 230 | 3.3 |
| quadrotor, Euler | 1024 | 32 | 1 | 442 | 437 to 451 | 428 | 2.3 |
| quadrotor, Euler | 1024 | 32 | 8 | 139 | 125 to 165 | 108 | 7.2 |
| quadrotor, Euler | 16384 | 32 | 1 | 440 | 437 to 457 | 428 | 2.3 |
| quadrotor, Euler | 16384 | 32 | 8 | 104 | 97 to 110 | 86 | 9.7 |
| quadrotor, Runge-Kutta 4 | 1 | 32 | 1 | 1018 | 1013 to 1104 | 997 | 1.0 |
| quadrotor, Runge-Kutta 4 | 64 | 32 | 1 | 1054 | 1052 to 1065 | 1033 | 0.9 |
| quadrotor, Runge-Kutta 4 | 64 | 32 | 8 | 594 | 554 to 736 | 426 | 1.7 |
| quadrotor, Runge-Kutta 4 | 1024 | 32 | 1 | 1058 | 1056 to 1168 | 1037 | 0.9 |
| quadrotor, Runge-Kutta 4 | 1024 | 32 | 8 | 296 | 263 to 349 | 235 | 3.4 |
| quadrotor, Runge-Kutta 4 | 16384 | 32 | 1 | 1084 | 1057 to 1105 | 1037 | 0.9 |
| quadrotor, Runge-Kutta 4 | 16384 | 32 | 8 | 242 | 231 to 270 | 210 | 4.1 |
| free body | 1 | 64 | 1 | 123 | 122 to 123 | 120 | 8.1 |
| free body | 64 | 64 | 1 | 134 | 133 to 135 | 131 | 7.5 |
| free body | 64 | 64 | 8 | 151 | 132 to 169 | 101 | 6.6 |
| free body | 1024 | 64 | 1 | 134 | 134 to 144 | 131 | 7.4 |
| free body | 1024 | 64 | 8 | 53 | 44 to 60 | 38 | 18.9 |
| free body | 16384 | 64 | 1 | 134 | 134 to 138 | 131 | 7.4 |
| free body | 16384 | 64 | 8 | 36 | 31 to 40 | 28 | 28.2 |

### With sensors

Measured at change `add-sensors` on 30 December 2026, on the same machine and system:

```sh
cargo bench -p rustaerial-sim --bench stepping -- "quadrotor, Euler" IMU
```

- The drone of above, with an accelerometer and a gyroscope that measure in every step. The **exact** ones have no errors. The **noisy** ones have noise, a bias at the start, bias instability and a delay of 4 ms.
- The three models took turns in every round. The program ran four times, and the columns are those of the table above.
- The machine was busy (load average 9 to 11) and slower than when the table above was made: the drone without sensors took 766 ns instead of 452, and so did the version from before this change. So compare these lines only with each other.

| Model | Copies | Bits | Threads | Median ns | Range | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| quadrotor, Euler | 1 | 64 | 1 | 766 | 764 to 766 | 759 | 1.3 |
| quadrotor, Euler | 64 | 64 | 1 | 808 | 807 to 841 | 776 | 1.2 |
| quadrotor, Euler | 64 | 64 | 8 | 375 | 363 to 388 | 342 | 2.7 |
| quadrotor, Euler | 1024 | 64 | 1 | 799 | 788 to 806 | 740 | 1.3 |
| quadrotor, Euler | 1024 | 64 | 8 | 184 | 181 to 194 | 170 | 5.4 |
| quadrotor, Euler | 16384 | 64 | 1 | 770 | 764 to 776 | 746 | 1.3 |
| quadrotor, Euler | 16384 | 64 | 8 | 146 | 143 to 149 | 134 | 6.8 |
| quadrotor and exact IMU, Euler | 1 | 64 | 1 | 1031 | 1028 to 1033 | 1021 | 1.0 |
| quadrotor and exact IMU, Euler | 64 | 64 | 1 | 1084 | 1072 to 1092 | 1020 | 0.9 |
| quadrotor and exact IMU, Euler | 64 | 64 | 8 | 454 | 447 to 458 | 413 | 2.2 |
| quadrotor and exact IMU, Euler | 1024 | 64 | 1 | 1086 | 1082 to 1091 | 1021 | 0.9 |
| quadrotor and exact IMU, Euler | 1024 | 64 | 8 | 230 | 226 to 261 | 208 | 4.3 |
| quadrotor and exact IMU, Euler | 16384 | 64 | 1 | 1036 | 1032 to 1047 | 1012 | 1.0 |
| quadrotor and exact IMU, Euler | 16384 | 64 | 8 | 198 | 197 to 202 | 185 | 5.0 |
| quadrotor and noisy IMU, Euler | 1 | 64 | 1 | 2080 | 2071 to 2107 | 2059 | 0.5 |
| quadrotor and noisy IMU, Euler | 64 | 64 | 1 | 2160 | 2152 to 2183 | 2121 | 0.5 |
| quadrotor and noisy IMU, Euler | 64 | 64 | 8 | 710 | 697 to 777 | 654 | 1.4 |
| quadrotor and noisy IMU, Euler | 1024 | 64 | 1 | 2182 | 2154 to 2204 | 2004 | 0.5 |
| quadrotor and noisy IMU, Euler | 1024 | 64 | 8 | 390 | 388 to 414 | 363 | 2.6 |
| quadrotor and noisy IMU, Euler | 16384 | 64 | 1 | 1998 | 1984 to 2035 | 1965 | 0.5 |
| quadrotor and noisy IMU, Euler | 16384 | 64 | 8 | 360 | 355 to 365 | 331 | 2.8 |
| quadrotor, Euler | 1 | 32 | 1 | 691 | 687 to 711 | 684 | 1.4 |
| quadrotor, Euler | 64 | 32 | 1 | 727 | 725 to 729 | 695 | 1.4 |
| quadrotor, Euler | 64 | 32 | 8 | 368 | 357 to 379 | 343 | 2.7 |
| quadrotor, Euler | 1024 | 32 | 1 | 718 | 699 to 724 | 650 | 1.4 |
| quadrotor, Euler | 1024 | 32 | 8 | 166 | 165 to 171 | 148 | 6.0 |
| quadrotor, Euler | 16384 | 32 | 1 | 688 | 678 to 695 | 663 | 1.5 |
| quadrotor, Euler | 16384 | 32 | 8 | 135 | 134 to 137 | 117 | 7.4 |
| quadrotor and exact IMU, Euler | 1 | 32 | 1 | 928 | 927 to 930 | 906 | 1.1 |
| quadrotor and exact IMU, Euler | 64 | 32 | 1 | 938 | 916 to 957 | 877 | 1.1 |
| quadrotor and exact IMU, Euler | 64 | 32 | 8 | 430 | 425 to 444 | 407 | 2.3 |
| quadrotor and exact IMU, Euler | 1024 | 32 | 1 | 982 | 939 to 983 | 906 | 1.0 |
| quadrotor and exact IMU, Euler | 1024 | 32 | 8 | 214 | 211 to 226 | 196 | 4.7 |
| quadrotor and exact IMU, Euler | 16384 | 32 | 1 | 934 | 930 to 937 | 913 | 1.1 |
| quadrotor and exact IMU, Euler | 16384 | 32 | 8 | 184 | 179 to 189 | 160 | 5.4 |
| quadrotor and noisy IMU, Euler | 1 | 32 | 1 | 1931 | 1931 to 1936 | 1919 | 0.5 |
| quadrotor and noisy IMU, Euler | 64 | 32 | 1 | 2006 | 1971 to 2010 | 1868 | 0.5 |
| quadrotor and noisy IMU, Euler | 64 | 32 | 8 | 657 | 643 to 699 | 614 | 1.5 |
| quadrotor and noisy IMU, Euler | 1024 | 32 | 1 | 2022 | 2021 to 2027 | 1858 | 0.5 |
| quadrotor and noisy IMU, Euler | 1024 | 32 | 8 | 362 | 358 to 370 | 328 | 2.8 |
| quadrotor and noisy IMU, Euler | 16384 | 32 | 1 | 1860 | 1846 to 1864 | 1829 | 0.5 |
| quadrotor and noisy IMU, Euler | 16384 | 32 | 8 | 326 | 324 to 341 | 300 | 3.1 |

- **Exact sensors** add 265 ns to a step of one copy, or 35 %.
- **Noisy sensors** add 1.3 us, so a step takes 2.7 times as long. Most of this are 36 random numbers with a normal distribution, 24 of them for the bias instability. With 8 threads and 16,384 copies it is 2.5 times. A sensor with a lower `rate` needs them less often.

**Long delays cost time in every step,** also in those that measure nothing: all readings on their way are checked, and those of a batch are copied into and out of its blocks. Median ns per step of `examples/quadrotor.xml` with 64-bit numbers, one thread, and an accelerometer and a gyroscope without errors, measured on 30 December 2026 while the machine was busy (load average 20):

| Delay | Rate | Readings kept for each sensor | 1 copy | 64 copies |
|---|---|---|---|---|
| none | 500 Hz | 0 | 2408 | 2413 |
| 20 ms | 500 Hz | 10 | 2402 | 2463 |
| 200 ms | 500 Hz | 100 | 2489 | 3120 |
| 200 ms | 100 Hz | 21 | 2234 | 2406 |
| 2 s | 500 Hz | 1000 | 4142 | 12873 |

```sh
rustaerial bench model.xml --copies 64 --threads 1 --rounds 9 --set "actuator/*/control=2.943" --settle-rotors
```

A `rate` that is no higher than that of the real sensor avoids most of it.

**A model without sensors became a little slower too.** The version before this change and this one ran in turns, four times, each being the first one twice:

| Model | Bits | Threads | Change of the medians | Change of the least times |
|---|---|---|---|---|
| free body | 64 | 1 | +4 to +5 % | +2 to +7 % |
| free body | 32 | 1 | +2 to +5 % | +3 to +5 % |
| quadrotor, Euler | 64 | 1 | +1 to +4 % | +2 to +3 % |
| quadrotor, Euler | 32 | 1 | -1 to 0 % | -3 to +1 % |

That is about 10 ns for each step of a free body. No code of a sensor runs then, but a copy has three more arrays, which are empty, and the compiler arranges the rest differently.

### The same drone in MuJoCo

MuJoCo flies the same file, where plain forces take the place of our rotors, motors, battery and drag. So it calculates less than we do there. "All parts" includes the two sensors and the search for contacts with the floor, but the drone touches nothing. "Unused parts off" leaves out constraints, contacts, springs, dampers and sensors. What the free body needs care with, above, holds here too.

### The F450 of JSBSim

JSBSim 1.3.3 as published on PyPI flies the F450 that comes with it, at its own step of 8.3 ms, with turning rotors. Python calls `run()` for each step, which is part of the time. Its model is not ours: it also has a flight controller, sensors with noise, landing gear, a round planet and an atmosphere, but no battery. The same file flies here since `add-flight-control`; [another part](#aircraft-beside-jsbsim) compares both.

JSBSim has no batches. Eight programs at the same time made 0.83 to 0.99 million steps per second together (medians of the four runs).

| Program | Copies | Bits | Threads | Median ns | Range | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| MuJoCo, Euler, all parts | 1 | 64 | 1 | 1474 | 1433 to 1514 | 1424 | 0.7 |
| MuJoCo, Euler, all parts | 64 | 64 | 1 | 1636 | 1589 to 1653 | 1578 | 0.6 |
| MuJoCo, Euler, all parts | 64 | 64 | 8 | 570 | 549 to 605 | 415 | 1.8 |
| MuJoCo, Euler, all parts | 1024 | 64 | 1 | 1618 | 1587 to 1638 | 1574 | 0.6 |
| MuJoCo, Euler, all parts | 1024 | 64 | 8 | 352 | 296 to 375 | 283 | 2.8 |
| MuJoCo, Euler, all parts | 16384 | 64 | 1 | 1638 | 1610 to 1684 | 1582 | 0.6 |
| MuJoCo, Euler, all parts | 16384 | 64 | 8 | 321 | 298 to 336 | 270 | 3.1 |
| MuJoCo, Euler, unused parts off | 1 | 64 | 1 | 1222 | 1204 to 1248 | 1197 | 0.8 |
| MuJoCo, Euler, unused parts off | 64 | 64 | 1 | 1362 | 1338 to 1377 | 1318 | 0.7 |
| MuJoCo, Euler, unused parts off | 64 | 64 | 8 | 528 | 489 to 612 | 368 | 1.9 |
| MuJoCo, Euler, unused parts off | 1024 | 64 | 1 | 1350 | 1336 to 1363 | 1315 | 0.7 |
| MuJoCo, Euler, unused parts off | 1024 | 64 | 8 | 292 | 252 to 338 | 237 | 3.4 |
| MuJoCo, Euler, unused parts off | 16384 | 64 | 1 | 1386 | 1341 to 1436 | 1319 | 0.7 |
| MuJoCo, Euler, unused parts off | 16384 | 64 | 8 | 275 | 259 to 289 | 231 | 3.6 |
| MuJoCo, Runge-Kutta 4, all parts | 1 | 64 | 1 | 5468 | 5416 to 5601 | 5326 | 0.2 |
| MuJoCo, Runge-Kutta 4, all parts | 64 | 64 | 1 | 5820 | 5761 to 5857 | 5635 | 0.2 |
| MuJoCo, Runge-Kutta 4, all parts | 64 | 64 | 8 | 1362 | 1286 to 1532 | 1098 | 0.7 |
| MuJoCo, Runge-Kutta 4, all parts | 1024 | 64 | 1 | 5867 | 5742 to 6001 | 5618 | 0.2 |
| MuJoCo, Runge-Kutta 4, all parts | 1024 | 64 | 8 | 1196 | 1067 to 1292 | 981 | 0.8 |
| MuJoCo, Runge-Kutta 4, all parts | 16384 | 64 | 1 | 5964 | 5740 to 6171 | 5678 | 0.2 |
| MuJoCo, Runge-Kutta 4, all parts | 16384 | 64 | 8 | 1148 | 1137 to 1204 | 972 | 0.9 |
| MuJoCo, Runge-Kutta 4, unused parts off | 1 | 64 | 1 | 4731 | 4622 to 4831 | 4515 | 0.2 |
| MuJoCo, Runge-Kutta 4, unused parts off | 64 | 64 | 1 | 5056 | 4892 to 5205 | 4878 | 0.2 |
| MuJoCo, Runge-Kutta 4, unused parts off | 64 | 64 | 8 | 1176 | 1161 to 1214 | 955 | 0.9 |
| MuJoCo, Runge-Kutta 4, unused parts off | 1024 | 64 | 1 | 5018 | 4915 to 5132 | 4873 | 0.2 |
| MuJoCo, Runge-Kutta 4, unused parts off | 1024 | 64 | 8 | 1034 | 937 to 1068 | 858 | 1.0 |
| MuJoCo, Runge-Kutta 4, unused parts off | 16384 | 64 | 1 | 5146 | 4983 to 5290 | 4941 | 0.2 |
| MuJoCo, Runge-Kutta 4, unused parts off | 16384 | 64 | 8 | 1002 | 948 to 1038 | 834 | 1.0 |
| JSBSim, F450 | 1 | 64 | 1 | 5048 | 4876 to 5083 | 4819 | 0.2 |

### Against the targets

[ROADMAP.md](../ROADMAP.md#speed-targets) has the targets. None of them can be judged fully yet.

| Target | So far |
|---|---|
| The JSBSim F450 model, one core: 5 times JSBSim | **Missed.** The same file takes 5205 ns with Runge-Kutta 4 and 3425 ns with Euler, and 5201 ns in JSBSim at the same time: [1.0 and 1.5 times as fast](#aircraft-beside-jsbsim). Our own quadcopter takes 441 ns with Euler and 1059 ns with Runge-Kutta 4, against 4819 ns of the F450 (least times): 10.9 and 4.6 times as fast, but without controller, sensors and gear |
| A quadcopter with rotors and sensors but no contact, all cores: 5 million environment steps per second | 9.0 million steps of 2 ms with Euler, 3.9 million with Runge-Kutta 4 (medians, 16,384 copies, 64 bit), both without sensors. **Missed with noisy sensors**: on a slower day they allowed 2.8 million steps with Euler in 64 bit and 3.1 million in 32 bit, exact ones 5.0 and 5.4 million, and none 6.8 and 7.4 million. An environment step of several physics steps divides this. [As learning environments](#learning-environments), with observations, rewards and resets, it is 7.6 million without and 4.3 million with noisy sensors, which misses it by 15 % |
| A quadcopter costs little more than a free body (the first goal of `add-rotor-propulsion`) | **Missed**, and replaced by the target above. With Euler it takes 3.7 times as long: 441 ns against 120 ns. The four rotors, their motors, the battery and the drag area cost about 320 ns |

What else this shows:

- With one thread and one copy, MuJoCo with unused parts off takes 2.7 times as long as we do with Euler, and 4.3 times with Runge-Kutta 4 (least times). With 8 threads and 16,384 copies it is 2.5 and 3.9 times (medians).
- 32 bit is 5 to 8 % faster here, unlike for the free body: least times, one thread.
- 8 threads make 16,384 copies 4.4 times as fast as one, beside the other programs.

## Aircraft beside JSBSim

Measured on 1 January 2027, on the machine of above, with JSBSim 1.3.3 as published on PyPI:

```sh
cargo build --release -p rustaerial-cli
python conformance/references/with_jsbsim.py --fetch ../jsbsim-aircraft
python conformance/references/speed_with_jsbsim.py ../jsbsim-aircraft
```

- Both programs fly the same file from the same start, with fixed commands: one copy, one thread, 64 bit, 120 steps per second. JSBSim uses the integrators that it has without other orders. Ours are Runge-Kutta 4, the default for such files, and Euler.
- Python calls `run()` for each step of JSBSim, which is part of the time.
- **Parts of ours** is about the same work. Fuel engines and outputs are taken out of a copy of the file. JSBSim still does more there: its Earth is round and turns, and it sets all of its properties.
- **As published** is the whole file. JSBSim then also computes fuel engines, which have no effect here. The F450, the sailplane and the courier have none, so their lines are about the same work too.
- The F450 climbs slowly and turns with its own controller, with four motors, sensors and their noise.
- The programs took turns in nine rounds.

### With control systems and electric motors

Measured at change `add-flight-control`. **The machine was very busy:** the load average was 32 to 36 on eight cores. The table has the least times. The medians were up to 1.8 times as long for JSBSim and 1.02 times for ours, so only the least times can be compared. An earlier round at a load of 9 to 15 had least times within 4 % of these for JSBSim.

| Aircraft | JSBSim ns | Runge-Kutta 4 ns | Euler ns | Speed with Runge-Kutta 4 | Speed with Euler |
|---|---|---|---|---|---|
| F450, as published | 5201 | 5205 | 3425 | 1.0 times JSBSim | 1.5 times |
| courier, ours | 2668 | 3158 | 1478 | 0.8 | 1.8 |
| sailplane, ours | 2826 | 3092 | 947 | 0.9 | 3.0 |
| `c172x`, parts of ours | 6409 | 8279 | 4901 | 0.8 | 1.3 |
| `c310`, parts of ours | 6797 | 6805 | 3324 | 1.0 | 2.0 |
| `sgs126`, parts of ours | 3566 | 3900 | 1444 | 0.9 | 2.5 |
| `c172x`, as published | 6733 | 8289 | 4950 | 0.8 | 1.4 |
| `c310`, as published | 7252 | 6784 | 3325 | 1.1 | 2.2 |
| `sgs126`, as published | 3585 | 3899 | 1440 | 0.9 | 2.5 |

**The goal of 5 times JSBSim for the F450 is missed by far.** With Euler, more than half of our time goes into its control system: 576 operations in every step, which are done one after the other, and a third of them only copy a number. A control system runs once in a step with each integrator, so it costs the same with both. Most of what else Runge-Kutta 4 costs are forces that it computes four times.

Other models need about the same work as before this change, counted in instructions of the processor as in the table at the end of this part:

| Model | Instructions for a step, before | After | Change |
|---|---|---|---|
| quadrotor, Euler | 51424 | 51571 | +0.3 % |
| quadrotor, Runge-Kutta 4 | 125829 | 125897 | +0.1 % |
| sailplane, Euler | 16272 to 16407 | 16659 | +2 % |
| sailplane, Runge-Kutta 4 | 55128 to 55153 | 56243 | +2 % |

### Gliding, before control systems

Measured at change `add-jsbsim-models`, when control systems had no effect here. They were taken out of "parts of ours" in both programs. All of it ran three times, and the table has the least times of all three. **The machine was very busy:** the load average was between 64 and 85 on eight cores. The medians were up to 1.9 times the least times for JSBSim and up to 1.7 times for ours, and only the least times can be compared.

| Aircraft | JSBSim ns | Runge-Kutta 4 ns | Euler ns | Speed with Runge-Kutta 4 | Speed with Euler |
|---|---|---|---|---|---|
| sailplane, ours | 2729 | 3039 | 926 | 0.9 times JSBSim | 2.9 times |
| `c172x`, parts of ours | 3668 | 4728 | 1404 | 0.8 | 2.6 |
| `c310`, parts of ours | 4293 | 5088 | 1562 | 0.8 | 2.7 |
| `sgs126`, parts of ours | 3282 | 3587 | 1078 | 0.9 | 3.0 |
| `c172x`, as published | 6799 | 4750 | 1427 | 1.4 | 4.8 |
| `c310`, as published | 7320 | 5115 | 1568 | 1.4 | 4.7 |
| `sgs126`, as published | 3577 | 3594 | 1079 | 1.0 | 3.3 |

**At the same work we are 10 to 30 % slower than JSBSim with Runge-Kutta 4, and 2.6 to 3 times as fast with Euler.** That misses the goal of `add-jsbsim-models`, to be faster on the same model, with the default method. Runge-Kutta 4 computes all forces four times in a step, and JSBSim once. In return [glides](jsbsim-aircraft.md#how-close-it-is-to-jsbsim) are closer to those of JSBSim than with Euler.

This compares one copy on one thread. JSBSim has no batches, and these were not measured here.

A small change to the step followed. Three more runs with it came when the processor made only half as many steps in both programs and was less steady: Runge-Kutta 4 had 0.8 to 1.1 times the speed of JSBSim at the same work, and Euler 2.6 to 3.5 times. So the table still holds, but not to the last digit.

**Models without an aircraft need about the same work as before this change.** The version before and this one ran 400,000 steps, and `/usr/bin/time -l` counted the instructions of the processor, which other programs hardly change. The results were equal to the last bit.

| Model | Instructions for a step, before | After | Change |
|---|---|---|---|
| free body, Euler | 2007 | 2028 | +1.1 % |
| free body, Runge-Kutta 4 | 7759 | 7755 | 0.0 % |
| quadrotor, Euler | 21200 | 21131 | -0.3 % |
| quadrotor, Runge-Kutta 4 | 43052 | 43113 | +0.1 % |

The time itself could not be compared that exactly: the same program differed from itself by up to 15 %.

## When threads gain

Waking up threads takes time, so a session uses them only when there is enough work between two rows of a recording, or in the whole run. This measures where that is:

```sh
cargo bench -p rustaerial-session --bench session
```

The same machine as above, on 30 December 2026 at change `add-command-line`, with [the example quadcopter](../examples/quadrotor.xml) (Runge-Kutta 4) and a free body (Euler). **It was not idle**: the load average was 12 to 14 on eight cores. A time is the median of 15 rounds of 10 ms, for one call that makes these steps with all copies. The gain is the time with one thread divided by the time with several, in two runs of the benchmark.

| Model | Copies | Steps per call | One thread us | Threads | Gain | Gain again |
|---|---|---|---|---|---|---|
| quadrotor | 16 | 1 | 21 | 2 | 0.52 | 0.47 |
| quadrotor | 64 | 1 | 83 | 8 | 0.66 | 0.84 |
| quadrotor | 256 | 1 | 339 | 8 | 1.27 | 1.59 |
| quadrotor | 1024 | 1 | 1327 | 8 | 2.15 | 2.64 |
| quadrotor | 16 | 20 | 366 | 2 | 1.26 | 1.29 |
| quadrotor | 64 | 5 | 371 | 8 | 1.36 | 1.49 |
| quadrotor | 64 | 20 | 1449 | 8 | 2.03 | 2.06 |
| quadrotor | 16 | 200 | 3613 | 2 | 1.82 | 1.83 |
| free body | 16 | 1 | 4 | 2 | 0.26 | 0.20 |
| free body | 64 | 1 | 15 | 8 | 0.30 | 0.28 |
| free body | 256 | 1 | 60 | 8 | 0.50 | 0.57 |
| free body | 1024 | 1 | 240 | 8 | 1.12 | 1.35 |
| free body | 16 | 20 | 41 | 2 | 0.62 | 0.57 |
| free body | 64 | 5 | 47 | 8 | 0.49 | 0.58 |
| free body | 64 | 20 | 168 | 8 | 0.44 | 1.12 |
| free body | 16 | 200 | 396 | 2 | 0.68 | 1.32 |

Below about 0.1 ms, one thread was always faster. From about 0.3 ms on, several were faster in all but one measurement. Between them it depends on what else runs. So the limit is 0.25 ms of estimated work. Up to eight copies are one block, which threads cannot share.

A session costs nothing that can be measured here: 2,000 steps of one quadcopter took 1135 and 1099 ns per step with the engine alone, and 1028 and 1039 ns in a session. The difference is noise.

## Contact

Measured on 30 December 2026 at change `add-contact`, on the machine of above. **It was busier than for the other parts**: the load average was 15 to 19 on eight cores. So compare the least times. These programs ran in turns, three times:

```sh
cargo bench -p rustaerial-sim --bench stepping -- quadrotor
cargo bench -p rustaerial-sim --bench stepping -- contact
python crates/rustaerial-sim/benches/contact_mujoco.py
```

The tables have the median of the three medians, the smallest and largest of them, and the least time of all, in ns for each step of a copy.

### Free flight above a floor

The quadcopter with rotors, once without any shape, and once with its box and a floor that it does not reach. The last column is the speed with the floor, in percent of that without, by the least times. All with 64 bit; with 32 bit and one thread it is 90 to 93 %.

| Integrator | Copies | Threads | Median, none | Median, floor | Least, none | Least, floor | Speed |
|---|---|---|---|---|---|---|---|
| Euler | 1 | 1 | 518 | 604 | 463 | 496 | 93 % |
| Euler | 64 | 1 | 552 | 547 | 489 | 528 | 93 % |
| Euler | 64 | 8 | 617 | 534 | 313 | 307 | 102 % |
| Euler | 1024 | 1 | 674 | 561 | 490 | 525 | 93 % |
| Euler | 1024 | 8 | 257 | 258 | 143 | 134 | 107 % |
| Euler | 16384 | 1 | 544 | 588 | 490 | 527 | 93 % |
| Euler | 16384 | 8 | 161 | 157 | 108 | 113 | 96 % |
| Runge-Kutta 4 | 1 | 1 | 1266 | 1341 | 1102 | 1223 | 90 % |
| Runge-Kutta 4 | 64 | 1 | 1157 | 1287 | 1133 | 1252 | 90 % |
| Runge-Kutta 4 | 64 | 8 | 1069 | 961 | 556 | 626 | 89 % |
| Runge-Kutta 4 | 1024 | 1 | 1352 | 1406 | 1135 | 1256 | 90 % |
| Runge-Kutta 4 | 1024 | 8 | 445 | 459 | 225 | 312 | 72 % |
| Runge-Kutta 4 | 16384 | 1 | 1444 | 1541 | 1136 | 1255 | 91 % |
| Runge-Kutta 4 | 16384 | 8 | 315 | 385 | 249 | 252 | 99 % |

**The target of 80 % is met**: with one thread, a vehicle in the air keeps 93 % of its speed with Euler and 90 % with Runge-Kutta 4. With 8 threads the other programs on the machine disturb too much for a verdict: the lines are between 72 and 107 %, and the 72 % are below the target.

### A landing and a pile of boxes

- **A landing:** the drone begins 0.1 m above the floor with thrust for three quarters of its weight, and small random speeds. It touches after 0.29 s, and a call ends after 0.5 s, or 250 steps with Euler. MuJoCo has plain forces instead of our rotors, motors and battery, and calculates less there.
- **A pile:** six boxes in rows of three, two and one settle on each other, for 100 steps. On average, 32 contacts act at one moment.
- MuJoCo has no 32 bit.

| Model | Copies | Bits | Threads | Median ns | Range | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| a landing | 1 | 64 | 1 | 2216 | 2203 to 2300 | 1878 | 0.5 |
| a landing | 64 | 64 | 1 | 2474 | 2043 to 2584 | 1977 | 0.4 |
| a landing | 64 | 64 | 8 | 909 | 717 to 953 | 518 | 1.1 |
| six boxes in a pile | 1 | 64 | 1 | 51585 | 50278 to 54474 | 46202 | 0.019 |
| six boxes in a pile | 64 | 64 | 1 | 51788 | 51480 to 56123 | 44151 | 0.019 |
| six boxes in a pile | 64 | 64 | 8 | 13045 | 11709 to 14487 | 9091 | 0.077 |
| a landing | 1 | 32 | 1 | 1888 | 1770 to 1908 | 1685 | 0.5 |
| a landing | 64 | 32 | 1 | 2079 | 1792 to 2293 | 1769 | 0.5 |
| a landing | 64 | 32 | 8 | 833 | 590 to 926 | 502 | 1.2 |
| six boxes in a pile | 1 | 32 | 1 | 51176 | 49667 to 54711 | 45556 | 0.020 |
| six boxes in a pile | 64 | 32 | 1 | 51727 | 50978 to 54544 | 43308 | 0.019 |
| six boxes in a pile | 64 | 32 | 8 | 12219 | 11493 to 13742 | 8837 | 0.082 |
| MuJoCo, a landing | 1 | 64 | 1 | 2609 | 2228 to 2754 | 2195 | 0.4 |
| MuJoCo, a landing | 64 | 64 | 1 | 2550 | 2156 to 2708 | 2127 | 0.4 |
| MuJoCo, a landing | 64 | 64 | 8 | 493 | 483 to 626 | 406 | 2.0 |
| MuJoCo, six boxes in a pile | 1 | 64 | 1 | 27287 | 23016 to 27840 | 22625 | 0.037 |
| MuJoCo, six boxes in a pile | 64 | 64 | 1 | 28113 | 23338 to 28254 | 22888 | 0.036 |
| MuJoCo, six boxes in a pile | 64 | 64 | 8 | 5156 | 5042 to 6713 | 4687 | 0.2 |

What this shows:

- With one thread, a landing takes 7 to 14 % less time than in MuJoCo.
- **The pile takes twice as long as in MuJoCo** (46.2 and 22.6 us, least times). Both need 2.6 iterations of the solver for each step and find the same contacts, so it is the work in each iteration. It is spread over many parts of our solver; making those faster is open.
- With 8 threads, **the landing is slower than in MuJoCo too** (518 and 406 ns). A block of eight copies is the smallest piece of work for a thread here, so 64 copies are only eight pieces. Probably the slow cores of this machine decide when the last one is done.
- A step in which a drone lies on the floor costs several times as much as one in the air. A task that ends with the first touch avoids this with `contact/mode=detect`.

The code for contact also changed the time of models that have no shapes at all: when it was new, the quadcopter took up to 11 % longer than before, although it runs none of that code. The compiler arranges the main loop differently. With the build setting `codegen-units = 1` the difference was gone. That setting is not used so far.

## Learning environments

How many steps of learning environments Python gets in a second. A step here is one action: five engine steps of 2 ms with Euler, then observations, rewards and ends, and a new episode where one is over. So the engine makes five times as many steps.

```sh
python crates/rustaerial-python/benches/environments.py
```

On 30 December 2026 at change `add-rl-environments`, with the machine and versions of above, Python 3.13.5, NumPy 2.6.0 and the released wheel, in 32 bit. Actions are random around those that hover, so episodes end by crashing, by flying away and by time. The time is that of `batch.step(actions)`, which copies the actions; the results are arrays on the memory of the simulator. There are 15 rounds, in which every line is measured in turn for 0.05 s. **The machine was not idle**: the load average was about 10 on eight cores. The numbers are thousand steps in a second.

The task `hover`, which has 18 observations and three rewards, with and without contact and sensors. *Noticed* is `contact = "detect"`, as the task comes. *Acts* is `solve`; few drones touch the ground, and their episode ends there. The sensors are the accelerometer and gyroscope of the model, with noise in every engine step.

| Contact | Sensors | 1 copy, 1 thread | 64, 1 | 1,024, 1 | 1,024, 8 | 4,096, 8 | 16,384, 8 |
|---|---|---|---|---|---|---|---|
| off | no | 255 | 316 | 317 | 1,131 | 1,409 | 1,511 |
| noticed | no | 250 | 310 | 311 | 1,112 | 1,358 | 1,543 |
| acts | no | 244 | 298 | 300 | 1,072 | 1,344 | 1,477 |
| off | yes | 156 | 177 | 177 | 707 | 843 | 855 |
| acts | yes | 151 | 171 | 171 | 675 | 806 | 839 |

These are medians. The middle half of the rounds is within 2 % of them with one thread, and within 4 % with eight.

The first five tasks as they come. Those with loads and with 32 drones were not measured:

| Task | 1,024 copies, 1 thread | Middle half | 4,096 copies, 8 threads | Middle half |
|---|---|---|---|---|
| `hover` | 299 | 290 to 308 | 1,164 | 1,116 to 1,209 |
| `landing` | 233 | 223 to 236 | 917 | 886 to 941 |
| `motor_failure` | 225 | 219 to 227 | 875 | 814 to 900 |
| `race` | 242 | 234 to 247 | 949 | 902 to 957 |
| `trajectory` | 239 | 235 to 254 | 970 | 959 to 988 |

**Three of them are slower since.** After these tables were made, the controller for turn rates was corrected, and the drone of the race got a shape for each rotor. We compared a build from before with the present one, in turn and three times, with 1,024 copies, one thread and random actions. The load average was about 25, so these are the fastest of 150 steps, not medians, and compare only within this table:

| Task | Before | Now | Change |
|---|---|---|---|
| `hover`, `motor_failure` | 339 to 346, 247 to 249 | 344 to 346, 251 to 252 | None |
| `trajectory` | 283 to 287 | 243 to 244 | 14 to 15 % fewer |
| `landing` | 264 to 266 | 224 to 233 | 12 to 15 % fewer |
| `race` | 275 to 277 | 197 to 198 | 28 to 29 % fewer |

The other tables of this section, also those of single parts and beside other simulators, have not been measured again.

**A busy machine changes this completely.** In two runs while other programs used all cores, 1,024 copies made 81 and 116 thousand steps with eight threads, less than half of what one thread makes on a calmer one. Every step waits for the last thread, which may not have a core. Use fewer threads than there are free cores.

### Where the time goes

The same program measures actions of 5 and of 25 engine steps with 256 copies and one thread. The difference is engine steps; the rest is what an action costs besides: reading and writing the state, observations, rewards, ends and new episodes. These are least times.

| Task | Engine step ns | Rest of an action ns | Part of the engine at 5 steps |
|---|---|---|---|
| `hover` | 522 | 578 | 82 % |
| `landing` | 702 | 593 | 86 % |
| `motor_failure` | 663 | 1087 | 75 % |
| `race` | 685 | 558 | 86 % |
| `trajectory` | 612 | 827 | 79 % |

The controller of an action level works in every engine step, and is counted there. Samples of the running program, taken with the tool `sample` of macOS, show for `hover` that about 36 % of all time goes into rotors, motors and battery, 16 % into actuators and joints, and roughly 10 % into the environment itself. In `trajectory` the controller for turn rates takes 12 %.

The profile led to three changes. The published tasks leave out sensors that no policy sees, and only notice contact. The gates of the race hang on the world and not on bodies of their own, so that the drone is a single free body again, for which the engine has a shorter way. On a busy machine, one thread then made 171 to 284 thousand steps of `hover`, and 96 to 175 of `race`.

### Beside other simulators

Two others install from PyPI and run on the CPU of this machine: MuJoCo 4.2.0 and [Crazyflow](https://github.com/learnsyslab/crazyflow) 0.4.0, a drone simulator for JAX.

```sh
pip install crazyflow==0.4.0 mujoco==4.2.0
python crates/rustaerial-python/benches/other_simulators.py
```

All fly one quadrotor in each copy with 500 steps of Euler's method and 100 actions in a second, with episodes of 5 s, without contact and sensors. Numbers are 32 bit, except in MuJoCo, which has only 64. Thousand actions in a second:

| Simulator | Action | Copies | Threads | Median | Middle half | Most |
|---|---|---|---|---|---|---|
| rustaerial | motors | 1 | 1 | 243 | 240 to 245 | 253 |
| rustaerial | attitude | 1 | 1 | 206 | 204 to 208 | 213 |
| MuJoCo | motors | 1 | 1 | 21 | 20 to 21 | 22 |
| Crazyflow, rotor physics | attitude | 1 | 1 | 1.8 | 1.8 to 1.8 | 2.1 |
| Crazyflow, fitted model | attitude | 1 | 1 | 1.9 | 1.9 to 2.0 | 2.2 |
| rustaerial | attitude | 1,024 | 1 | 244 | 237 to 246 | 252 |
| MuJoCo | motors | 1,024 | 1 | 138 | 136 to 139 | 143 |
| rustaerial | motors | 1,024 | 8 | 767 | 714 to 778 | 824 |
| rustaerial | attitude | 1,024 | 8 | 664 | 627 to 698 | 732 |
| MuJoCo | motors | 1,024 | 8 | 507 | 492 to 526 | 578 |
| Crazyflow, rotor physics | attitude | 1,024 | about 2 | 578 | 565 to 634 | 674 |
| Crazyflow, fitted model | attitude | 1,024 | about 2 | 485 | 472 to 531 | 606 |
| rustaerial | motors | 16,384 | 8 | 1,241 | 1,204 to 1,268 | 1,373 |
| rustaerial | attitude | 16,384 | 8 | 995 | 948 to 1,022 | 1,088 |
| MuJoCo | motors | 16,384 | 8 | 604 | 582 to 624 | 643 |
| Crazyflow, rotor physics | attitude | 16,384 | about 3 | 1,173 | 1,151 to 1,226 | 1,396 |
| Crazyflow, fitted model | attitude | 16,384 | about 3 | 1,177 | 1,146 to 1,209 | 1,396 |

**With many copies Crazyflow is faster on this machine**: by 18 % with 16,384, and with fewer threads. With 1,024 it takes 13 % longer than we do with eight threads, but uses about two. Its calculations for all copies are compiled into one program that works on several copies at once in each core; ours takes one after the other. With few copies it is the other way round, because each call of JAX has a fixed cost.

What is not the same:

- The machine was busier than for the tables above, with a load average between 26 and 41 that fell during the run. So compare only within this table. In two runs before, other programs took even more, and our numbers with eight threads fell further than the others: with 16,384 copies and attitude to 432 and 535, those of Crazyflow to between 570 and 612. We show the calmest of the three.
- Crazyflow flies its own drone in its own task, `ReachPosEnv`: a similar reward and observation, no penalty for turning, and the next episode begins one step later. Its rotor physics have a speed for each rotor as ours, but no battery and no motor current. JAX chooses its threads by itself; the table has the processor time that it used for each second.
- MuJoCo has no rotors, so the same drone flies on plain motors. Its own `rollout` makes the steps, and observations, rewards and new episodes are those of `hover`, written in NumPy. That part runs on one thread.

Not measured: gym-pybullet-drones, mujoco-drones-gym and Aerial Gym are not on PyPI. PyFlyt needs PyBullet, which has no wheel for this Mac and Python 3.13. Aerial Gym also needs a graphics card of NVIDIA, which this machine does not have.

### Trainings

What it cost to train [the published policies](learning.md#the-published-policies) on 30 December 2026, with the machine and versions of above, PyTorch 2.16.0 and Stable-Baselines3 2.9.2. Each training used one thread, and up to seven ran at the same time. **The machine was busy** with these and with other programs, so the times say little: alone and with three threads, `hover` took 131 s. The load is the average of one minute, on eight cores. The tests on the way are 200 episodes each, 20 times in a training.

| Task | Seed | Million steps | Minutes | Load at the start and end | First above its goal in the tests, million steps |
|---|---|---|---|---|---|
| `hover` | 1 | 8 | 8 | 39, 109 | 4.5 |
| `hover` | 2 | 8 | 8 | 39, 109 | 4.8 |
| `hover` | 3 | 8 | 7 | 114, 40 | 4.1 |
| `trajectory` | 1 | 12 | 20 | 49, 73 | 5.5 |
| `trajectory` | 2 | 12 | 20 | 48, 74 | 5.5 |
| `trajectory` | 3 | 12 | 20 | 48, 73 | 10.4 |
| `race` | 1 | 45 | 33 | 31, 21 | 41.1 |
| `race` | 2 | 45 | 33 | 31, 20 | 36.8 |
| `race` | 3 | 45 | 33 | 31, 20 | 25.2 |
| `landing` | 1 | 30 | 25 | 20, 28 | 18.2 |
| `landing` | 2 | 30 | 26 | 20, 26 | 22.6 |
| `landing` | 3 | 30 | 26 | 20, 25 | 18.2, but 89.8 % at the end |
| `motor_failure` | 1 | 30 | 44 | 32, 40 | 18.2 |
| `motor_failure` | 2 | 30 | 44 | 31, 39 | 25.6 |
| `motor_failure` | 3 | 30 | 44 | 32, 40 | 19.7 |

One thread was about as fast as three on this busy machine, since the networks are small. `hover` was trained twice with each seed, once with three threads and once with one, and gave the same policy to the last bit.

The attempts before these settings, all on the same day. Those without a result at the end were stopped, because others did better:

| Task | What was tried | Million steps, minutes, load | Result |
|---|---|---|---|
| `race` | Leaving the box is free: PPO as for `hover`; larger batches; a penalty for speed; less thrust and slower turns | 5 to 10, 4 to 7, 25 to 58 | No round. In the one that we took apart, nearly all flew away after the first gate |
| `race` | Leaving costs 10, `gamma = 0.99`: two settings | 6 to 11, 4 to 8, 52 to 84 | No round, but longer and longer flights |
| `race` | A crash and leaving cost 3 or 5, `gamma` 0.99 or 0.995: four settings | 2 to 5, 4 to 6, 59 to 84 | They crash after about a second |
| `race` | `gamma = 0.997`, costs of 5, no limit for the noise | 24, 27, 84 to 57 | 85.3 % |
| `race` | The same with less noise at the beginning; costs of 10 | 12, 12, 76 to 48; 1, 2, 84 to 69 | No round; stopped too early to tell |
| `race` | Limits for the noise that are low early, three seeds | 12 to 17, 9 to 12, 133 to 25 | No round |
| `race` | Limits for the noise that are low late | 30, 18, 25 to 22 | Seed 1: 81.9 %. Seeds 2 and 3 crash after one or two gates, also with costs of 10 |
| `race` | Training with episodes of 5 s | 30, 17, 26 to 29 | Seed 1: 98.7 %. Seeds 2 and 3 stopped as before |
| `race` | Seeds 2 and 3, first without contact | 5, 3, 30 | No better |
| `race` | Seeds 2 and 3, first in air of 20 to 100 times the drag | 21, 12, 31 to 37 | Good rounds in thick air, none in the real one |
| `landing` | PPO as for `hover`, `gamma = 0.99` | 10, 11, 29 to 34 | 64.0 %, still rising |
| `landing` | More noise | 10, 12, 52 to 65 | 26 % |
| `landing` | Little noise from the beginning, `gamma = 0.995` | 16, 25, 65 to 68; 9, 8, 68 to 25 | Seed 1: 92.9 %. Seed 2 hovers for ever |
| `landing` | A limit for the noise, without the narrow `closeness` | 16, 14, 25 to 35; 14, 11, 35 to 39 | Seed 2: 74.3 %. Seed 1 had 90 % when it was stopped |
| `motor_failure` | Total failures only: PPO as for `hover`; six more settings | 16, 18, 38 to 43; 2 to 8, 6 to 18, 37 to 142 | 11.0 %, which are the episodes without a failure; none better |
| `motor_failure` | The same with a wide `closeness` | 11, 11, 65 to 30 | 12 % |
| `motor_failure` | Rotors that lose a random part, to the end | 16, 16, 35 to 26 | 17 % with total failures. In a test with random parts like in its training, another reached 99 % |
| `landing` | A limit for the noise, with both terms of `closeness` | 16, 13 to 17, 39 to 22 | 96.0, 88.4 and 86.1 % |
| `landing` | The same, longer | 30, 21 to 22, 25 to 13 | 94.4, 96.4 and 94.4 % |

These flew with an earlier controller for turn rates, and in the race with a drone whose rotors had no shapes. After both were corrected we trained `trajectory`, `race` and `landing` again:

| Task | What was tried | Million steps, minutes, load | Seeds 1, 2 and 3 |
|---|---|---|---|
| all three | A controller for the heading that answered to every change of thrust; dropped | 12 to 30, 14 to 41, 13 to 77 | `trajectory` 99.2, 79.4 and 75.1 %; `race` 78.4, 68.9 and 86.7 %; `landing` 0, 92.6 and 80.5 % |
| `race` | The settings from before | 30, 23, 16 to 56 | 86.3, 94.4 and 87.6 % |
| `landing` | The settings from before | 30, 38 to 40, 16 to 135 | 78.9, 90.8 and 72.2 % |
| `landing` | A reward for touching the ground | 30, 31, 31 to 33 | 82.2 %, not trained, 92.6 % |
| `landing` | Also a higher price for turning | 30, 30 to 33, 31 to 37 | 79.0 %, not trained, 95.8 % |
| `landing` | **Also a price for changing commands: published** | 30, 25 to 26, 20 to 28 | 97.2, 96.4 and 89.8 % |
| `landing` | The published one without the reward for touching | 30, 24 to 25, 20 to 34 | 87.5, 95.0 and 77.4 % |
| `landing` | The published one, longer | 45, 27 to 28, 23 to 10 | 95.8, 88.2 and 98.2 % |
| `landing` | The same with larger batches | 45, 48 to 50, 12 to 74 | 92.5, 94.3 and 75.2 % |
| `landing` | The same with a still higher price for turning | 38 to 41 of 45 | Stopped at 64, 94 and 20 % |
| `landing` | Larger batches, and first from every height | 18 to 20 of 45 | Stopped at 71, 14 and 47 % |
| `landing` | The settings from before, with a heading rate of 0.15 instead of 2 rad/s | 30, 29 to 30, 54 to 25 | 84.6, 94.1 and 93.3 % |
| `landing` | The same, longer | 20 of 45 | Stopped at 60, 19 and 94 % |
| `landing` | The published one with a heading rate of 0.15 instead of 2 rad/s | 17 of 30 | Stopped at 40, 8 and 64 % |

**`landing` depends strongly on the seed, and one of its three published seeds misses the goal of 90 %.** With the present controller we tried twelve variants. Eight were trained to the end, two of them with only two seeds: single seeds reached 72.2 to 98.2 %, and in none of the eight did all seeds that we trained reach 90 %. The table has all of them; numbers of stopped ones are from tests of 200 episodes on the way. We chose by looking at the same 1,000 episodes that the table of results shows, and then stopped the search: going on until three seeds pass would only have found luck. How to train landing reliably is an open point.

`trajectory` worked with the first settings. Those of `hover` are from an earlier step of this change. A few more trainings, not listed, were stopped only because we changed the form of the settings file, or to free a core. We chose settings by their success in the published episodes, so for those the numbers may be too kind; [the policies also flew 1,000 fresh ones](learning.md#the-published-policies).

#### A load, a box and a formation

Trained on 1 January 2027 for change `add-aerial-manipulation`, on the same machine and with the same versions. It was busier still, with load averages of 59 to 139, so the times say little. `formation` has 32 drones in each of 32 environments, and its tests on the way are 100 episodes.

| Task | Seed | Million steps | Minutes | Load at the start and end | First above its goal in the tests, million steps |
|---|---|---|---|---|---|
| `slung_load` | 1 | 4 | 12 | 59, 84 | 3.3 |
| `formation` | 1 | 2 | 7 | 139, 88 | 0.9 |
| `formation` | 2 | 2 | 5 | 105, 73 | 0.9 |
| `formation` | 3 | 2 | 6 | 87, 65 | 0.9 |
| `grasp` | 1 | 2 | 21 | 89, 100 | Never |

The attempts before:

| Task | What was tried | Million steps | Result |
|---|---|---|---|
| `slung_load` | The published settings | 4 | Worked the first time |
| `formation` | 50 actions in a second, flight of up to 3 m/s, a narrow `closeness`: several settings, with and without a lesson in which touching does not end the episode | 0.4 to 3.4 | 0 % |
| `formation` | Ten actions in a second, slower flight, a wide `closeness` and less noise, with such a lesson | 1.5 | 100 % in the tests, but no better than without the lesson |
| `grasp` | 50 actions in a second | 3.8 | 0 %. It hovers over the box |
| `grasp` | The same with less noise; a wider reward for the box | 1.2; 0.8 | 0 % |
| `grasp` | Ten actions in a second | 0.6 | 0 %. It hovers a centimetre above the box |
| `grasp` | Also a reward for touching | 0.8 | 0 %. It touches something and lifts nothing |
| `grasp` | **Also three times the reward for the place of the box: published** | 2 | 0 %. It stands on the ground beside the box |

**`grasp` has not been learned.** We had set ourselves about 40 minutes for all trainings of this change, and took an hour with the failed ones, so we stopped there. Only `grasp` used two threads, and up to four ran at the same time. The task itself can be done: [a policy of a few lines](../crates/rustaerial-env/tests/env/manipulation.rs) brings the box to within 9 cm of its place in every episode of a test with eight, and [a controller](../crates/rustaerial-env/examples/pick_and_place/carrier.rs) puts one down within a millimetre.

## Drawing

Measured at change `add-viewer` on 31 December 2026, on the machine and system of above, with Metal:

```sh
cargo bench -p rustaerial-render --bench drawing
```

**The machine was not idle**: the load average fell from 31 to 19 on eight cores, and other programs may have used the graphics card. These are the later of two runs with the same code. The medians of the earlier one were between 37 % lower and 64 % higher, the least times between 29 % lower and 17 % higher. Each number is from 40 rounds, in which all lines take turns.

A time is that of a whole call: placing things, drawing, and copying the picture back into memory. Showing it in a window comes on top; [the design of the app](../openspec/changes/add-viewer/design.md#copying-pictures-into-gpui) has that.

### One large picture

Terrain with 20,000 triangles, a floor with a texture, 200 obstacles and a drone, with two lights, one shadow and four samples per pixel:

| Picture | What | Least ms | Median ms | Greatest ms | Pictures/s |
|---|---|---|---|---|---|
| 640 x 480 | colours | 2.31 | 2.74 | 4.35 | 364 |
| 640 x 480 | distances | 0.90 | 1.09 | 6.47 | 917 |
| 1280 x 720 | colours | 2.97 | 3.49 | 6.54 | 286 |
| 1280 x 720 | distances | 1.05 | 1.22 | 1.77 | 820 |
| 1920 x 1080 | colours | 4.44 | 5.25 | 8.64 | 190 |
| 1920 x 1080 | distances | 1.31 | 1.61 | 2.16 | 622 |
| 3840 x 2160 | colours | 10.86 | 13.12 | 20.69 | 76 |
| 3840 x 2160 | distances | 2.82 | 3.21 | 4.69 | 312 |

The target is 60 pictures per second at 1920 by 1080 on a graphics card that is part of the processor. This one is, and here the slowest picture took half of the 16.7 ms. In a run on a still busier machine, one of 40 took 20.5 ms. On cards by Intel and AMD nothing is measured.

### Many small cameras

One camera in each copy of a room with 20 obstacles and a drone, by `Renderer::draw_copies`. "Numbers" are those of bodies and shapes.

| Copies | Picture | What | Least ms | Median ms | Greatest ms | Pictures/s |
|---|---|---|---|---|---|---|
| 64 | 64 x 64 | colours | 5.26 | 10.26 | 17.50 | 6236 |
| 64 | 64 x 64 | distances | 2.22 | 3.88 | 7.74 | 16489 |
| 64 | 64 x 64 | numbers | 2.44 | 4.44 | 8.07 | 14422 |
| 64 | 64 x 64 | all | 7.43 | 13.74 | 52.05 | 4657 |
| 1024 | 64 x 64 | colours | 83.44 | 142.93 | 187.19 | 7164 |
| 1024 | 64 x 64 | distances | 31.09 | 49.58 | 84.98 | 20651 |
| 1024 | 64 x 64 | numbers | 36.91 | 57.23 | 101.02 | 17892 |
| 1024 | 64 x 64 | all | 124.78 | 199.86 | 299.36 | 5124 |
| 1024 | 128 x 128 | colours | 101.36 | 154.84 | 255.38 | 6613 |
| 1024 | 128 x 128 | distances | 37.13 | 58.76 | 83.82 | 17427 |
| 1024 | 128 x 128 | numbers | 60.86 | 90.65 | 148.95 | 11296 |
| 1024 | 128 x 128 | all | 180.29 | 303.36 | 392.64 | 3376 |

Four times as many pixels cost little, so most of the time goes into each copy, not each pixel. Colours cost most because every camera needs a shadow of its own. This is far behind the physics, which makes millions of steps per second: training with cameras will wait for the pictures. We did not compare it with other simulators.

## Your own machine

`rustaerial bench` measures any model in the way described at the top, and prints what these tables need: the machine, its load, the versions, the optimisation of the program, the integrator and the step. Whether a laptop is on mains power it cannot see. With `--json` it is data. All copies begin equal. A program that was built without full optimisation gives a warning.

```sh
rustaerial bench examples/quadrotor.xml --set "actuator/*/control=2.943" --settle-rotors
```

This is the second of two runs, at change `add-command-line` on the machine of above. **It was not idle**: the load average was 10.8 on eight cores. The file asks for Runge-Kutta 4.

| Copies | Bits | Threads | Steps per call | Median ns | Middle half | Least | Million steps/s |
|---|---|---|---|---|---|---|---|
| 1 | 64 | 1 | 1000 | 1011 | 997 to 1080 | 988 | 1.0 |
| 64 | 64 | 1 | 10 | 1056 | 1013 to 1403 | 1003 | 0.9 |
| 64 | 64 | 8 | 10 | 648 | 528 to 732 | 481 | 1.5 |
| 1024 | 64 | 1 | 10 | 1288 | 1022 to 1595 | 999 | 0.8 |
| 1024 | 64 | 8 | 10 | 269 | 245 to 283 | 226 | 3.7 |
| 16384 | 64 | 1 | 10 | 1185 | 1103 to 1335 | 1050 | 0.8 |
| 16384 | 64 | 8 | 10 | 217 | 211 to 224 | 203 | 4.6 |

The least times are between 8 % below and 1 % above those of [the table for this drone](#quadcopter-with-rotors). There, `cargo bench` measured copies that begin differently.
