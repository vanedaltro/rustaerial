# Benchmarks

How long a step takes on one machine. The numbers say nothing about other machines, and they change with the code.

The first parts are from before there were rotors. [A later one](#quadcopter-with-rotors) is about a quadcopter, beside MuJoCo, JSBSim and our targets, [the next](#when-threads-gain) is about threads, and [another](#contact) about contact. [The last](#your-own-machine) tells how to measure your own model and machine.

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

JSBSim 1.3.3 as published on PyPI flies the F450 that comes with it, at its own step of 8.3 ms, with turning rotors. Python calls `run()` for each step, which is part of the time. Its model is not ours: it also has a flight controller, sensors with noise, landing gear, a round planet and an atmosphere, but no battery. We cannot load it before `add-jsbsim-models`.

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
| The JSBSim F450 model, one core: 5 times JSBSim | Not measurable yet. Our own quadcopter takes 441 ns with Euler and 1059 ns with Runge-Kutta 4, against 4819 ns of the F450 (least times): 10.9 and 4.6 times as fast, but without controller, sensors and gear |
| A quadcopter with rotors and sensors but no contact, all cores: 5 million environment steps per second | 9.0 million steps of 2 ms with Euler, 3.9 million with Runge-Kutta 4 (medians, 16,384 copies, 64 bit), both without sensors. **Missed with noisy sensors**: on a slower day they allowed 2.8 million steps with Euler in 64 bit and 3.1 million in 32 bit, exact ones 5.0 and 5.4 million, and none 6.8 and 7.4 million. An environment step of several physics steps divides this |
| A quadcopter costs little more than a free body (the first goal of `add-rotor-propulsion`) | **Missed**, and replaced by the target above. With Euler it takes 3.7 times as long: 441 ns against 120 ns. The four rotors, their motors, the battery and the drag area cost about 320 ns |

What else this shows:

- With one thread and one copy, MuJoCo with unused parts off takes 2.7 times as long as we do with Euler, and 4.3 times with Runge-Kutta 4 (least times). With 8 threads and 16,384 copies it is 2.5 and 3.9 times (medians).
- 32 bit is 5 to 8 % faster here, unlike for the free body: least times, one thread.
- 8 threads make 16,384 copies 4.4 times as fast as one, beside the other programs.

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
