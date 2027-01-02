# Design

## Context

JSBSim trims one axis at a time or by simplex search. A VTOL has more controls than equations, so many steady states exist and one has to be chosen.

## Goals / Non-Goals

**Goals:**

- A clear answer when no steady state exists.

**Non-Goals:**

- Control design methods; other packages do this well.

## Decisions

- **Trim is a bounded least-squares problem,** with a preference such as least power when there are more controls than equations.
- **JSBSim's modes are ready settings** of the same solver.
- **Linear models by central differences in 64 bit,** with step sizes tested for each state. Exact derivatives need a differentiable engine, which is in the backlog.
- **A sweep shares its trims between threads,** each with a copy of its own. Two trims never share steps of a batch, because each goes its own way to the solution.
- **The solver is our own:** Levenberg-Marquardt with limits for the equations, then steps along the solutions for the preference. Both are for small full matrices, need no further package, and allocate nothing while they run. It begins from eight more points if the first one fails, always the same ones, so a trim can be repeated.
  - A search that ends at a corner of the equations, such as the largest lift of a table, holds that unknown and lets the others settle. Otherwise one unknown stops all.
  - Without a solution, each unknown is tried at other places between its limits too. A shut throttle has no slope, so nothing else would open it.
  - A preference slides from several solutions, found with each unknown at nine places, and the best wins. Between the tilts of a turn with little power are some that need several times as much. It is the best that was found, not a proof: 20 turns of the tilt-rotor were compared with a scan over 161 tilts, and none was better.
- **A vehicle tied to a body that moves in another way is *tied*,** not steady: a rope at its end or an equality to a load that falls. The trim looks at the vehicle alone, and knows no state of what it carries. A tie to something fixed counts like a contact.
- **A trim on the ground looks for it in short steps,** at most half as long as the thinnest shape of the vehicle is thick, so that it cannot pass through a table.
- **A flight is described by its path:** speed, climb angle, track, angle of attack, sideslip, bank about the path, turn rate and pull-up. Each number is given, kept or free. This has no singular attitude, so a tail-sitter in a hover is a flight with an angle of attack of 90°.
- **Steady means that nothing changes in the axes of the body.** The accelerations of the centre of mass and those of the turning are compared with what the turn needs, so turns and pull-ups are trims like any other.
- **Accelerations come from `forward` of the simulation,** not from a second model of the forces.
- **What has a memory is put at its end before each evaluation.** So the solver sees a function of the unknowns alone, and not of what it tried before.
  - Rotors turn at the speed that they reach in the end, with the battery voltage of that current: `settle_rotors`, which existed. Engines of aircraft get the speed at which their torque is that of the air.
  - Actuators with a lag have reached their input. Other activations, such as integrals, are unknowns with their rate as an equation.
  - Control systems of aircraft forget everything and run until nothing changes. One run stands for 10⁶ s, so rate limits and kinematics arrive, and delays are filled with what went in last. After such a time, the rule of Tustin in all filters turns what is left of the past around, so the mean of two runs is at the end, also for slow and swinging filters. With time steps of usual length, a filter of 50 s would need thousands of runs.
  - Integrals of control systems would run away in that time. They stand still, and are unknowns with their rate as an equation, like those of actuators. So an aircraft can be trimmed with its autopilot on. Those that stand still at the start and next to it belong to an autopilot that is off; they keep their value. The format marks them while it compiles.
  - What still changes, such as a counter or a sensor that drifts, makes the answer *restless* with a list, and not steady.
  - Noise of sensors in control systems is that of the step of the state. A trim with such a sensor switched on holds for this step only.
- **Controllers for rotors are switched off** in the trim and in the state that it gives, because the trim gives the controls.
- **Joints rest or are held.** For a held one, such as a tilt without a drive in the model, the force that holds it is an unknown and is part of the state, so that a simulation can begin there. Ball joints are refused.
- **A vehicle that touches something is not in steady flight,** also if all accelerations vanish. Only trims on the ground may.
- **JSBSim's own trim is no reference for exact values,** since it stops at 0.001 ft/s², and it trims no gliders. The script solves for JSBSim's accelerations instead, and compares the modes beside it. `docs/notes/jsbsim-trim.md` has what it leaves.
- **A mode is a function that writes a trim.** It reads what stays from the state at the start, as JSBSim does from its initial conditions. The result can still be changed before it is solved. The pull-up asks for no vertical acceleration, where JSBSim asks for a load factor of the lift, because only that is steady.
- **Without a limit in the way, the answer names a peak.** In a stall no limit holds the angle of attack, and yet no other helps. So the trim looks a little to both sides of each number, and names the one for which what is missing gets worse on both.
- **The best of many solutions can be at a corner,** such as the largest lift in a table. Slopes do not show that. When steps along them gain nothing more, the solver tries points on both sides of each free direction, down to 1.5e-6 of a scale, and says that it is the best only if none is better.
- **Linear models have minimal states.** A free body has twelve: its place and a small turn along horizontal axes that turn with its heading, and its velocities in its own axes. So there is no attitude at which they fail, and a steady turn has a model that stays. Roll and pitch angles are outputs, if wanted.
- **The step is found for each column.** Ten sizes are tried, each a quarter of the one before, and the one whose slopes changed least is taken. Each column says its step, an estimate of its error, and how much its two sides differ, which shows corners of tables and limits.
- **Lags are states, and the rest is at its end.** In continuous time these are rotors, engines, activations and integrals of control systems. Filters of control systems have no rates, because they run in steps, so there they are at their end.
- **Discrete models are of two kinds.** `over_steps` takes differences of the real step of the simulation, and `add_memory` finds by itself which numbers a control system remembers. `sampled` is the exact step of a continuous model whose inputs stand still.
- **A motor with a speed controller has a lag of half a timestep** in a linear model. The simulation gets it to its speed in one step, and the body takes its angular momentum the other way. Left out, the yaw of the example quadrotor after 0.01 s was 23 times too small. Half a step is the mean delay of the even way over a step, so the model agrees with the simulation within 1e-3, after 5 steps as after 200. The price is a fast mode for each rotor, with a growth of -1000 / s at 2 ms.
- **The power of a rotor without a motor is that of the air.** What speeds it up is no part of it, or a faster rotor would seem to need less.
- **Rotors speed up as at this moment** in a linear model. `forward` takes the mean over a timestep, which is another slope for a fast rotor: `forward_at_moment`.
- **Eigenvalues by our own routine** with balancing and the double steps of Francis, about 300 lines, rather than a package for linear algebra. NumPy finds the same to 1e-12. Over small steps, all eigenvalues are nearly one. There a double step begins below a number that is nearly zero, and takes differences instead of products, or it finds none.
- **At most 600 states.** Nothing interrupts the routine for eigenvalues, and with 600 it takes 3 s. A call of an assistant has to end in time.
- **Files are `.npz` and `.mat` of level 4.** Both are simple enough to write without a package, and keep names and units beside the matrices. NumPy and SciPy read them.
- **JSBSim's own linearisation is a second reference,** since it starts all engines and is 0.5 percent off for a known reason. The first is a linear model from its accelerations.
- **A sweep goes on from the neighbours that are nearer to the first point,** level after level, and tries points without a steady state again from each other neighbour that has one. Each level only looks at those before, so the map does not depend on the number of threads. Each point says by which limit it is not possible.
- **The corridor of the quadplane is compared with its balance of forces,** in which everything follows from the elevator. All 525 points agree, and there the limit that a point names is really in the way.

- **Requests are by names.** `rustaerial_analysis::request` turns plain data, such as `speed = 9` and `tilt_servo` between two limits, into a trim, a sweep or a linear model. The session, the learning tasks and so all interfaces use this one place. A name is resolved to its number before it is compared, so an axis replaces a number under any of its names, and two names for one number are an error. What pushes at the vehicle is free without asking; a servo that only moves a joint stays, unless it is named.
- **A start is a file with named changes,** the same that `--set` takes, and only those numbers that differ from the model. So a person can read it, it holds for all copies, and it needs no second way into the simulation. What control systems remember has the two values `step_memory` and `control_memory`, which exist for this alone. The file names its model and keyframe, and another model refuses it.
- **No steady flight is an answer, not a mistake.** The nearest state is shown, no start is written, and the exit code is 1, so a script notices.
- **With a preference, a point of a sweep also begins at the given start,** not only at its neighbours. Otherwise a whole branch with more power could be followed.
- **Ball joints are free in linear models,** with a small turn about three axes, though a trim refuses them.
- **The tool `sweep` has at most 20,000 points,** and the three tools tell no progress, since nobody knows how long a search takes. They end when cancelled, or after the time of a call.
- **Python works on another thread,** so that Ctrl-C ends a search.
- **The apps take a start beside the model,** as they take a recording. They have no window for trims yet.
- **Learning tasks find their flights once,** in 64 bit, when the environments are made. The term `start_trim` keeps only the numbers that differ between the flights and the start, in flat tables, and an episode copies one row. With several vehicles, each keeps only what does not belong to another. It refuses a task if one point of its grid is not steady, because a hole in the grid would change the distribution without a word. It does not search again for the mass or wind of an episode, which would cost milliseconds in each reset.
- **The first action fits the start.** A policy that sees its last action would otherwise see zero, and terms for the change of an action would punish the first step. Each action term answers which action stands for the state; `motor` and `properties` exactly, the controllers as near as they can.

## Risks / Trade-offs

- [A trim that is steady need not be stable] → the modes are shown with a linear model, and the guide says so.
- [Tables have corners, which disturb solvers] → restarts from several points, and the remaining error is reported.
