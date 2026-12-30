"""How long MuJoCo and JSBSim need for a quadcopter, on the same machine as stepping.rs.

    python -m pip install -r conformance/references/requirements.txt
    python crates/rustaerial-sim/benches/quadrotor_references.py

MuJoCo flies examples/quadrotor.xml, where plain forces take the place of our rotors.
JSBSim flies the F450 that comes with its package, and prints complaints about the
files of that model. docs/benchmarks.md explains what is not the same.
"""

import multiprocessing
import os
import statistics
import time
from pathlib import Path

EXAMPLE = Path(__file__).resolve().parents[3] / "examples" / "quadrotor.xml"
HOVER = 1.2 * 9.81 / 4.0  # N for each motor
JSBSIM_STEPS = 1000
PROCESS_SECONDS = 1.0
PROCESS_ROUNDS = 9


def start_f450():
    """JSBSim's F450 in the air with turning rotors."""
    # Read when it starts, and leaves out most of its messages.
    os.environ["JSBSIM_DEBUG"] = "0"
    import jsbsim

    fdm = jsbsim.FGFDMExec(None)
    fdm.set_debug_level(0)
    if not fdm.load_model("F450"):
        raise SystemExit("JSBSim could not load the F450")
    fdm["ic/h-agl-ft"] = 1000.0
    if not fdm.run_ic():
        raise SystemExit("JSBSim rejected the initial conditions")
    fdm["propulsion/set-running"] = -1
    for motor in range(4):
        fdm[f"fcs/throttle-cmd-norm[{motor}]"] = 0.5
    return fdm


def f450_step(fdm):
    def step():
        for _ in range(JSBSIM_STEPS):
            fdm.run()

    return step


def f450_process(begin):
    """Steps per second of one process that starts at a given time."""
    step, count = f450_step(start_f450()), 0
    step()
    if time.time() > begin:
        raise SystemExit("a process started too late")
    time.sleep(begin - time.time())
    start = time.perf_counter()
    while time.perf_counter() - start < PROCESS_SECONDS:
        step()
        count += JSBSIM_STEPS
    return count / (time.perf_counter() - start)


def main():
    import jsbsim
    import mujoco

    from free_body_mujoco import alone, batch, compare, prepare, sizes

    settings = []
    for name, integrator, off in [
        ("MuJoCo, Euler, all parts", "EULER", False),
        ("MuJoCo, Euler, unused parts off", "EULER", True),
        ("MuJoCo, Runge-Kutta 4, all parts", "RK4", False),
        ("MuJoCo, Runge-Kutta 4, unused parts off", "RK4", True),
    ]:
        model = mujoco.MjModel.from_xml_path(str(EXAMPLE))
        model.opt.integrator = getattr(mujoco.mjtIntegrator, f"mjINT_{integrator}")
        if off:
            # What our model of the benchmark does not have either.
            for part in ("CONSTRAINT", "CONTACT", "SPRING", "DAMPER", "SENSOR"):
                model.opt.disableflags |= int(getattr(mujoco.mjtDisableBit, f"mjDSBL_{part}"))
        for copies, threads in sizes():
            # Without random speeds, a single copy stays above its floor.
            work = (
                alone(model, HOVER, 0.0)
                if copies == 1
                else batch(model, copies, threads, HOVER, 0.05)
            )
            settings.append(prepare(f"| {name} | {copies} | 64 | {threads} |", *work))
    fdm = start_f450()
    settings.append(prepare("| JSBSim, F450 | 1 | 64 | 1 |", JSBSIM_STEPS, f450_step(fdm)))
    print(f"MuJoCo {mujoco.__version__}, JSBSim {jsbsim.__version__}")
    compare(settings)
    rotors = [fdm[f"propulsion/engine[{motor}]/propeller-rpm"] for motor in range(4)]
    print(f"The F450 used steps of {fdm.get_delta_t():.3g} s; at the end its rotors made", end=" ")
    print(", ".join(f"{speed:.0f}" for speed in rotors), "turns per minute.")

    # JSBSim has no batches. This is as many programs at the same time as there are cores.
    cores = os.cpu_count()
    with multiprocessing.get_context("spawn").Pool(cores) as pool:
        rates = [
            sum(pool.map(f450_process, [time.time() + 3.0] * cores, chunksize=1))
            for _ in range(PROCESS_ROUNDS)
        ]
    low, median, high = statistics.quantiles(rates, n=4, method="inclusive")
    print(
        f"JSBSim, F450 in {cores} processes: {median / 1e6:.2f} million steps/s in all,"
        f" middle half {low / 1e6:.2f} to {high / 1e6:.2f}, most {max(rates) / 1e6:.2f}"
    )


if __name__ == "__main__":
    main()
