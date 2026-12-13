"""Headless, self-terminating driver for CODE/SKOOTR Simulation/simulate.py.

simulate.py opens a PyBullet GUI and steps forever. This driver runs the
unmodified script with runpy, but:
  * pybullet.connect(GUI) is redirected to DIRECT (no display needed);
  * pybullet.stepSimulation is wrapped to record the base pose and stop the
    script after SKOOTR_STEPS steps (default 6000 = 25 s at 240 Hz);
  * setJointMotorControl2 is wrapped to record the commanded leg angles.
It prints a summary (gait cycles, base displacement, tilt) and, as a
cross-check, evaluates the script's own IK() for the inputs used in
CODE/Matlab/SKOOTR_leg_visualizer.m and writes them to SKOOTR_OUT.
"""
import json
import math
import os
import runpy
import sys
import tempfile

import pybullet

SIM_DIR = os.environ.get("SKOOTR_SIM_DIR", "/opt/skootr/CODE/SKOOTR Simulation")
STEPS = int(os.environ.get("SKOOTR_STEPS", "6000"))
IK_INPUT = os.environ.get("SKOOTR_IK_INPUT", "200 -130 40 20")
OUT_DIR = os.environ.get("SKOOTR_OUT") or tempfile.mkdtemp(prefix="skootr_")


class StopSimulation(Exception):
    """Raised from the stepSimulation wrapper to end the script's while loop."""


state = {"steps": 0, "poses": [], "targets": {}, "ns": None}
_connect = pybullet.connect
_step = pybullet.stepSimulation
_motor = pybullet.setJointMotorControl2


def connect(method, *args, **kwargs):
    if method == pybullet.GUI:
        method = pybullet.DIRECT
    return _connect(method, *args, **kwargs)


def step_simulation(*args, **kwargs):
    if state["ns"] is None:
        state["ns"] = sys._getframe(1).f_globals  # simulate.py module namespace
    if state["steps"] >= STEPS:
        raise StopSimulation()
    _step(*args, **kwargs)
    state["steps"] += 1
    pos, orn = pybullet.getBasePositionAndOrientation(state["ns"]["robot"])
    state["poses"].append((pos, pybullet.getEulerFromQuaternion(orn)))
    return None


def set_joint_motor_control2(body, joint, mode, *args, **kwargs):
    target = kwargs.get("targetPosition")
    if target is not None:
        lo, hi = state["targets"].get(joint, (target, target))
        state["targets"][joint] = (min(lo, target), max(hi, target))
    return _motor(body, joint, mode, *args, **kwargs)


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    pybullet.connect = connect
    pybullet.stepSimulation = step_simulation
    pybullet.setJointMotorControl2 = set_joint_motor_control2
    os.chdir(SIM_DIR)  # simulate.py loads "skootr.urdf" relative to the cwd
    try:
        runpy.run_path(os.path.join(SIM_DIR, "simulate.py"), run_name="__main__")
    except StopSimulation:
        pass
    ns = state["ns"]
    poses = state["poses"]
    ok = state["steps"] == STEPS and len(poses) == STEPS
    x0, y0, z0 = poses[0][0]
    x1, y1, z1 = poses[-1][0]
    disp = math.hypot(x1 - x0, y1 - y0)
    path = sum(math.hypot(b[0][0] - a[0][0], b[0][1] - a[0][1]) for a, b in zip(poses, poses[1:]))
    max_tilt = max(max(abs(p[1][0]), abs(p[1][1])) for p in poses)
    finite = all(math.isfinite(v) for p in poses for v in p[0] + p[1])
    print(f"[sim] joints={pybullet.getNumJoints(ns['robot'])} steps={state['steps']} dt=1/240 s "
          f"(simulated {state['steps'] / 240.0:.1f} s)")
    for j, (lo, hi) in sorted(state["targets"].items()):
        print(f"[sim] joint {j} commanded range [{math.degrees(lo):7.2f}, {math.degrees(hi):7.2f}] deg")
    print(f"[sim] gait state at end c={ns['c']}, foot target x={ns['cur_x']:.1f} y={ns['cur_y']:.1f} mm")
    print(f"[sim] base start=({x0:.3f},{y0:.3f},{z0:.3f}) end=({x1:.3f},{y1:.3f},{z1:.3f}) m")
    print(f"[sim] planar displacement={disp:.3f} m, path length={path:.3f} m, max |roll|/|pitch|="
          f"{math.degrees(max_tilt):.1f} deg, finite={finite}")
    # IK cross-check against CODE/Matlab/SKOOTR_leg_visualizer.m (same inputs, its L2=248)
    x, y, ns["yaw"], ns["pitch"] = (float(v) for v in IK_INPUT.split())
    ns["L2"] = 248
    q = ns["IK"](x, y)
    ik = {"q1": math.degrees(q[4]), "q2": math.degrees(q[5]), "q0": ns["get_q0"]()}
    print(f"[sim] IK(x={x:g}, y={y:g}; yaw={ns['yaw']:g}, pitch={ns['pitch']:g}, L2=248): "
          f"q0={ik['q0']:.4f} q1={ik['q1']:.4f} q2={ik['q2']:.4f} deg")
    summary = {"steps": state["steps"], "displacement_m": disp, "path_m": path,
               "max_tilt_deg": math.degrees(max_tilt), "finite": finite, "ik": ik,
               "cycles_ok": ns["c"] in (1, 2, 3, 4)}
    with open(os.path.join(OUT_DIR, "sim_summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=2)
    ok = ok and finite and summary["cycles_ok"]
    print(f"[sim] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
