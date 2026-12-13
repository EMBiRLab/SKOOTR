---
venue: ICRA
year: 2025
repo: EMBiRLab__SKOOTR
url: https://github.com/EMBiRLab/SKOOTR
commit: 838b6d5
paper: "SKOOTR: A Skating, Omni-Oriented, Tripedal Robot"
languages: Python, MATLAB, Arduino C++
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/sim_headless.py, docker/octave/run_matlab_scripts.m
base_image: debian:bookworm-slim
gpu_required: "no"
data: bundled (URDF + STL meshes)
demo: headless PyBullet run of the upstream skating-gait simulation (25 s simulated) plus Octave runs of both MATLAB IK scripts, cross-checked against the Python IK
run_command: docker build --progress=plain -t osrr/embirlab__skootr:demo . && docker run --rm --name osrr_skootr --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/embirlab__skootr:demo
result: partial
result_detail: "simulate.py 6000 steps headless: robot skates 0.64 m (path 0.68 m), tilt <= 16 deg, all values finite; Octave IK q0/q1/q2 = 46.0418/39.6320/144.1160 deg identical to Python IK (diff 6e-8) and to the symbolic q0; shipped visualizer inputs outside the leg workspace; hardware experiments and Arduino firmware not run"
fixes: GUI->DIRECT and step limit via runpy wrapper; numpy 1.26 for pybullet 3.2.6; fonts-freefont-otf + ghostscript for headless Octave plots; temp copy of SKOOTR_calc_q0.m with row-leading numbers wrapped in sym() (Octave matrix-literal bug); temp copy of the visualizer with reachable inputs
image_size: 1.34 GB
build_minutes: 2
work_minutes: 35
date: "2026-12-13"
---

## Summary

SKOOTR is mainly a hardware release (CAD, BOM, assembly guide, Arduino firmware). Its software parts are a
PyBullet simulation of the skating gait (`CODE/SKOOTR Simulation/simulate.py`) and two MATLAB scripts for the
leg inverse kinematics. All three were run headless in a CPU-only Docker image (MATLAB scripts in GNU Octave,
no MATLAB licence). The simulation runs as shipped (GUI redirected to DIRECT and a step limit added from a
wrapper) and the robot moves 0.64 m in 25 s of simulated time. The Octave runs of both MATLAB scripts give the
same joint angles as the Python IK. The paper's hardware experiments (skating speeds, omni-orientation,
terrain) cannot be reproduced without the robot, and the Arduino firmware was not compiled or run, so the
result is `partial`.

## Repository

- `CAD/`: STL parts, assembly guide and BOM (PDF).
- `CODE/Arduino/SKOOTR_INIT`, `SKOOTR_MAIN`: firmware (Servo, I2Cdev/MPU6050 DMP, PID_v1); needs the robot.
- `CODE/Matlab/SKOOTR_calc_q0.m`: symbolic derivation (Symbolic Math Toolbox) of the hub angle q0 from IMU yaw/pitch.
- `CODE/Matlab/SKOOTR_leg_visualizer.m`: planar 2-link IK for a foot target and plot of the leg.
- `CODE/SKOOTR Simulation/simulate.py`, `skootr.urdf`, 23 STL meshes: PyBullet gait simulation (GUI,
  infinite loop, Python >= 3.10 for `match`).
- No Dockerfile, no requirements file, no tests. HEAD 838b6d5.

## Steps

1. Read all the code. `simulate.py` uses `p.connect(p.GUI)` and `while 1:`, loads `skootr.urdf` relative to
   the cwd. The IK functions read module globals `yaw`, `pitch`, `L2`.
2. Wrote `Dockerfile` (`debian:bookworm-slim`, Octave 7.3, octave-symbolic 3.0.1, python3-sympy, gnuplot-nox,
   venv with pybullet 3.2.6) and `docker/sim_headless.py`. This script runs the unmodified `simulate.py` via
   `runpy`, swaps `GUI` for `DIRECT`, wraps `stepSimulation` (records base pose, raises after `SKOOTR_STEPS`)
   and `setJointMotorControl2` (records commanded ranges), and then calls the script's own `IK()`.
   `docker build` has no `--cpus` option. The build only does apt/pip installs and runs no parallel
   compilation, so the 3-job limit was respected. Every `docker run` used `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`, except one `octave --version` probe that exited at once.
3. First run: `ImportError: numpy.core.multiarray failed to import` (the pybullet wheel is built against
   numpy). Fix: `numpy==1.26.4`.
4. Octave, `SKOOTR_leg_visualizer.m` as shipped: `error: atan2: not defined for complex numbers`. The shipped
   inputs (x=220, y=-100, yaw=pitch=50, L2=248) give an acosd argument of -1.063, so the target is outside the
   leg workspace (MATLAB would also fail in `atan2d` with complex inputs). The demo reports this, then runs a
   temp copy with the four input lines replaced by `SKOOTR_IK_INPUT` (default `200 -130 40 20`, inside the
   gait range used by `simulate.py`).
5. Plotting: `ft_text_renderer: invalid bounding box` → added `fonts-freefont-otf`; then `'gs' binary is
   required` → added `ghostscript`. Plots use the gnuplot toolkit (qt would need an X server).
6. `SKOOTR_calc_q0.m`: `octave_base_value::map_value(): wrong type argument 'scalar'`. I narrowed this down to
   Octave matrix literals that mix all-double rows with sym rows (`[1 0; 0 x]` fails, `[[1 0];[0 x]]` works).
   The same failure appeared with Octave 8.4/symbolic 3.1.1 (Ubuntu 24.04), Octave 9.4/symbolic 3.2.1 (Debian
   trixie) and symbolic 3.2.1 on Octave 7.3. Workaround: run a temp copy in which each row's leading number is
   wrapped in `sym()` (regex, maths unchanged). The upstream file is untouched.
7. Final run: PASS in about 3 s wall time. Image 1.34 GB.

## Result

```
[sim] joints=10 steps=6000 dt=1/240 s (simulated 25.0 s)
[sim] joint 4 commanded range [ -17.21,   -1.46] deg
[sim] joint 5 commanded range [  78.78,  102.71] deg
[sim] joint 6 commanded range [  20.00,   20.00] deg
...
[sim] gait state at end c=4, foot target x=197.8 y=-130.0 mm
[sim] base start=(-0.000,-0.000,0.100) end=(-0.640,0.062,0.101) m
[sim] planar displacement=0.643 m, path length=0.680 m, max |roll|/|pitch|=16.0 deg, finite=True
[sim] IK(x=200, y=-130; yaw=40, pitch=20, L2=248): q0=46.0418 q1=39.6320 q2=144.1160 deg
[sim] RESULT: PASS
[octave] --- SKOOTR_leg_visualizer.m, inputs as shipped (x=220 y=-100 yaw=50 pitch=50) ---
[octave] shipped inputs are outside the leg workspace: atan2: not defined for complex numbers
[octave] --- SKOOTR_leg_visualizer.m, inputs x=200 y=-130 yaw=40 pitch=20 ---
[octave] leg visualizer: q0=46.0418 q1=39.6320 q2=144.1160 deg, figure saved
[octave] --- SKOOTR_calc_q0.m (symbolic) ---
  acos( sqrt(L0^2 sin^2(pitch) cos^2(yaw) + L0^2 sin^2(yaw)) / L0 )   (pretty-printed by SymPy)
[octave] calc_q0 at yaw=40 pitch=20 deg: 46.0418 deg
[demo] IK python q0/q1/q2 = 46.0418/39.6320/144.1160; octave = 46.0418/39.6320/144.1160; symbolic q0 = 46.0418; max diff 5.95e-08 deg
[demo] RESULT: PASS
```

The symbolic result from `SKOOTR_calc_q0.m` is the closed form hard-coded in `simulate.py` (`get_q0`) and in
the visualizer. `leg_visualizer.png` (in `SKOOTR_OUT`) shows the leg reaching the target. Logs and the figure
were kept outside the repository.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/EMBiRLab__SKOOTR.git
cd EMBiRLab__SKOOTR
docker build --progress=plain -t osrr/embirlab__skootr:demo .
docker run --rm --name osrr_skootr --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/embirlab__skootr:demo
# keep the figure and JSON summary:
mkdir -p <out> && chmod 777 <out>
docker run --rm --name osrr_skootr --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
  -e SKOOTR_OUT=/out -v <out>:/out osrr/embirlab__skootr:demo
# options: -e SKOOTR_STEPS=12000  -e SKOOTR_IK_INPUT="180 -120 35 15"
```

## Limitations / notes

- None of the paper's experiments were reproduced: hardware skating speed, omni-orientation and terrain tests
  need the physical robot. The Arduino firmware (`CODE/Arduino`) was neither compiled nor run.
- The simulation is the authors' simple gait demo. Only leg 1 is actuated through the IK, legs 2/3 are held
  fixed, and friction/mass values are set ad hoc in the script. The 0.64 m displacement shows that the gait
  moves the robot. It is not a number from the paper.
- `simulate.py` uses L2=253.6 and the visualizer uses L2=248 ("248 with friction contact, 265 with rolling
  contact"). The cross-check evaluates the Python IK with L2=248.
- The shipped visualizer inputs are unreachable (see step 4). The upstream file is not edited. The demo uses
  a temp copy with other inputs.
- In Octave, `SKOOTR_calc_q0.m` only runs from a temp copy with `sym()`-wrapped matrix-row heads (see step 6).
  MATLAB was not used.
- Octave prints `error: ignoring const execution_exception& while preparing to exit` at shutdown after the
  symbolic package was loaded. This is harmless: the exit code is 0.
- `simulate.py` prints `getJointInfo` for every joint and Bullet warns about dummy links without inertia.
  These come from upstream and are harmless.
