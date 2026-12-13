#!/bin/bash
# SKOOTR replication demo: headless PyBullet gait simulation + Octave runs of
# the MATLAB IK scripts, with a numerical cross-check between them.
set -u
OUT="${SKOOTR_OUT:-$(mktemp -d -t skootr_demo.XXXXXX)}"
export SKOOTR_OUT="$OUT"
SRC="${SKOOTR_SRC:-/opt/skootr}"
export SKOOTR_SIM_DIR="$SRC/CODE/SKOOTR Simulation"
export SKOOTR_MATLAB_DIR="$SRC/CODE/Matlab"
export SKOOTR_IK_INPUT="${SKOOTR_IK_INPUT:-200 -130 40 20}"
echo "[demo] output dir: $OUT"

echo "[demo] === 1/2 PyBullet simulation (simulate.py, DIRECT mode) ==="
/opt/venv/bin/python -I "$SRC/docker/sim_headless.py"
sim_rc=$?

echo "[demo] === 2/2 Octave: SKOOTR_leg_visualizer.m + SKOOTR_calc_q0.m ==="
octave --no-gui --no-window-system --quiet --eval "run('$SRC/docker/octave/run_matlab_scripts.m')"
oct_rc=$?

cmp_rc=1
if [ $sim_rc -eq 0 ] && [ $oct_rc -eq 0 ]; then
  /opt/venv/bin/python -I - "$OUT" <<'PY'
import json, sys, os
out = sys.argv[1]
ik = json.load(open(os.path.join(out, "sim_summary.json")))["ik"]
q0, q1, q2 = (float(v) for v in open(os.path.join(out, "octave_ik.txt")).read().split())
q0s = float(open(os.path.join(out, "octave_q0sym.txt")).read())
err = max(abs(ik["q0"] - q0), abs(ik["q1"] - q1), abs(ik["q2"] - q2), abs(q0s - q0))
print(f"[demo] IK python q0/q1/q2 = {ik['q0']:.4f}/{ik['q1']:.4f}/{ik['q2']:.4f}; "
      f"octave = {q0:.4f}/{q1:.4f}/{q2:.4f}; symbolic q0 = {q0s:.4f}; max diff {err:.2e} deg")
sys.exit(0 if err < 1e-4 else 1)
PY
  cmp_rc=$?
fi
ls -l "$OUT"
if [ $sim_rc -eq 0 ] && [ $oct_rc -eq 0 ] && [ $cmp_rc -eq 0 ]; then
  echo "[demo] RESULT: PASS"; exit 0
fi
echo "[demo] RESULT: FAIL (sim=$sim_rc octave=$oct_rc compare=$cmp_rc)"; exit 1
