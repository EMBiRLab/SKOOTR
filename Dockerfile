# SKOOTR (ICRA 2025) replication image: headless PyBullet simulation + GNU Octave
# for the MATLAB inverse-kinematics scripts. CPU only.
#
#   docker build --progress=plain -t osrr/embirlab__skootr:demo .
#   docker run --rm --name osrr_skootr --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/embirlab__skootr:demo
#
# Env: SKOOTR_STEPS (sim steps at 240 Hz, default 6000), SKOOTR_OUT (output dir,
# default a fresh temp dir; mount a volume there to keep leg_visualizer.png),
# SKOOTR_IK_INPUT ("x y yaw pitch" for the IK cross-check, default "200 -130 40 20").
# The Arduino firmware (CODE/Arduino) needs the physical robot and is not run.
FROM debian:bookworm-slim

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-venv python3-sympy \
        octave octave-symbolic gnuplot-nox \
        ca-certificates fonts-freefont-otf ghostscript \
    && rm -rf /var/lib/apt/lists/*

# pybullet in a venv (Python 3.11: simulate.py uses match/case, needs >= 3.10)
RUN python3 -m venv /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir numpy==1.26.4 pybullet==3.2.6

# octave-symbolic must use the system Python, which has sympy
ENV PYTHON=/usr/bin/python3 \
    LANG=C.UTF-8

COPY . /opt/skootr
RUN useradd -m -u 1000 skootr
USER skootr
WORKDIR /home/skootr
CMD ["/opt/skootr/docker/run_demo.sh"]
