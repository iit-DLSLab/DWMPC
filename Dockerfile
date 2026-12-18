# DWMPC: Distributed Whole-Body MPC for quadrupeds (IROS 2024) - headless demo image.
#
# Build (from the repository root; acados is cloned at the submodule commit, so
# `git submodule update` is not required):
#     docker build -t osrr/iit-dlslab__dwmpc:demo .
#
# Run the headless demo (Aliengo trotting forward in gym-quadruped/MuJoCo for 10 s,
# DWMPC with front/back-leg subsystems at 100 Hz; CPU only):
#     docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/iit-dlslab__dwmpc:demo
#
# Options (environment variables):
#     -e DWMPC_DEMO_SECONDS=20   simulated duration (default 10)
#     -e DWMPC_REF_VEL=0.5       forward velocity command in m/s (default 0.3)
#     -e DWMPC_OUT_DIR=/out      where the trajectory CSV is written (default: temp dir)
#
# Interactive upstream example with the MuJoCo viewer (Linux host with X11):
#     xhost +local:docker
#     docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#         osrr/iit-dlslab__dwmpc:demo python3 example/sim_dwmpc.py

FROM ubuntu:22.04

ARG ACADOS_COMMIT=04c91bf221b32050050052b9a749e6835f8b64f4
ARG GYM_QUADRUPED_COMMIT=13044fbd9b
ARG JOBS=3

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j${JOBS}

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates curl gnupg \
        python3 python3-dev python3-pip \
        libeigen3-dev libyaml-cpp-dev pybind11-dev libboost-serialization-dev \
        libgl1 libglib2.0-0 libegl1 \
    && rm -rf /var/lib/apt/lists/*

# ndcurves (header-only Bezier curves used for swing trajectories) from robotpkg -> /opt/openrobots
RUN install -d /etc/apt/keyrings \
    && curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc -o /etc/apt/keyrings/robotpkg.asc \
    && echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub jammy robotpkg" \
        > /etc/apt/sources.list.d/robotpkg.list \
    && apt-get update && apt-get install -y --no-install-recommends robotpkg-ndcurves \
    && rm -rf /var/lib/apt/lists/*

# gym-quadruped at the April 2025 commit matching example/sim_dwmpc.py; numpy<2 because the
# apt pybind11 (2.9) predates NumPy 2, hence an opencv-python release that still supports NumPy 1.x
RUN python3 -m pip install --no-cache-dir \
        "mujoco==3.3.2" "numpy<2" "scipy>=1.15.1" "opencv-python==4.10.0.84" \
        "gym-quadruped @ git+https://github.com/iit-DLSLab/gym-quadruped.git@${GYM_QUADRUPED_COMMIT}"

COPY . /dwmpc
WORKDIR /dwmpc

# acados at the commit pinned by the upstream submodule (the submodule directory is empty in a plain clone)
RUN rm -rf third_party/acados \
    && git clone https://github.com/acados/acados.git third_party/acados \
    && git -C third_party/acados checkout ${ACADOS_COMMIT} \
    && git -C third_party/acados submodule update --init --recursive \
    && cmake -S third_party/acados -B /tmp/acados_build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/acados_build -j${JOBS} --target install \
    && rm -rf /tmp/acados_build

ENV ACADOS_SOURCE_DIR=/dwmpc/third_party/acados \
    LD_LIBRARY_PATH=/usr/lib/dls2/controllers/dwmpc:/dwmpc/third_party/acados/lib:/opt/openrobots/lib \
    PYTHONPATH=/usr/lib/dls2/controllers/dwmpc

# Rebuild the generated front/back OCP solvers against this acados, then build and install DWMPC
# (installs config.yaml to /usr/include/dls2/controllers/dwmpc/config, which the library reads)
RUN bash docker/build_solvers.sh /dwmpc/c_generated_code \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j${JOBS} \
    && cmake --install build

# gym-quadruped writes the generated <robot>-<scene>.xml next to its packaged assets at runtime
RUN useradd -m -u 1000 dwmpc && chown -R dwmpc:dwmpc /dwmpc \
    && chown -R dwmpc:dwmpc "$(python3 -c 'import gym_quadruped, os; print(os.path.dirname(gym_quadruped.__file__))')/utils/mujoco/assets"
USER dwmpc
ENV MUJOCO_GL=egl

CMD ["python3", "docker/run_demo.py"]
