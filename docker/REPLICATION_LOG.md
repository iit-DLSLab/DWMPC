---
venue: IROS
year: 2024
repo: iit-DLSLab__DWMPC
url: https://github.com/iit-DLSLab/DWMPC
commit: 2a7d15a
paper: Accelerating Model Predictive Control for Legged Robots through Distributed Optimization
languages: C, C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/build_solvers.sh, docker/run_demo.py
base_image: ubuntu:22.04
gpu_required: "no"
data: none (MuJoCo simulation of Aliengo via gym-quadruped)
demo: headless closed-loop DWMPC (front/back-leg subsystems, acados SQP-RTI, 100 Hz) trotting Aliengo forward in gym-quadruped/MuJoCo for 10 s
run_command: docker build -t osrr/iit-dlslab__dwmpc:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/iit-dlslab__dwmpc:demo
result: partial
result_detail: "Aliengo trot 10 s at 0.3 m/s: 3.22 m walked, base min 0.338 m, no fall, MPC 0.99 ms median/1.27 ms mean per call on CPU (20 s at 0.5 m/s also PASS); paper's centralized-vs-distributed 75% speed-up not checkable (no centralized solver released, repo uses N=15 vs paper N=50)"
fixes: acados submodule cloned at pinned commit 04c91bf; ndcurves from robotpkg apt; generated front/back solver .so rebuilt against image acados (skipping unused 33 MB *_jac_hess.c); gym-quadruped pinned to 13044fbd9b with numpy<2 and opencv-python 4.10 (apt pybind11 2.9 predates NumPy 2); gym-quadruped asset dir made writable for non-root user; headless demo script replacing keyboard/viewer example
image_size: 3.4 GB
build_minutes: 13
work_minutes: 45
date: "2026-12-18"
---

## Summary

DWMPC splits the whole-body MPC of a quadruped into two subsystems (front legs, back legs), each with its own
acados OCP sharing the floating base, coordinated through ADMM-style consensus. The C++ library (pybind11 module
`pydwmpc`) builds in an Ubuntu 22.04 image and a headless version of the upstream example (`example/sim_dwmpc.py`)
makes the Aliengo trot forward in gym-quadruped/MuJoCo. The robot walks stably (10 s at 0.3 m/s and 20 s at
0.5 m/s, no falls) and one MPC call takes about 1 ms on 3 CPU cores. The paper's main quantitative claim (up to 75%
less solve time than a centralized whole-body MPC; 10 ms vs 40 ms for the quadruped manipulator) cannot be checked:
the repository ships only the distributed front/back solvers (no centralized solver and no arm subsystem) and the
current configuration (N=15, 100 Hz) differs from the paper's (N=50, 50 Hz). Result: `partial`.

All runs were CPU-only (`--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`, no `--gpus`; the host GPU was unavailable,
and none is needed). Builds used 3 parallel jobs (`JOBS=3` build arg -> `MAKEFLAGS=-j3`, `cmake --build -j3`).

## Repository

- C++ controller: `src/dwmpc.cpp` (gait timer, ndcurves Bezier swing trajectories, references),
  `src/distributed_solver.cpp` (consensus iterations, duals, receding-horizon warm start),
  `src/acadosInterface.cpp` (front/back acados solvers), `src/py_dwmpc.cpp` (pybind11).
- `c_generated_code/`: acados-generated C for the front and back OCPs (Aliengo, N=15, SQP-RTI, HPIPM,
  Gauss-Newton), plus prebuilt `.so` files; `generate_ocp.py` regenerates them (adam + casadi + acados Python).
- `config/config.yaml` read from the hard-coded path `/usr/include/dls2/controllers/dwmpc/config/config.yaml`
  (so `make install` is required).
- `third_party/acados`: submodule at 04c91bf (2024-08-02). No Dockerfile, no tests.
- Example: `example/sim_dwmpc.py` (MuJoCo viewer, keyboard velocity commands, infinite loop).

## Steps

1. Read README/CMakeLists/sources. Dependencies: Eigen, yaml-cpp, pybind11, ndcurves (`/opt/openrobots`), acados,
   gym-quadruped. Picked the gym-quadruped commit just before DWMPC HEAD (13044fbd9b, 2025-04-17, v1.0.5) since
   upstream commit 117394a6 says "fix for new version of gym_quadruped".
2. Dockerfile (Ubuntu 22.04): apt toolchain + Eigen/yaml-cpp/pybind11/boost-serialization; `robotpkg-ndcurves`
   1.1.2 from the robotpkg apt repo; acados cloned at the submodule commit (the submodule is empty in a plain
   clone) and installed into `third_party/acados/{include,lib}`; DWMPC built via its CMakeLists (which also
   `add_subdirectory`s acados) and installed.
3. `docker/build_solvers.sh` rebuilds `libacados_ocp_solver_{front,back}.so` against the image's acados instead of
   using the committed binaries. First attempt globbed all `*_model/*.c` and got stuck compiling the 33 MB
   `*_dyn_disc_phi_fun_jac_hess.c` (not used with Gauss-Newton and not listed in the generated Makefile); restricted
   to the Makefile's sources -> ~80 s per solver.
4. pip: `numpy<2` (apt pybind11 2.9 predates NumPy 2) made pip backtrack through many opencv-python wheels
   (newer ones need NumPy 2); pinned `opencv-python==4.10.0.84`, `mujoco==3.3.2`. Moved the pip layer before
   `COPY .` for caching.
5. First run as non-root user: `PermissionError: ... gym_quadruped/utils/mujoco/assets/aliengo-flat.xml`
   (gym-quadruped writes the generated scene XML into its package dir). Fixed by chowning that assets dir to the
   `dwmpc` user in the Dockerfile.
6. `docker/run_demo.py`: same loop as the example (MPC 100 Hz, sim 200 Hz, PD on MPC joint references, Kp=20,
   Kd=3, step height 0.1) with `base_vel_command_type="forward"`, fixed duration, no rendering; times each
   `mpc.run()`, logs a CSV trajectory to a temp dir (or `DWMPC_OUT_DIR`), PASS if no termination (invalid
   base/thigh contact), base height > 0.2 m and at least 40% of the commanded distance walked.

## Result

Default run (`docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/iit-dlslab__dwmpc:demo`, non-root):

```
Dwmpc initialized
[demo] simulated 10.00 s, 1000 MPC calls (2 subsystems: front/back legs)
[demo] MPC run() wall time [ms]: mean 1.27, median 0.99, p95 1.09, max 58.60
[demo] forward distance 3.217 m (commanded 3.000 m), mean vx 0.322 m/s, lateral drift 0.041 m
[demo] base height: min 0.338 m, final 0.353 m
[demo] RESULT: PASS
```

`-e DWMPC_DEMO_SECONDS=20 -e DWMPC_REF_VEL=0.5`:

```
[demo] simulated 20.00 s, 2000 MPC calls (2 subsystems: front/back legs)
[demo] MPC run() wall time [ms]: mean 1.22, median 1.00, p95 1.13, max 43.40
[demo] forward distance 10.604 m (commanded 10.000 m), mean vx 0.530 m/s, lateral drift 0.323 m
[demo] base height: min 0.321 m, final 0.354 m
[demo] RESULT: PASS
```

(The max is the first, cold-start call.) Paper (Intel i7-13700H, N=50, 50 Hz): distributed ~10 ms vs centralized
~40 ms for the quadruped manipulator; no absolute numbers for the quadruped-only case are given in the text.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/iit-DLSLab__DWMPC.git
cd iit-DLSLab__DWMPC
docker build -t osrr/iit-dlslab__dwmpc:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/iit-dlslab__dwmpc:demo
# longer/faster run, trajectory CSV kept on the host:
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e DWMPC_DEMO_SECONDS=20 -e DWMPC_REF_VEL=0.5 \
    -e DWMPC_OUT_DIR=/out -v <outdir>:/out osrr/iit-dlslab__dwmpc:demo
# interactive upstream example with the viewer (X11 host):
xhost +local:docker
docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
    osrr/iit-dlslab__dwmpc:demo python3 example/sim_dwmpc.py
```

## Limitations / notes

- Only the distributed controller is released; the centralized whole-body MPC baseline, the quadruped-manipulator
  (arm subsystem) and the residual-convergence experiments of the paper are not in the repo, so the 75%
  speed-up and convergence plots were not reproduced. The released config (N=15 at 100 Hz) also differs from the
  paper's N=50 at 50 Hz.
- `generate_ocp.py` (regenerating the solvers with adam/casadi) was not run; the committed generated C code was
  compiled as is.
- The interactive viewer example (`example/sim_dwmpc.py`) was not run (needs a display); the headless demo uses
  the same calls.
- BLASFEO is built with acados' default `X64_AUTOMATIC` target, i.e. tuned to the build machine's CPU.
- Timing is wall time of `mpc.run()` from Python on a shared host with `--cpus=3`.

## Reviewer note (2026-12-18)

Checked:
- Only untracked files were added to the repo. The `third_party/acados` submodule is uninitialised at 04c91bf, which is the commit the image clones.
- `generate_ocp.py:415` sets `N = 15`.
- The default-run log reports 3.217 m forward against 3.000 m commanded, with base height min 0.338 m, and ends in `RESULT: PASS`.
- The second-run log covers 20 s at 0.5 m/s: 10.604 m, MPC mean 1.22 ms and median 1.00 ms per call (max 43.4 ms), and also ends in `PASS`.

The result stays partial: the paper's main claim (distributed vs centralized solve time) cannot be checked, because no centralized baseline is released and the released horizon (N=15) differs from the paper's N=50. The arm subsystem and the convergence experiments are not in the repo.
