# CLAUDE.md

## What this is

Code of the master thesis / IROS 2024 paper "Camera-Based Belief Space Planning in
Discrete Partially-Observable Domains" (Freund, Phiquepal, Orthey, Toussaint).
It is a fork of OMPL.app 1.5.2 (`ompl/` is the OMPL core, vendored, not a
submodule) that adds:

- the **PTO planner** (path tree optimization, belief-space planning in discrete
  partially observable worlds): `ompl/src/ompl/geometric/planners/partial/Partial.h`,
  `.../partial/src/Partial.cpp` (class `ompl::geometric::Partial`);
- the **world model** (partially observable objects, belief states):
  `ompl/src/ompl/base/World.h`, `ompl/src/ompl/base/src/World.cpp`;
- hooks in `SpaceInformation`, `SimpleSetup`, `ProblemDefinition` and
  `StateValidityChecker` (`setStateValidityAndTargetChecker`, `TargetCheckerFn`,
  `initWorld`, benchmark mode `setBenchmarkSettings` / `getBenchmarkSolutionCosts`);
- Python binding generator changes in `ompl/py-bindings/generate_bindings.py`.

The experiments of the paper (door, search and rescue, warehouse, parking) are in a
second repository, https://github.com/janisfreund/thesis-pybullet (PyBullet
front end: `pb_ompl.py`, `scripts/environments.py`, `scripts/camera_state_sampler.py`,
`scripts/benchmarks.py`). It imports the Python bindings of this fork.

## Build (native)

Ubuntu 20.04, Boost, Eigen, assimp, fcl/ccd, castxml, pygccxml + pyplusplus:

    mkdir build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release -DOMPL_REGISTRATION=OFF
    make update_util_bindings update_base_bindings update_geometric_bindings
    cmake .
    make -j3 ompl py_ompl_util py_ompl_base py_ompl_geometric thesis_RigidBodyPlanning

The compiled modules are copied into `ompl/py-bindings/ompl/<module>/` (source
tree); put `ompl/py-bindings` on `PYTHONPATH`.

## Run

- `thesis_RigidBodyPlanning`, `thesis_Benchmark` (`demos/Thesis/`): pure C++ toy
  problems with random observation callbacks.
- Paper benchmarks: thesis-pybullet `scripts/benchmarks.py` (GUI, writes
  `./benchmark_data`). A headless equivalent is `docker/run_demo.py`.

## Architecture notes

- PTO runs three phases: random graph (`createRandomGraph`), belief graph
  (`createBeliefGraph`), dynamic-programming costs and path tree extraction
  (`calculateCosts`, `constructPathTree`, `pathExtraction`).
- Observations come from a Python callback (`target_found` in `pb_ompl.py`) that
  renders a 224x224 PyBullet camera image and detects coloured objects; validity
  checking is a Python callback too, so planning speed is dominated by Python.
- "Iterations" in benchmark mode are PTO iterations (graph growth steps), checkpoints
  every `step` iterations record the current path-tree cost (inf = unsolved).

## Docker

    docker build --progress=plain -t osrr/janisfreund__path-tree-optimization:demo .
    docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/janisfreund__path-tree-optimization:demo

`Dockerfile` (Ubuntu 20.04, PyBullet 3.2.5 as in the paper) builds libompl, the
Python modules util/base/geometric and the thesis demos, clones thesis-pybullet at
commit 8e4f64a into `/opt/thesis-pybullet`, and runs `docker/run_demo.py`
(door scenario, default vs camera sampler, prints `[demo] RESULT: PASS|FAIL`).
Environment variables `PTO_ENV`, `PTO_SEEDS`, `PTO_ITERS`, `PTO_STEP`,
`PTO_SAMPLERS`, `PTO_OUT` change the run. CPU only; no GPU needed.
