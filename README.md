# erl_oren_bubble_star_demo

**Project page: <https://existentialrobotics.github.io/erl_oren_bubble_star_demo>**

A ROS 2 Humble + **Gazebo Fortress** quadrotor simulation demonstrating
**[OREN](https://github.com/ExistentialRobotics/oren)** — online neural Euclidean signed-distance-field
mapping ([paper](https://arxiv.org/abs/2510.18999)). A quadrotor orbits an obstacle field streaming
depth images while OREN fuses depth and pose into an SDF online. The quad then plans collision-free
paths over the learned SDF with **[Bubble\*](https://github.com/ExistentialRobotics/erl_bubble_star_public)**,
optimizes smooth trajectories through the bubble corridors with
**[erl_gcopter](https://github.com/ExistentialRobotics/erl_gcopter_public)**, and flies them.

![Example mesh reconstructed by OREN from the depth stream](imgs/example_mesh.png)

![Planned trajectories through the mapped obstacle field](imgs/demo_path.png)

OREN, Bubble\*, and erl_gcopter are vendored as git submodules under `external/`. Everything else
(ROS 2, Gazebo, PyTorch/CUDA, Python deps) is provisioned by [pixi](https://pixi.sh).

## Requirements

- Linux x86-64 with an **NVIDIA GPU + driver** (CUDA)
- [pixi](https://pixi.sh)

## Install

```bash
git clone <repo-url> erl_quad_gazebo
cd erl_quad_gazebo
git submodule update --init external/oren external/erl_bubble_star external/erl_gcopter

pixi install
pixi run build
```

The first `pixi run build` also compiles the vendored CUDA/pybind extensions (OREN's `erl_geometry`,
Bubble\*, erl_gcopter). For a non-RTX-30xx GPU, set `CUDAARCHS` first (`89` = 40xx, `75` = 20xx).

## Run

```bash
pixi run sim-oren
```

The quad orbits the obstacle field while OREN maps online, then descends and flies a series of planned
trajectories between random waypoints through the obstacle field, printing per-trajectory planning and
optimization timings. Outputs (mesh, SDF grid, timings, bubble corridor, trajectory) are written to
`output/`. `sim-oren-long` runs the same demo with additional mapping passes.

Other tasks (`sim`, `sim-circle`, `teleop`, …) are defined in `pixi.toml`.

## License

MIT
