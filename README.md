# fp_sim

A minimal but complete robot grasp perception and execution simulation demo built with Python and PyBullet.

The current pipeline is:

`RGB-D input -> object pose acquisition -> coordinate transform -> multi-candidate grasp generation -> reachability/trajectory collision filtering -> pre-grasp -> descend -> close gripper -> lift -> place -> release -> retreat`

If you have already run the project and want a deeper code walkthrough, you can read:

- A short English project introduction: [INTRODUCTION_EN.md](INTRODUCTION_EN.md)
- A full English tutorial: [TUTORIAL_EN.md](TUTORIAL_EN.md)

## Quick Start

Recommended workflow: run on a Linux VM through VSCode Remote SSH.

```bash
cd fp_sim
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python main.py --headless
```

Run with GUI if your environment supports it:

```bash
python main.py
```

Use a real FoundationPose backend:

```bash
python main.py \
  --pose-source foundationpose \
  --foundationpose-backend your_package.your_foundationpose_adapter \
  --headless
```

## Overview

This project is designed as a clean and extensible grasp-perception demo that already covers the full high-level loop from sensing to execution. It includes:

- A PyBullet simulation environment
- A fixed RGB-D camera
- A built-in Franka Panda robot with gripper
- A tabletop scene with a target cube
- A unified pose-estimation interface
- Mask and filtered-depth products for the target object
- A multi-candidate grasp/place planner
- Lightweight reachability and sampled trajectory collision filtering
- A complete staged execution sequence:
  - pre-grasp
  - descend
  - close gripper
  - lift
  - place
  - release
  - retreat

## Project Status Checklist

### Completed

- [x] Standard Python project structure
- [x] PyBullet simulation environment setup
- [x] Franka Panda robot loading
- [x] Gripper open/close control
- [x] Fixed RGB-D camera
- [x] Object mask, bounding box, and filtered depth extraction
- [x] GT pose estimator
- [x] Real FoundationPose backend integration interface
- [x] `base -> camera -> object` transform chain
- [x] Multi-yaw and lateral-offset top-down grasp generation
- [x] Reachability filtering
- [x] Sampled waypoint collision filtering
- [x] Multi-candidate grasp scoring
- [x] Pre-grasp execution
- [x] Descend execution
- [x] Close-gripper execution
- [x] Lift execution
- [x] Place/release/retreat execution

### Completed With Simplified Implementations

- [x] Post-grasp lifting is stabilized with gripper closing plus a fixed attachment constraint
- [x] Attachment can be switched to contact-only or disabled with `--attachment-mode`
- [x] Collision checking samples Cartesian waypoint segments, but is still not a global planner
- [x] Reachability is based on IK feasibility and end-effector position error
- [x] FoundationPose is integrated through a backend adapter; you still provide the real backend module, weights, and runtime

### Good Next Upgrades

- [ ] Continuous collision checking with swept volumes
- [ ] Real global path planning instead of sampled Cartesian waypoints
- [ ] Richer grasp candidates and scoring logic
- [ ] Real mask generation from perception instead of PyBullet segmentation
- [ ] More realistic contact modeling beyond the optional fixed attachment

## Environment Setup

Python `3.10` or `3.11` is recommended.

The recommended workflow is:

- Use VSCode locally
- Connect to a Linux VM through Remote SSH
- Create a virtual environment and run the project inside the Linux VM

This is the most stable option because Linux environments usually install `pybullet` directly from `pip` without the macOS build issues.

### VSCode Remote SSH to a Linux VM

1. Install the `Remote - SSH` extension in VSCode.
2. Connect VSCode to your Linux VM.
3. Open the `fp_sim` project directory on the VM.
4. Run:

```bash
cd fp_sim
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### Alternative: local macOS Apple Silicon

If you want to run locally on macOS Apple Silicon, using `conda-forge` is more reliable because `pybullet` often falls back to a local `clang` build on PyPI.

```bash
conda create -n fp-sim python=3.11
conda activate fp-sim
conda install -c conda-forge pybullet numpy
```

## Install Dependencies

Standard Linux VM workflow:

```bash
pip install -r requirements.txt
```

If you already installed `pybullet` and `numpy` through `conda-forge`, you can skip this step.

## How To Run

### Default GT-pose mode

Run with GUI:

```bash
python main.py
```

Run headless:

```bash
python main.py --headless
```

### Adjust simulation and motion steps

```bash
python main.py --headless --sim-steps 300 --move-steps 200
```

### Run lift-only or contact-only variants

```bash
python main.py --headless --skip-place
python main.py --headless --attachment-mode contact
python main.py --headless --attachment-mode none
```

### Use a real FoundationPose backend

```bash
python main.py \
  --pose-source foundationpose \
  --foundationpose-backend your_package.your_foundationpose_adapter \
  --headless
```

`your_package.your_foundationpose_adapter` must be an importable Python module.

## Pipeline Summary

The current `main.py` flow is:

1. Initialize the PyBullet environment
2. Load the Panda robot, table, and target object
3. Capture RGB and depth from a fixed camera
4. Estimate `camera_T_object`
5. Compute `base_T_object` from `base_T_camera @ camera_T_object`
6. Generate multiple top-down grasp candidates
7. For each candidate:
   - run IK-based reachability filtering
   - run scene collision filtering at key poses and sampled waypoint segments
   - compute a candidate score
8. Select the highest-scoring valid candidate
9. Execute:
   - `pre-grasp`
   - `descend`
   - `close gripper`
   - `lift`
   - `place`
   - `release`
   - `retreat`

## Project Structure

```text
fp_sim/
├── main.py
├── requirements.txt
├── README.md
├── README_TUTORIAL.md
├── sim/
│   ├── __init__.py
│   ├── env.py
│   ├── robot.py
│   ├── camera.py
│   └── objects.py
├── perception/
│   ├── __init__.py
│   └── pose_estimator.py
├── planning/
│   ├── __init__.py
│   └── grasp_planner.py
└── utils/
    ├── __init__.py
    └── transform.py
```

Module responsibilities:

- `sim/env.py`: initialize PyBullet, load the plane, set gravity, and step the world
- `sim/robot.py`: load the Panda robot, run IK, control the gripper, attach the object, and evaluate candidates
- `sim/camera.py`: fixed RGB-D camera with RGB, depth, intrinsics, and extrinsics output
- `sim/objects.py`: load the table and dynamic target object
- `perception/pose_estimator.py`: GT estimator and FoundationPose backend adapter
- `planning/grasp_planner.py`: grasp/place candidate generation plus reachability and sampled trajectory collision-aware scoring
- `utils/transform.py`: pose, quaternion, and homogeneous transform utilities
- `main.py`: full end-to-end pipeline orchestration

## FoundationPose Backend Interface

The repository already includes a `FoundationPoseEstimator`, but it does not bundle real FoundationPose weights or inference code. You provide the backend module.

The backend module should support one of these forms:

1. expose `estimate_pose(...)`
2. expose `create_estimator()` returning an object with `estimate_pose(...)`

Accepted backend outputs:

1. `{"matrix": camera_T_object, "frame": "camera"}`
2. `{"position": ..., "orientation_xyzw": ..., "frame": "camera"}`
3. `{"camera_T_object": ...}`
4. `{"base_T_object": ...}` or `{"matrix": ..., "frame": "base"}`

Recommended backend inputs:

- `rgb_image`
- `depth_image`
- `intrinsics`
- `object_mask`
- `object_bbox`
- `object_depth`
- `filtered_depth_image`
- `object_name`
- `object_id`
- `metadata`

This keeps the main pipeline unchanged when you swap from GT pose to a real estimator.

## Current Capabilities

The current version already supports:

- RGB-D input
- target-object mask, bbox, filtered depth, and depth statistics
- GT pose or real FoundationPose backend selection
- Explicit coordinate transforms
- Multi-yaw and lateral-offset grasp generation
- Reachability checks
- Key-pose and sampled waypoint collision checks
- Candidate scoring and selection
- Pre-grasp motion
- Descend motion
- Gripper closing
- Object lifting
- Place, release, and retreat

## Current Limitations

Even though the checklist is now covered, this is still a minimal runnable demo rather than a production-grade grasping system.

Current limitations:

- Grasp success defaults to a simplified fixed-constraint attachment, though contact-only and no-attachment modes are available
- Collision checking samples waypoint segments, but it is not continuous swept-volume collision checking
- Only top-down grasps are considered
- Place/release is implemented, but recovery and re-planning after failure are not
- The real FoundationPose runtime is not bundled; you provide it yourself

## Notes

- The PyBullet world frame is used as the robot base frame in this demo
- Camera extrinsics are computed from a fixed virtual camera pose
- The target object is dynamic so the close/lift/place/release sequence can be demonstrated
- If you use VSCode Remote SSH on a Linux VM, prefer the `venv + pip` workflow
- If you need local macOS ARM execution, prefer `conda-forge::pybullet`
