# fp_sim Tutorial

This document explains how the current project works at the system level and how the code is organized.

It is meant for understanding the pipeline, not for installation instructions.

Recommended reading order:

1. `main.py`
2. `planning/grasp_planner.py`
3. `sim/robot.py`
4. `sim/camera.py`
5. `perception/pose_estimator.py`
6. `utils/transform.py`
7. `sim/env.py`
8. `sim/objects.py`

---

## 1. What This Demo Does

In one sentence:

> The demo observes a target object with a fixed RGB-D camera, estimates its pose, generates grasp/place candidates, filters and scores them, then drives a Panda robot through pre-grasp, descend, close, lift, place, release, and retreat.

Compared with the earlier minimal version, this project now includes a simplified but complete grasp execution loop.

---

## 2. Full Pipeline

The current pipeline is:

`RGB-D -> pose estimator -> coordinate transform -> multi-candidate grasp/place planning -> reachability filtering -> sampled trajectory collision filtering -> scoring -> pre-grasp -> descend -> close -> lift -> place -> release -> retreat`

Expanded:

1. Start PyBullet
2. Load the Panda robot, table, and target cube
3. Capture one RGB-D observation from a fixed camera
4. Estimate `camera_T_object`
5. Convert it into `base_T_object`
6. Generate multiple top-down grasp/place candidates
7. Evaluate each candidate for:
   - IK reachability
   - scene collision risk at key poses and sampled waypoint segments
   - candidate score
8. Select the best valid candidate
9. Execute:
   - `pre-grasp`
   - `descend`
   - `close gripper`
   - `lift`
   - `place`
   - `release`
   - `retreat`

This is why the project now covers perception, planning, and execution together.

---

## 3. Why Panda Replaced KUKA

The first version used KUKA iiwa, which was fine for moving above an object but not ideal for demonstrating grasp closure and lifting.

The current version uses Franka Panda because:

- It is included in PyBullet data
- It has a gripper
- It is more natural for grasp demos
- It avoids external robot model downloads

So `sim/robot.py` is now not just an arm controller, but a manipulation executor.

---

## 4. Reading `main.py`

`main.py` is the best place to understand the data flow quickly.

It has four main roles.

### 4.1 Runtime configuration

Important command-line flags:

- `--headless`
- `--sim-steps`
- `--settle-steps`
- `--move-steps`
- `--pose-source`
- `--foundationpose-backend`
- `--attachment-mode`
- `--skip-place`
- `--path-step-distance`

This means the main program can already switch between:

- `gt`
- `foundationpose`

without changing the rest of the pipeline.

### 4.2 Scene construction

`main()` creates:

- `SimulationEnv`
- `SimpleRobotArm`
- `SceneObjects`
- `FixedCamera`
- `PoseEstimator`
- `MultiStageGraspPlanner`

These correspond to:

- the world
- the executor
- the scene
- the sensor
- the perception module
- the planning module

### 4.3 `run_pipeline()`

This is the main system loop:

1. Get RGB and depth from the camera
2. Estimate object pose in the camera frame
3. Transform it into the robot base frame
4. Generate and score grasp candidates
5. Select the best valid candidate
6. Execute the grasp/place sequence

### 4.4 `execute_grasp_sequence()`

This function performs the staged action sequence:

1. Open gripper
2. Move to pre-grasp
3. Descend to grasp pose
4. Close gripper
5. Lift the object
6. Move to a place pose
7. Release the object
8. Retreat upward

This is where the previously missing `descend`, `close`, and `lift` steps are now implemented.

---

## 5. Coordinate Frames Still Matter Most

Even with the new execution logic, coordinate frames remain the most important system concept.

The three key frames are:

- `base`
- `camera`
- `object`

Meaning:

- `base`: robot base frame, which is the PyBullet world frame in this demo
- `camera`: camera frame
- `object`: object frame

The robot needs:

`base_T_object`

The perception module usually provides:

`camera_T_object`

So the key transform is:

`base_T_object = base_T_camera @ camera_T_object`

This relationship is central to the whole system.

---

## 6. `sim/camera.py`: From RGB To RGB-D

The camera module now returns:

- `rgb`
- `depth`
- `depth_buffer`
- `segmentation`
- target `object_mask`
- target `object_depth`
- filtered depth
- target bounding box and depth statistics

and also:

- `intrinsics`
- `base_T_camera`
- `view_matrix`
- `projection_matrix`

This makes the camera module useful not only for rendering, but also for real pose-estimation integration.

### Why depth was added

Real 6D pose estimation backends often need:

- RGB
- depth
- intrinsics

So adding depth was an important step toward real FoundationPose compatibility.

The segmentation-derived object mask is still simulation-only, but it makes the backend interface closer to real 6D pose pipelines that consume RGB, depth, intrinsics, and a target mask.

---

## 7. `perception/pose_estimator.py`

This module now supports two estimator paths.

### 7.1 `GTPoseEstimator`

This is the default baseline.

It:

1. Reads object GT pose from PyBullet
2. Builds `base_T_object`
3. Converts it into `camera_T_object`
4. Returns the result in a unified estimator-style format

So even though the data comes from simulation GT, the interface behaves like a real vision module.

### 7.2 `FoundationPoseEstimator`

This is now a real backend adapter, not just a placeholder.

It supports:

- `--pose-source foundationpose`
- `--foundationpose-backend your_module`

Your backend only needs to:

- be importable
- expose `estimate_pose(...)`
  or
- expose `create_estimator()`

and return either `camera_T_object` or an equivalent pose representation.

This is why the repository can now claim FoundationPose integration support at the system level.

What is already done:

- main pipeline switching
- backend loading
- output normalization into a standard pose format

What you still provide:

- real backend code
- weights
- runtime environment

---

## 8. `planning/grasp_planner.py`

The planner is no longer a single fixed-offset pre-grasp generator.

It is now a multi-candidate grasp/place planner.

### 8.1 Candidate generation

It enumerates eight top-down yaw angles and several small lateral offsets:

- 0
- pi/4
- pi/2
- 3pi/4
- pi
- 5pi/4
- 3pi/2
- 7pi/4
- centered, left-shifted, and right-shifted grasp centers

For each yaw/offset pair, it generates:

- `pre_grasp_position`
- `grasp_position`
- `lift_position`
- `pre_place_position`
- `place_position`
- `retreat_position`

So each candidate is a small staged motion plan, not just one pose.

### 8.2 Candidate evaluation

Each candidate is checked for:

- pre-grasp reachability
- grasp reachability
- lift reachability
- place and retreat reachability
- collision-free status at all key stages
- collision-free status along sampled waypoint segments

### 8.3 Candidate scoring

The score currently combines:

- reachability
- collision-free status
- minimum clearance
- IK position error
- sampled path position error
- lightweight yaw and lateral-offset preference terms

This is how the repository now covers:

- reachability filtering
- key-pose and sampled waypoint collision filtering
- multi-candidate grasp scoring

It is still not a full global motion planner. It is now stronger than key-pose-only planning because the same Cartesian segments used during execution are sampled during candidate validation.

---

## 9. `sim/robot.py`

This file now contains the main execution logic for manipulation.

It covers eight things.

### 9.1 Panda loading

The robot model is:

`franka_panda/panda.urdf`

### 9.2 Joint partitioning

The code separates:

- the 7 arm joints
- the 2 finger joints

This is necessary for joint-space IK control and independent gripper control.

### 9.3 IK solving

`solve_ik()` computes arm joint targets for a desired end-effector pose.

### 9.4 Candidate evaluation

`evaluate_pose_candidate()`:

1. solves IK for the candidate
2. temporarily resets the robot to that configuration
3. checks `getClosestPoints()` against the table and scene objects
4. estimates reachability from end-effector error
5. returns collision and clearance information

This is where reachability filtering and collision checks are implemented.

`evaluate_linear_path()` repeats that same check over interpolated Cartesian waypoints, so the planner can reject candidates that are safe at the endpoints but unsafe along the segment.

### 9.5 Gripper control

- `open_gripper()`
- `close_gripper()`

These are now real execution steps, not placeholders.

### 9.6 Linear waypoint execution

`move_linear_to_pose()` splits long Cartesian moves into short waypoint moves. This keeps planning and execution closer to each other than a single IK jump per stage.

### 9.7 Place and release

`release_object()` opens the gripper, removes any fixed grasp constraint, and steps the simulation so the object can settle at the place pose.

### 9.8 Simplified post-grasp attachment

To make the default demo robust, the code attaches the object to the hand with a fixed constraint once the object is close enough after closing.

This is not meant to be a perfect physics-based grasp model. It is a pragmatic choice to make the close/lift/place demo reliable.

The attachment behavior is now configurable through `--attachment-mode`:

- `constraint`: stable demo mode with a fixed constraint
- `contact`: contact-only success reporting, without creating a fixed constraint
- `none`: no post-close attachment

That is why `lift` and `place` are reliable by default, even though the contact model is intentionally simplified.

---

## 10. `sim/objects.py`

The cube is now dynamic rather than fixed.

That change matters because:

- a fixed object works for perception-only demos
- a dynamic object is needed to demonstrate closing and lifting

The module also sets basic dynamics properties like mass and friction to keep the demo stable.

---

## 11. How To Follow The Data Flow In Code

If you want to debug or understand the pipeline, trace these values in order.

### Step 1: camera outputs

Inspect:

- `observation["rgb"]`
- `observation["depth"]`
- `object_observation["object_mask"]`
- `object_observation["bbox_xyxy"]`
- `object_observation["depth_stats"]`
- `camera_info["intrinsics"]`
- `camera_info["base_T_camera"]`

### Step 2: estimator output

Inspect:

- `pose_in_camera["position"]`
- `pose_in_camera["orientation_xyzw"]`
- `pose_in_camera["matrix"]`
- `pose_in_camera["source"]`

### Step 3: transformed object pose

Inspect:

- `base_to_object`

If the robot moves in the wrong direction later, this is one of the first places to inspect.

### Step 4: planner result

Inspect:

- `plan_result["candidates"]`
- `selected_candidate`

This shows:

- which candidates are valid
- which ones collide
- which ones are reachable
- which one wins after scoring

### Step 5: execution result

Inspect:

- `execution_result["attached"]`
- `execution_result["released"]`
- `robot.has_attached_object()`

That tells you whether the close/lift/place/release sequence succeeded.

---

## 12. Mapping The Checklist To Code

### `descend`

Implemented in `execute_grasp_sequence()` when the robot moves from `pre_grasp_position` to `grasp_position`.

### `close gripper`

Implemented by `robot.close_gripper()`.

### `lift`

Implemented by the move to `lift_position`.

### `place/release/retreat`

Implemented by moving through `pre_place_position`, `place_position`, `robot.release_object()`, and `retreat_position`.

### `collision filtering`

Implemented in `robot.evaluate_pose_candidate()` and `robot.evaluate_linear_path()` using `getClosestPoints()`.

### `reachability filtering`

Implemented in `evaluate_pose_candidate()` using IK and end-effector error.

### `multi-candidate grasp scoring`

Implemented in `MultiStageGraspPlanner.plan()`.

### `depth input`

Implemented through `FixedCamera.capture()`.

### `mask and filtered-depth input`

Implemented through `FixedCamera.extract_object_observation()`.

### `real FoundationPose integration`

Implemented through `FoundationPoseEstimator` plus `--pose-source foundationpose`.

---

## 13. What Is Complete But Still Simplified

It is important to separate “functionally complete for a demo” from “production-grade”.

The following are complete for this demo, but simplified:

- lift uses a fixed attachment constraint by default after grasp
- attachment can also run in contact-only or no-attachment mode
- collision checking samples waypoint segments but is not continuous swept-volume checking
- reachability filtering is IK-based
- scoring is heuristic
- FoundationPose integration is adapter-based rather than bundled with a full inference stack

This is still the right tradeoff for a minimum runnable system.

---

## 14. Good Next Upgrades

If you want to keep improving the project, a good order is:

1. add failure recovery and re-planning after missed grasps
2. replace sampled waypoint checks with continuous collision checking
3. add a real global planner for cluttered scenes
4. add richer grasp candidate families
5. connect a real FoundationPose backend
6. replace fixed attachment with a more realistic grasp/contact model

---

## 15. Final Summary

The main value of the current repository is:

> it clearly defines what the perception module outputs, how transforms are composed, how candidates are filtered, and how the robot executes the selected grasp.

That gives you a strong base for future upgrades, whether you want to plug in a real FoundationPose system, add a real camera, or make the planner more advanced.
