# fp_sim Introduction

`fp_sim` is a compact robot grasp perception and execution demo built with Python and PyBullet.

Its purpose is to show a clean end-to-end loop that starts from simulated sensing and ends with a simplified grasp execution sequence. The current version focuses on being easy to run, easy to read, and easy to extend.

## What It Demonstrates

The current system runs the following pipeline:

`RGB-D input -> object pose acquisition -> coordinate transform -> multi-candidate grasp generation -> reachability/trajectory collision filtering -> pre-grasp -> descend -> close gripper -> lift -> place -> release -> retreat`

This means the repository already covers three important layers of a robotic manipulation stack:

- Perception
- Planning
- Execution

## Core Components

The project includes:

- A PyBullet simulation environment
- A fixed RGB-D camera
- A Franka Panda robot with gripper
- A tabletop scene with a target cube
- A unified pose-estimation interface
- Mask, bounding-box, and filtered-depth products for the target object
- A multi-candidate grasp/place planner
- Lightweight reachability and sampled waypoint collision checks
- A staged execution sequence for grasping, placing, releasing, and retreating

## Why The Project Is Structured This Way

The design goal is not maximum realism in the first iteration. The goal is to define the interfaces between modules clearly:

- What the perception module outputs
- How coordinate transforms are handled
- What the planner consumes
- How the robot executes the selected grasp

That makes it much easier to replace simulated GT pose with a real 6D pose estimator later.

## Pose Sources

The repository supports two pose-estimation paths:

- `GT pose` from PyBullet, used as the default stable baseline
- `FoundationPose backend adapter`, which lets you plug in a real estimator without rewriting the main pipeline

## Current Scope

This is a runnable demo, not a full production grasping stack.

What is already included:

- RGB-D sensing
- Pose estimation interface
- Explicit frame transforms
- Multi-candidate grasp generation
- Reachability and collision filtering
- Candidate scoring
- Pre-grasp, descend, close, lift, place, release, and retreat

What is still simplified:

- Lift stability defaults to a fixed attachment constraint after grasp, with contact-only and no-attachment modes available
- Collision checks sample waypoint segments, but are not continuous swept-volume checks or global path planning
- Only top-down grasp candidates are used
- There is no recovery or re-planning pipeline after failed execution

## Where To Read Next

If you want the full project tutorial and code walkthrough, read:

- [TUTORIAL_EN.md](TUTORIAL_EN.md)
