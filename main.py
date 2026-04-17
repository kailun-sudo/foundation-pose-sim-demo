import argparse
import math
from typing import Dict

import numpy as np
import pybullet as p

from perception.pose_estimator import (
    FoundationPoseEstimator,
    GTPoseEstimator,
    PoseEstimatorBase,
)
from planning.grasp_planner import MultiStageGraspPlanner
from sim.camera import FixedCamera
from sim.env import SimulationEnv
from sim.objects import SceneObjects
from sim.robot import SimpleRobotArm
from utils.transform import compose_transforms, matrix_to_pose


DEFAULT_SIM_STEPS = 1200
DEFAULT_SETTLE_STEPS = 240
DEFAULT_MOVE_STEPS = 240
AXIS_LENGTH = 0.08
OBJECT_NAME = "cube_small"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Pre-grasp perception and simplified grasp execution demo using PyBullet."
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run without GUI. Useful for remote or CI environments.",
    )
    parser.add_argument(
        "--sim-steps",
        type=int,
        default=DEFAULT_SIM_STEPS,
        help="Number of simulation steps to keep the scene running after setup.",
    )
    parser.add_argument(
        "--settle-steps",
        type=int,
        default=DEFAULT_SETTLE_STEPS,
        help="Number of steps to settle the scene before capturing the image.",
    )
    parser.add_argument(
        "--move-steps",
        type=int,
        default=DEFAULT_MOVE_STEPS,
        help="Maximum control steps used for each arm motion stage.",
    )
    parser.add_argument(
        "--pose-source",
        choices=("gt", "foundationpose"),
        default="gt",
        help="Choose whether to use PyBullet GT pose or a FoundationPose backend.",
    )
    parser.add_argument(
        "--foundationpose-backend",
        default=None,
        help="Importable Python module path that exposes a FoundationPose adapter.",
    )
    return parser.parse_args()


def draw_pose_axes(
    client_id: int,
    transform: np.ndarray,
    axis_length: float = AXIS_LENGTH,
    life_time: float = 0.0,
) -> None:
    origin = transform[:3, 3]
    rotation = transform[:3, :3]
    colors = (
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
    )

    for axis_index in range(3):
        axis_vector = rotation[:, axis_index] * axis_length
        p.addUserDebugLine(
            lineFromXYZ=origin.tolist(),
            lineToXYZ=(origin + axis_vector).tolist(),
            lineColorRGB=colors[axis_index],
            lineWidth=3.0,
            lifeTime=life_time,
            physicsClientId=client_id,
        )


def format_pose_for_log(position: np.ndarray, orientation_xyzw: np.ndarray) -> str:
    pos_text = np.array2string(position, precision=3, suppress_small=True)
    quat_text = np.array2string(orientation_xyzw, precision=3, suppress_small=True)
    return f"position={pos_text}, quaternion_xyzw={quat_text}"


def build_pose_estimator(args: argparse.Namespace, client_id: int) -> PoseEstimatorBase:
    if args.pose_source == "foundationpose":
        return FoundationPoseEstimator(args.foundationpose_backend)
    return GTPoseEstimator(client_id=client_id)


def log_candidate_scores(candidates: list[Dict[str, object]], top_k: int = 4) -> None:
    for candidate in candidates[:top_k]:
        print(
            "[INFO] Candidate",
            candidate["id"],
            f"yaw={candidate['yaw']:.2f}",
            f"score={candidate['score']:.2f}",
            f"valid={candidate['valid']}",
            f"pre_reachable={candidate['pre_grasp_eval']['reachable']}",
            f"grasp_reachable={candidate['grasp_eval']['reachable']}",
            f"lift_reachable={candidate['lift_eval']['reachable']}",
            f"min_clearance={min(candidate['pre_grasp_eval']['clearance'], candidate['grasp_eval']['clearance'], candidate['lift_eval']['clearance']):.3f}",
        )


def execute_grasp_sequence(
    robot: SimpleRobotArm,
    selected_candidate: Dict[str, object],
    target_object_id: int,
    move_steps: int,
) -> Dict[str, object]:
    robot.open_gripper(steps=100)

    robot.move_to_pose(
        target_position=selected_candidate["pre_grasp_position"],
        target_orientation=selected_candidate["orientation_xyzw"],
        steps=move_steps,
    )
    robot.move_to_pose(
        target_position=selected_candidate["grasp_position"],
        target_orientation=selected_candidate["orientation_xyzw"],
        steps=move_steps,
    )
    attached = robot.close_gripper(
        target_object_id=target_object_id,
        steps=140,
    )
    robot.move_to_pose(
        target_position=selected_candidate["lift_position"],
        target_orientation=selected_candidate["orientation_xyzw"],
        steps=move_steps,
    )

    return {
        "attached": attached,
        "has_attached_object": robot.has_attached_object(),
    }


def run_pipeline(
    env: SimulationEnv,
    robot: SimpleRobotArm,
    camera: FixedCamera,
    estimator: PoseEstimatorBase,
    planner: MultiStageGraspPlanner,
    target_object_id: int,
    table_id: int,
    object_name: str,
    move_steps: int,
) -> Dict[str, object]:
    observation, camera_info = camera.capture()
    base_to_camera = camera_info["base_T_camera"]

    pose_in_camera = estimator.estimate(
        rgb_image=observation["rgb"],
        depth_image=observation["depth"],
        object_id=target_object_id,
        base_T_camera=base_to_camera,
        intrinsics=camera_info["intrinsics"],
        metadata={"object_name": object_name},
    )
    camera_to_object = pose_in_camera["matrix"]
    base_to_object = compose_transforms(base_to_camera, camera_to_object)

    plan_result = planner.plan(
        base_T_object=base_to_object,
        robot=robot,
        obstacle_ids=[table_id, target_object_id],
        target_object_id=target_object_id,
    )
    selected_candidate = plan_result["selected"]
    if selected_candidate is None:
        raise RuntimeError("No valid grasp candidate found after reachability/collision scoring.")

    draw_pose_axes(env.client_id, base_to_object, axis_length=AXIS_LENGTH, life_time=0.0)
    draw_pose_axes(
        env.client_id,
        selected_candidate["pre_grasp_matrix"],
        axis_length=AXIS_LENGTH,
        life_time=0.0,
    )
    draw_pose_axes(
        env.client_id,
        selected_candidate["grasp_matrix"],
        axis_length=AXIS_LENGTH,
        life_time=0.0,
    )
    draw_pose_axes(
        env.client_id,
        selected_candidate["lift_matrix"],
        axis_length=AXIS_LENGTH,
        life_time=0.0,
    )

    object_pos, object_quat = matrix_to_pose(base_to_object)
    print("[INFO] Camera intrinsics:", camera_info["intrinsics"])
    print("[INFO] Pose estimator source:", pose_in_camera["source"])
    print("[INFO] Captured RGB shape:", observation["rgb"].shape)
    print("[INFO] Captured depth shape:", observation["depth"].shape)
    print(
        "[INFO] Depth range (m):",
        float(np.min(observation["depth"])),
        "to",
        float(np.max(observation["depth"])),
    )
    print(
        "[INFO] Object pose in camera frame:",
        format_pose_for_log(pose_in_camera["position"], pose_in_camera["orientation_xyzw"]),
    )
    print(
        "[INFO] Object pose in base frame:",
        format_pose_for_log(object_pos, object_quat),
    )
    log_candidate_scores(plan_result["candidates"])
    print(
        "[INFO] Selected candidate:",
        selected_candidate["id"],
        f"yaw={selected_candidate['yaw']:.2f}",
        f"score={selected_candidate['score']:.2f}",
    )

    execution_result = execute_grasp_sequence(
        robot=robot,
        selected_candidate=selected_candidate,
        target_object_id=target_object_id,
        move_steps=move_steps,
    )
    print("[INFO] Object attached after close:", execution_result["attached"])
    print("[INFO] Lift stage complete.")

    return {
        "observation": observation,
        "base_T_camera": base_to_camera,
        "camera_T_object": camera_to_object,
        "base_T_object": base_to_object,
        "selected_candidate": selected_candidate,
        "candidate_scores": plan_result["candidates"],
        "execution_result": execution_result,
    }


def main() -> int:
    args = parse_args()

    env = SimulationEnv(use_gui=not args.headless)
    try:
        robot = SimpleRobotArm(client_id=env.client_id)
        scene_objects = SceneObjects(client_id=env.client_id)
        table_id = scene_objects.load_table()
        cube_id = scene_objects.load_cube(
            position=(0.62, 0.0, 0.03),
            euler=(0.0, 0.0, math.radians(25.0)),
            fixed_base=False,
        )

        camera = FixedCamera(
            client_id=env.client_id,
            eye_position=(1.05, -0.55, 0.72),
            target_position=(0.62, 0.0, 0.02),
            image_width=640,
            image_height=480,
            fov=60.0,
        )

        estimator = build_pose_estimator(args, env.client_id)
        planner = MultiStageGraspPlanner(
            pre_grasp_offset=0.15,
            grasp_offset=0.055,
            lift_offset=0.22,
        )

        robot.move_to_home(steps=160)

        for _ in range(args.settle_steps):
            env.step(sleep=env.use_gui)

        run_pipeline(
            env=env,
            robot=robot,
            camera=camera,
            estimator=estimator,
            planner=planner,
            target_object_id=cube_id,
            table_id=table_id,
            object_name=OBJECT_NAME,
            move_steps=args.move_steps,
        )

        for _ in range(args.sim_steps):
            env.step(sleep=env.use_gui)

        return 0
    finally:
        env.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
