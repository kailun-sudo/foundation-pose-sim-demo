import math
import time
from typing import Dict, List, Sequence

import numpy as np
import pybullet as p

from utils.transform import euler_to_quaternion


ROBOT_URDF = "franka_panda/panda.urdf"
ARM_JOINT_NAMES = tuple(f"panda_joint{index}" for index in range(1, 8))
GRIPPER_JOINT_NAMES = ("panda_finger_joint1", "panda_finger_joint2")
END_EFFECTOR_LINK_CANDIDATES = ("panda_grasptarget", "panda_hand", "panda_link8")
GRASP_LINK_CANDIDATES = ("panda_hand", "panda_grasptarget", "panda_link8")

DEFAULT_HOME_JOINTS = (0.0, -0.45, 0.0, -2.15, 0.0, 1.75, 0.8)
DEFAULT_OPEN_FINGER_POSITION = 0.04
DEFAULT_CLOSED_FINGER_POSITION = 0.0
DEFAULT_POSITION_TOLERANCE = 0.015
DEFAULT_COLLISION_DISTANCE = 0.03
DEFAULT_PATH_STEP_DISTANCE = 0.035
ATTACHMENT_MODES = ("constraint", "contact", "none")


def top_down_quaternion(yaw: float = 0.0) -> np.ndarray:
    """Quaternion for a top-down grasp with configurable yaw around the z-axis."""
    return euler_to_quaternion(math.pi, 0.0, yaw + math.pi / 2.0)


class SimpleRobotArm:
    """Franka Panda wrapper with gripper control and lightweight grasp utilities."""

    def __init__(
        self,
        client_id: int,
        base_position: Sequence[float] = (0.0, 0.0, 0.0),
        base_orientation: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        use_fixed_base: bool = True,
    ):
        self.client_id = client_id
        self.robot_id = p.loadURDF(
            ROBOT_URDF,
            basePosition=base_position,
            baseOrientation=base_orientation,
            useFixedBase=use_fixed_base,
            flags=p.URDF_USE_SELF_COLLISION,
            physicsClientId=self.client_id,
        )

        self.arm_joint_indices: List[int] = []
        self.gripper_joint_indices: List[int] = []
        self.home_joint_positions = list(DEFAULT_HOME_JOINTS)
        self.end_effector_link_index = -1
        self.grasp_link_index = -1
        self.lower_limits: List[float] = []
        self.upper_limits: List[float] = []
        self.joint_ranges: List[float] = []
        self.rest_poses: List[float] = []
        self.max_forces: List[float] = []
        self.gripper_max_forces: List[float] = []
        self._attached_constraint_id: int | None = None
        self._attached_object_id: int | None = None

        self._cache_joint_metadata()
        self.reset_home()
        self.open_gripper(steps=1)

    def _cache_joint_metadata(self) -> None:
        joint_name_to_index: Dict[str, int] = {}
        link_name_to_index: Dict[str, int] = {}
        joint_info_map: Dict[int, tuple] = {}
        joint_count = p.getNumJoints(self.robot_id, physicsClientId=self.client_id)

        for joint_index in range(joint_count):
            joint_info = p.getJointInfo(
                self.robot_id,
                joint_index,
                physicsClientId=self.client_id,
            )
            joint_name = joint_info[1].decode("utf-8")
            link_name = joint_info[12].decode("utf-8")
            joint_name_to_index[joint_name] = joint_index
            link_name_to_index[link_name] = joint_index
            joint_info_map[joint_index] = joint_info

        try:
            self.arm_joint_indices = [joint_name_to_index[name] for name in ARM_JOINT_NAMES]
            self.gripper_joint_indices = [
                joint_name_to_index[name] for name in GRIPPER_JOINT_NAMES
            ]
        except KeyError as exc:
            raise RuntimeError(f"Expected Panda joint not found: {exc}") from exc

        if len(self.home_joint_positions) != len(self.arm_joint_indices):
            raise RuntimeError("Home joint configuration does not match robot joint count.")

        for joint_index in self.arm_joint_indices:
            joint_info = joint_info_map[joint_index]
            lower_limit = float(joint_info[8])
            upper_limit = float(joint_info[9])
            max_force = float(joint_info[10]) if joint_info[10] > 0 else 200.0
            self.lower_limits.append(lower_limit)
            self.upper_limits.append(upper_limit)
            self.joint_ranges.append(upper_limit - lower_limit)
            self.max_forces.append(max_force)

        for joint_index in self.gripper_joint_indices:
            joint_info = joint_info_map[joint_index]
            max_force = float(joint_info[10]) if joint_info[10] > 0 else 40.0
            self.gripper_max_forces.append(max_force)

        self.rest_poses = list(self.home_joint_positions)
        self.end_effector_link_index = self._resolve_link_index(
            link_name_to_index,
            END_EFFECTOR_LINK_CANDIDATES,
        )
        self.grasp_link_index = self._resolve_link_index(
            link_name_to_index,
            GRASP_LINK_CANDIDATES,
        )

    def _resolve_link_index(
        self,
        link_name_to_index: Dict[str, int],
        candidates: Sequence[str],
    ) -> int:
        for link_name in candidates:
            if link_name in link_name_to_index:
                return link_name_to_index[link_name]
        raise RuntimeError(f"None of the link candidates were found: {candidates}")

    def get_joint_info(self) -> List[Dict[str, object]]:
        joint_info_list: List[Dict[str, object]] = []
        for joint_index in [*self.arm_joint_indices, *self.gripper_joint_indices]:
            info = p.getJointInfo(
                self.robot_id,
                joint_index,
                physicsClientId=self.client_id,
            )
            joint_info_list.append(
                {
                    "joint_index": joint_index,
                    "joint_name": info[1].decode("utf-8"),
                    "link_name": info[12].decode("utf-8"),
                    "lower_limit": float(info[8]),
                    "upper_limit": float(info[9]),
                    "max_force": float(info[10]),
                    "max_velocity": float(info[11]),
                }
            )
        return joint_info_list

    def get_arm_joint_positions(self) -> List[float]:
        return [
            p.getJointState(self.robot_id, joint_index, physicsClientId=self.client_id)[0]
            for joint_index in self.arm_joint_indices
        ]

    def get_joint_states_snapshot(self) -> Dict[str, List[float]]:
        return {
            "arm": self.get_arm_joint_positions(),
            "gripper": [
                p.getJointState(
                    self.robot_id,
                    joint_index,
                    physicsClientId=self.client_id,
                )[0]
                for joint_index in self.gripper_joint_indices
            ],
        }

    def restore_joint_states(self, snapshot: Dict[str, List[float]]) -> None:
        for joint_index, position in zip(self.arm_joint_indices, snapshot["arm"]):
            p.resetJointState(
                self.robot_id,
                joint_index,
                targetValue=position,
                physicsClientId=self.client_id,
            )
        for joint_index, position in zip(self.gripper_joint_indices, snapshot["gripper"]):
            p.resetJointState(
                self.robot_id,
                joint_index,
                targetValue=position,
                physicsClientId=self.client_id,
            )

    def reset_home(self) -> None:
        for joint_index, home_position in zip(
            self.arm_joint_indices,
            self.home_joint_positions,
        ):
            p.resetJointState(
                self.robot_id,
                joint_index,
                targetValue=home_position,
                physicsClientId=self.client_id,
            )

    def move_to_home(self, steps: int = 120) -> None:
        self.open_gripper(steps=1)
        self._set_arm_joint_targets(self.home_joint_positions)
        self.step(num_steps=steps)

    def get_end_effector_pose(self) -> Dict[str, np.ndarray]:
        link_state = p.getLinkState(
            self.robot_id,
            self.end_effector_link_index,
            computeForwardKinematics=True,
            physicsClientId=self.client_id,
        )
        return {
            "position": np.asarray(link_state[4], dtype=float),
            "orientation_xyzw": np.asarray(link_state[5], dtype=float),
        }

    def open_gripper(self, steps: int = 120) -> None:
        self._set_gripper_target(DEFAULT_OPEN_FINGER_POSITION)
        self.step(num_steps=steps)

    def close_gripper(
        self,
        target_object_id: int | None = None,
        steps: int = 160,
        attach_threshold: float = 0.06,
        attachment_mode: str = "constraint",
    ) -> bool:
        if attachment_mode not in ATTACHMENT_MODES:
            raise ValueError(f"attachment_mode must be one of {ATTACHMENT_MODES}.")

        self._set_gripper_target(DEFAULT_CLOSED_FINGER_POSITION)
        self.step(num_steps=steps)

        if target_object_id is None or attachment_mode == "none":
            return False

        has_contact = self._has_gripper_contact(target_object_id)
        if attachment_mode == "contact":
            return has_contact

        if has_contact or self._is_close_to_grasp_link(target_object_id, attach_threshold):
            self.attach_object(target_object_id)
            return True
        return False

    def attach_object(self, object_id: int) -> None:
        if self._attached_object_id == object_id:
            return

        self.detach_object()

        grasp_state = p.getLinkState(
            self.robot_id,
            self.grasp_link_index,
            computeForwardKinematics=True,
            physicsClientId=self.client_id,
        )
        grasp_position = grasp_state[4]
        grasp_orientation = grasp_state[5]
        object_position, object_orientation = p.getBasePositionAndOrientation(
            object_id,
            physicsClientId=self.client_id,
        )
        inv_position, inv_orientation = p.invertTransform(
            grasp_position,
            grasp_orientation,
        )
        parent_frame_position, parent_frame_orientation = p.multiplyTransforms(
            inv_position,
            inv_orientation,
            object_position,
            object_orientation,
        )

        self._attached_constraint_id = p.createConstraint(
            parentBodyUniqueId=self.robot_id,
            parentLinkIndex=self.grasp_link_index,
            childBodyUniqueId=object_id,
            childLinkIndex=-1,
            jointType=p.JOINT_FIXED,
            jointAxis=(0.0, 0.0, 0.0),
            parentFramePosition=parent_frame_position,
            childFramePosition=(0.0, 0.0, 0.0),
            parentFrameOrientation=parent_frame_orientation,
            childFrameOrientation=(0.0, 0.0, 0.0, 1.0),
            physicsClientId=self.client_id,
        )
        self._attached_object_id = object_id

    def detach_object(self) -> None:
        if self._attached_constraint_id is not None:
            p.removeConstraint(self._attached_constraint_id, physicsClientId=self.client_id)
            self._attached_constraint_id = None
            self._attached_object_id = None

    def has_attached_object(self) -> bool:
        return self._attached_constraint_id is not None

    def release_object(self, steps: int = 120, settle_steps: int = 40) -> None:
        self.open_gripper(steps=steps)
        self.detach_object()
        self.step(num_steps=settle_steps)

    def move_to_position(self, target_position: Sequence[float], steps: int = 240) -> None:
        self.move_to_pose(
            target_position=target_position,
            target_orientation=top_down_quaternion(),
            steps=steps,
        )

    def solve_ik(
        self,
        target_position: Sequence[float],
        target_orientation: Sequence[float] | None = None,
    ) -> List[float]:
        if target_orientation is None:
            target_orientation = top_down_quaternion()

        joint_targets = p.calculateInverseKinematics(
            bodyUniqueId=self.robot_id,
            endEffectorLinkIndex=self.end_effector_link_index,
            targetPosition=target_position,
            targetOrientation=target_orientation,
            lowerLimits=self.lower_limits,
            upperLimits=self.upper_limits,
            jointRanges=self.joint_ranges,
            restPoses=self.get_arm_joint_positions(),
            maxNumIterations=200,
            residualThreshold=1e-4,
            physicsClientId=self.client_id,
        )
        return list(joint_targets[: len(self.arm_joint_indices)])

    def evaluate_pose_candidate(
        self,
        target_position: Sequence[float],
        target_orientation: Sequence[float],
        obstacle_ids: Sequence[int],
        allow_contact_ids: Sequence[int] = (),
        collision_distance: float = DEFAULT_COLLISION_DISTANCE,
        position_tolerance: float = DEFAULT_POSITION_TOLERANCE,
    ) -> Dict[str, object]:
        snapshot = self.get_joint_states_snapshot()
        joint_targets = self.solve_ik(target_position, target_orientation)

        for joint_index, joint_target in zip(self.arm_joint_indices, joint_targets):
            p.resetJointState(
                self.robot_id,
                joint_index,
                targetValue=joint_target,
                physicsClientId=self.client_id,
            )
        for joint_index in self.gripper_joint_indices:
            p.resetJointState(
                self.robot_id,
                joint_index,
                targetValue=DEFAULT_OPEN_FINGER_POSITION,
                physicsClientId=self.client_id,
            )

        ee_pose = self.get_end_effector_pose()
        position_error = float(
            np.linalg.norm(ee_pose["position"] - np.asarray(target_position, dtype=float))
        )
        reachable = position_error <= position_tolerance

        minimum_clearance = collision_distance
        collision_free = True

        for obstacle_id in obstacle_ids:
            if obstacle_id in allow_contact_ids:
                continue

            closest_points = p.getClosestPoints(
                self.robot_id,
                obstacle_id,
                distance=collision_distance,
                physicsClientId=self.client_id,
            )
            if closest_points:
                clearance = min(float(point[8]) for point in closest_points)
                minimum_clearance = min(minimum_clearance, clearance)
                if clearance < 0.002:
                    collision_free = False

        self.restore_joint_states(snapshot)

        return {
            "reachable": reachable,
            "collision_free": collision_free,
            "position_error": position_error,
            "clearance": float(minimum_clearance),
            "joint_targets": joint_targets,
        }

    def evaluate_linear_path(
        self,
        start_position: Sequence[float],
        target_position: Sequence[float],
        target_orientation: Sequence[float],
        obstacle_ids: Sequence[int],
        allow_contact_ids: Sequence[int] = (),
        sample_count: int = 5,
        collision_distance: float = DEFAULT_COLLISION_DISTANCE,
        position_tolerance: float = DEFAULT_POSITION_TOLERANCE,
    ) -> Dict[str, object]:
        start = np.asarray(start_position, dtype=float)
        target = np.asarray(target_position, dtype=float)
        sample_count = max(1, int(sample_count))
        reachable = True
        collision_free = True
        minimum_clearance = collision_distance
        max_position_error = 0.0
        position_errors: list[float] = []
        clearances: list[float] = []

        for sample_index in range(1, sample_count + 1):
            alpha = sample_index / float(sample_count)
            waypoint_position = (1.0 - alpha) * start + alpha * target
            result = self.evaluate_pose_candidate(
                waypoint_position,
                target_orientation,
                obstacle_ids=obstacle_ids,
                allow_contact_ids=allow_contact_ids,
                collision_distance=collision_distance,
                position_tolerance=position_tolerance,
            )
            reachable = reachable and bool(result["reachable"])
            collision_free = collision_free and bool(result["collision_free"])
            minimum_clearance = min(minimum_clearance, float(result["clearance"]))
            max_position_error = max(max_position_error, float(result["position_error"]))
            position_errors.append(float(result["position_error"]))
            clearances.append(float(result["clearance"]))

        return {
            "reachable": reachable,
            "collision_free": collision_free,
            "clearance": float(minimum_clearance),
            "max_position_error": float(max_position_error),
            "position_errors": position_errors,
            "clearances": clearances,
            "sample_count": sample_count,
        }

    def move_to_pose(
        self,
        target_position: Sequence[float],
        target_orientation: Sequence[float] | None = None,
        steps: int = 240,
        position_tolerance: float = DEFAULT_POSITION_TOLERANCE,
    ) -> None:
        if target_orientation is None:
            target_orientation = top_down_quaternion()

        joint_targets = self.solve_ik(target_position, target_orientation)
        for _ in range(steps):
            self._set_arm_joint_targets(joint_targets)
            self.step(num_steps=1)
            ee_position = self.get_end_effector_pose()["position"]
            if np.linalg.norm(ee_position - np.asarray(target_position, dtype=float)) < position_tolerance:
                break

    def move_linear_to_pose(
        self,
        target_position: Sequence[float],
        target_orientation: Sequence[float] | None = None,
        steps: int = 240,
        max_step_distance: float = DEFAULT_PATH_STEP_DISTANCE,
    ) -> None:
        if target_orientation is None:
            target_orientation = top_down_quaternion()

        start_position = self.get_end_effector_pose()["position"]
        target_position_array = np.asarray(target_position, dtype=float)
        distance = float(np.linalg.norm(target_position_array - start_position))
        waypoint_count = max(1, int(math.ceil(distance / max_step_distance)))
        steps_per_waypoint = max(4, int(math.ceil(steps / waypoint_count)))

        for waypoint_index in range(1, waypoint_count + 1):
            alpha = waypoint_index / float(waypoint_count)
            waypoint_position = (1.0 - alpha) * start_position + alpha * target_position_array
            self.move_to_pose(
                target_position=waypoint_position,
                target_orientation=target_orientation,
                steps=steps_per_waypoint,
            )

    def _set_arm_joint_targets(self, joint_targets: Sequence[float]) -> None:
        p.setJointMotorControlArray(
            bodyUniqueId=self.robot_id,
            jointIndices=self.arm_joint_indices,
            controlMode=p.POSITION_CONTROL,
            targetPositions=list(joint_targets),
            forces=self.max_forces,
            positionGains=[0.08] * len(self.arm_joint_indices),
            velocityGains=[1.0] * len(self.arm_joint_indices),
            physicsClientId=self.client_id,
        )

    def _set_gripper_target(self, finger_position: float) -> None:
        p.setJointMotorControlArray(
            bodyUniqueId=self.robot_id,
            jointIndices=self.gripper_joint_indices,
            controlMode=p.POSITION_CONTROL,
            targetPositions=[finger_position] * len(self.gripper_joint_indices),
            forces=self.gripper_max_forces,
            positionGains=[0.2] * len(self.gripper_joint_indices),
            velocityGains=[1.0] * len(self.gripper_joint_indices),
            physicsClientId=self.client_id,
        )

    def _has_gripper_contact(self, target_object_id: int) -> bool:
        for link_index in (*self.gripper_joint_indices, self.grasp_link_index):
            contact_points = p.getContactPoints(
                bodyA=self.robot_id,
                bodyB=target_object_id,
                linkIndexA=link_index,
                physicsClientId=self.client_id,
            )
            if contact_points:
                return True
        return False

    def _is_close_to_grasp_link(self, target_object_id: int, attach_threshold: float) -> bool:
        closest_points = p.getClosestPoints(
            self.robot_id,
            target_object_id,
            distance=attach_threshold,
            linkIndexA=self.grasp_link_index,
            physicsClientId=self.client_id,
        )
        if closest_points:
            return True

        grasp_pose = self.get_end_effector_pose()
        object_position, _ = p.getBasePositionAndOrientation(
            target_object_id,
            physicsClientId=self.client_id,
        )
        return (
            np.linalg.norm(
                grasp_pose["position"] - np.asarray(object_position, dtype=float)
            )
            < attach_threshold
        )

    def step(self, num_steps: int = 1, sleep: bool = False) -> None:
        for _ in range(num_steps):
            p.stepSimulation(physicsClientId=self.client_id)
            if sleep:
                time.sleep(1.0 / 240.0)
