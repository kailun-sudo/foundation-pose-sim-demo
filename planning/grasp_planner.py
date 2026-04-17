import math
from typing import Dict, Sequence

import numpy as np

from sim.robot import top_down_quaternion
from utils.transform import pose_to_matrix


DEFAULT_YAW_CANDIDATES = (
    0.0,
    math.pi / 2.0,
    math.pi,
    3.0 * math.pi / 2.0,
)


class MultiStageGraspPlanner:
    """Plan pre-grasp, descend, close, and lift using multiple scored candidates."""

    def __init__(
        self,
        pre_grasp_offset: float = 0.18,
        grasp_offset: float = 0.055,
        lift_offset: float = 0.22,
        yaw_candidates: Sequence[float] = DEFAULT_YAW_CANDIDATES,
    ):
        self.pre_grasp_offset = pre_grasp_offset
        self.grasp_offset = grasp_offset
        self.lift_offset = lift_offset
        self.yaw_candidates = tuple(yaw_candidates)

    def generate_candidates(self, base_T_object: np.ndarray) -> list[Dict[str, object]]:
        object_position = np.asarray(base_T_object[:3, 3], dtype=float)
        candidates: list[Dict[str, object]] = []

        for candidate_index, yaw in enumerate(self.yaw_candidates):
            orientation_xyzw = top_down_quaternion(yaw)
            grasp_position = object_position + np.array([0.0, 0.0, self.grasp_offset], dtype=float)
            pre_grasp_position = grasp_position + np.array(
                [0.0, 0.0, self.pre_grasp_offset],
                dtype=float,
            )
            lift_position = object_position + np.array([0.0, 0.0, self.lift_offset], dtype=float)

            candidates.append(
                {
                    "id": candidate_index,
                    "yaw": yaw,
                    "orientation_xyzw": orientation_xyzw,
                    "pre_grasp_position": pre_grasp_position,
                    "grasp_position": grasp_position,
                    "lift_position": lift_position,
                    "pre_grasp_matrix": pose_to_matrix(pre_grasp_position, orientation_xyzw),
                    "grasp_matrix": pose_to_matrix(grasp_position, orientation_xyzw),
                    "lift_matrix": pose_to_matrix(lift_position, orientation_xyzw),
                }
            )

        return candidates

    def plan(
        self,
        base_T_object: np.ndarray,
        robot,
        obstacle_ids: Sequence[int],
        target_object_id: int,
    ) -> Dict[str, object]:
        scored_candidates: list[Dict[str, object]] = []

        for candidate in self.generate_candidates(base_T_object):
            pre_grasp_eval = robot.evaluate_pose_candidate(
                candidate["pre_grasp_position"],
                candidate["orientation_xyzw"],
                obstacle_ids=obstacle_ids,
                allow_contact_ids=(),
            )
            grasp_eval = robot.evaluate_pose_candidate(
                candidate["grasp_position"],
                candidate["orientation_xyzw"],
                obstacle_ids=obstacle_ids,
                allow_contact_ids=(target_object_id,),
            )
            lift_eval = robot.evaluate_pose_candidate(
                candidate["lift_position"],
                candidate["orientation_xyzw"],
                obstacle_ids=obstacle_ids,
                allow_contact_ids=(target_object_id,),
            )

            valid = (
                pre_grasp_eval["reachable"]
                and pre_grasp_eval["collision_free"]
                and grasp_eval["reachable"]
                and grasp_eval["collision_free"]
                and lift_eval["reachable"]
                and lift_eval["collision_free"]
            )

            clearance_term = 40.0 * min(
                pre_grasp_eval["clearance"],
                grasp_eval["clearance"],
                lift_eval["clearance"],
            )
            reachability_term = 20.0 * sum(
                int(result["reachable"])
                for result in (pre_grasp_eval, grasp_eval, lift_eval)
            )
            collision_term = 15.0 * sum(
                int(result["collision_free"])
                for result in (pre_grasp_eval, grasp_eval, lift_eval)
            )
            error_penalty = 300.0 * (
                pre_grasp_eval["position_error"]
                + grasp_eval["position_error"]
                + lift_eval["position_error"]
            )
            yaw_preference = -2.0 * abs(float(candidate["yaw"]))

            score = clearance_term + reachability_term + collision_term - error_penalty + yaw_preference
            if valid:
                score += 100.0

            scored_candidates.append(
                {
                    **candidate,
                    "score": float(score),
                    "valid": valid,
                    "pre_grasp_eval": pre_grasp_eval,
                    "grasp_eval": grasp_eval,
                    "lift_eval": lift_eval,
                }
            )

        scored_candidates.sort(key=lambda item: item["score"], reverse=True)
        selected = next((candidate for candidate in scored_candidates if candidate["valid"]), None)

        return {
            "selected": selected,
            "candidates": scored_candidates,
            "strategy": "top_down_multi_candidate_with_collision_and_reachability_scoring",
        }
