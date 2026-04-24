import math
from typing import Dict, Sequence

import numpy as np

from sim.robot import top_down_quaternion
from utils.transform import pose_to_matrix


DEFAULT_YAW_CANDIDATES = tuple(index * math.pi / 4.0 for index in range(8))
DEFAULT_LATERAL_OFFSETS = (0.0, -0.012, 0.012)


class MultiStageGraspPlanner:
    """Plan grasp, lift, place, and retreat using scored trajectory candidates."""

    def __init__(
        self,
        pre_grasp_offset: float = 0.18,
        grasp_offset: float = 0.055,
        lift_offset: float = 0.22,
        place_offset: Sequence[float] = (0.0, -0.24, 0.0),
        yaw_candidates: Sequence[float] = DEFAULT_YAW_CANDIDATES,
        lateral_offsets: Sequence[float] = DEFAULT_LATERAL_OFFSETS,
        trajectory_sample_count: int = 4,
    ):
        self.pre_grasp_offset = pre_grasp_offset
        self.grasp_offset = grasp_offset
        self.lift_offset = lift_offset
        self.place_offset = np.asarray(place_offset, dtype=float)
        self.yaw_candidates = tuple(yaw_candidates)
        self.lateral_offsets = tuple(lateral_offsets)
        self.trajectory_sample_count = trajectory_sample_count

    def generate_candidates(self, base_T_object: np.ndarray) -> list[Dict[str, object]]:
        object_position = np.asarray(base_T_object[:3, 3], dtype=float)
        candidates: list[Dict[str, object]] = []
        candidate_index = 0

        for yaw in self.yaw_candidates:
            orientation_xyzw = top_down_quaternion(yaw)
            lateral_axis = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=float)

            for lateral_offset in self.lateral_offsets:
                lateral_translation = lateral_axis * lateral_offset
                grasp_xy_position = object_position + lateral_translation
                grasp_position = grasp_xy_position + np.array(
                    [0.0, 0.0, self.grasp_offset],
                    dtype=float,
                )
                pre_grasp_position = grasp_position + np.array(
                    [0.0, 0.0, self.pre_grasp_offset],
                    dtype=float,
                )
                lift_position = grasp_xy_position + np.array(
                    [0.0, 0.0, self.lift_offset],
                    dtype=float,
                )
                place_base_position = object_position + self.place_offset + lateral_translation
                place_position = place_base_position + np.array(
                    [0.0, 0.0, self.grasp_offset],
                    dtype=float,
                )
                pre_place_position = place_position + np.array(
                    [0.0, 0.0, self.pre_grasp_offset],
                    dtype=float,
                )
                retreat_position = pre_place_position.copy()

                candidates.append(
                    {
                        "id": candidate_index,
                        "yaw": yaw,
                        "lateral_offset": float(lateral_offset),
                        "orientation_xyzw": orientation_xyzw,
                        "pre_grasp_position": pre_grasp_position,
                        "grasp_position": grasp_position,
                        "lift_position": lift_position,
                        "pre_place_position": pre_place_position,
                        "place_position": place_position,
                        "retreat_position": retreat_position,
                        "pre_grasp_matrix": pose_to_matrix(pre_grasp_position, orientation_xyzw),
                        "grasp_matrix": pose_to_matrix(grasp_position, orientation_xyzw),
                        "lift_matrix": pose_to_matrix(lift_position, orientation_xyzw),
                        "pre_place_matrix": pose_to_matrix(pre_place_position, orientation_xyzw),
                        "place_matrix": pose_to_matrix(place_position, orientation_xyzw),
                        "retreat_matrix": pose_to_matrix(retreat_position, orientation_xyzw),
                    }
                )
                candidate_index += 1

        return candidates

    def plan(
        self,
        base_T_object: np.ndarray,
        robot,
        obstacle_ids: Sequence[int],
        target_object_id: int,
    ) -> Dict[str, object]:
        scored_candidates: list[Dict[str, object]] = []
        current_position = robot.get_end_effector_pose()["position"]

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
            pre_place_eval = robot.evaluate_pose_candidate(
                candidate["pre_place_position"],
                candidate["orientation_xyzw"],
                obstacle_ids=obstacle_ids,
                allow_contact_ids=(target_object_id,),
            )
            place_eval = robot.evaluate_pose_candidate(
                candidate["place_position"],
                candidate["orientation_xyzw"],
                obstacle_ids=obstacle_ids,
                allow_contact_ids=(target_object_id,),
            )
            retreat_eval = robot.evaluate_pose_candidate(
                candidate["retreat_position"],
                candidate["orientation_xyzw"],
                obstacle_ids=obstacle_ids,
                allow_contact_ids=(target_object_id,),
            )
            pose_evaluations = {
                "pre_grasp": pre_grasp_eval,
                "grasp": grasp_eval,
                "lift": lift_eval,
                "pre_place": pre_place_eval,
                "place": place_eval,
                "retreat": retreat_eval,
            }
            path_evaluations = {
                "approach": robot.evaluate_linear_path(
                    current_position,
                    candidate["pre_grasp_position"],
                    candidate["orientation_xyzw"],
                    obstacle_ids=obstacle_ids,
                    allow_contact_ids=(),
                    sample_count=self.trajectory_sample_count,
                ),
                "descend": robot.evaluate_linear_path(
                    candidate["pre_grasp_position"],
                    candidate["grasp_position"],
                    candidate["orientation_xyzw"],
                    obstacle_ids=obstacle_ids,
                    allow_contact_ids=(target_object_id,),
                    sample_count=self.trajectory_sample_count,
                ),
                "lift": robot.evaluate_linear_path(
                    candidate["grasp_position"],
                    candidate["lift_position"],
                    candidate["orientation_xyzw"],
                    obstacle_ids=obstacle_ids,
                    allow_contact_ids=(target_object_id,),
                    sample_count=self.trajectory_sample_count,
                ),
                "transfer": robot.evaluate_linear_path(
                    candidate["lift_position"],
                    candidate["pre_place_position"],
                    candidate["orientation_xyzw"],
                    obstacle_ids=obstacle_ids,
                    allow_contact_ids=(target_object_id,),
                    sample_count=self.trajectory_sample_count,
                ),
                "place": robot.evaluate_linear_path(
                    candidate["pre_place_position"],
                    candidate["place_position"],
                    candidate["orientation_xyzw"],
                    obstacle_ids=obstacle_ids,
                    allow_contact_ids=(target_object_id,),
                    sample_count=self.trajectory_sample_count,
                ),
                "retreat": robot.evaluate_linear_path(
                    candidate["place_position"],
                    candidate["retreat_position"],
                    candidate["orientation_xyzw"],
                    obstacle_ids=obstacle_ids,
                    allow_contact_ids=(target_object_id,),
                    sample_count=self.trajectory_sample_count,
                ),
            }

            valid = all(
                result["reachable"] and result["collision_free"]
                for result in (*pose_evaluations.values(), *path_evaluations.values())
            )

            clearance_term = 40.0 * min(
                *(result["clearance"] for result in pose_evaluations.values()),
                *(result["clearance"] for result in path_evaluations.values()),
            )
            reachability_term = 8.0 * sum(
                int(result["reachable"])
                for result in (*pose_evaluations.values(), *path_evaluations.values())
            )
            collision_term = 8.0 * sum(
                int(result["collision_free"])
                for result in (*pose_evaluations.values(), *path_evaluations.values())
            )
            pose_error_penalty = 220.0 * sum(
                float(result["position_error"]) for result in pose_evaluations.values()
            )
            path_error_penalty = 120.0 * sum(
                float(result["max_position_error"]) for result in path_evaluations.values()
            )
            yaw_error = abs(((float(candidate["yaw"]) + math.pi) % (2.0 * math.pi)) - math.pi)
            yaw_preference = -0.8 * yaw_error
            offset_penalty = -80.0 * abs(float(candidate["lateral_offset"]))

            score = (
                clearance_term
                + reachability_term
                + collision_term
                - pose_error_penalty
                - path_error_penalty
                + yaw_preference
                + offset_penalty
            )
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
                    "pre_place_eval": pre_place_eval,
                    "place_eval": place_eval,
                    "retreat_eval": retreat_eval,
                    "pose_evaluations": pose_evaluations,
                    "path_evaluations": path_evaluations,
                }
            )

        scored_candidates.sort(key=lambda item: item["score"], reverse=True)
        selected = next((candidate for candidate in scored_candidates if candidate["valid"]), None)

        return {
            "selected": selected,
            "candidates": scored_candidates,
            "strategy": "top_down_multi_offset_with_waypoint_collision_scoring_and_place",
        }
