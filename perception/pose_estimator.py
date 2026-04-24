import importlib
import os
from abc import ABC, abstractmethod
from typing import Dict

import numpy as np
import pybullet as p

from utils.transform import invert_transform, matrix_to_pose, pose_to_matrix


class PoseEstimatorBase(ABC):
    """Base interface for interchangeable 6D pose estimators."""

    @abstractmethod
    def estimate(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray | None,
        object_id: int,
        base_T_camera: np.ndarray,
        intrinsics: Dict[str, float] | None = None,
        metadata: Dict[str, object] | None = None,
    ) -> Dict[str, object]:
        """Estimate object pose in the camera frame."""


class GTPoseEstimator(PoseEstimatorBase):
    """Ground-truth estimator that reads pose directly from PyBullet."""

    def __init__(self, client_id: int):
        self.client_id = client_id

    def estimate(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray | None,
        object_id: int,
        base_T_camera: np.ndarray,
        intrinsics: Dict[str, float] | None = None,
        metadata: Dict[str, object] | None = None,
    ) -> Dict[str, object]:
        del rgb_image
        del depth_image
        del intrinsics
        del metadata

        object_position, object_quaternion = p.getBasePositionAndOrientation(
            object_id,
            physicsClientId=self.client_id,
        )
        base_T_object = pose_to_matrix(object_position, object_quaternion)
        camera_T_object = invert_transform(base_T_camera) @ base_T_object
        position, orientation_xyzw = matrix_to_pose(camera_T_object)

        return {
            "object_id": object_id,
            "frame": "camera",
            "position": position,
            "orientation_xyzw": orientation_xyzw,
            "matrix": camera_T_object,
            "source": "pybullet_gt",
        }


class FoundationPoseEstimator(PoseEstimatorBase):
    """
    Adapter for a real FoundationPose backend.

    Expected backend contract:
    - importable module path
    - expose either `estimate_pose(...)` or `create_estimator()`
    - return one of:
      1. {"matrix": camera_T_object, "frame": "camera"}
      2. {"position": ..., "orientation_xyzw": ..., "frame": "camera"}
      3. {"camera_T_object": ...}
      4. {"base_T_object": ...} or {"matrix": ..., "frame": "base"}
    """

    def __init__(self, backend_module: str | None = None):
        module_name = backend_module or os.getenv("FOUNDATIONPOSE_BACKEND")
        if not module_name:
            raise ValueError(
                "FoundationPose backend module is required. "
                "Pass --foundationpose-backend or set FOUNDATIONPOSE_BACKEND."
            )

        self.backend_module_name = module_name
        self.backend_module = importlib.import_module(module_name)
        self.backend = self._build_backend()

    def _build_backend(self) -> object:
        if hasattr(self.backend_module, "create_estimator"):
            return self.backend_module.create_estimator()
        return self.backend_module

    def estimate(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray | None,
        object_id: int,
        base_T_camera: np.ndarray,
        intrinsics: Dict[str, float] | None = None,
        metadata: Dict[str, object] | None = None,
    ) -> Dict[str, object]:
        if depth_image is None:
            raise ValueError("FoundationPoseEstimator requires depth input.")
        if intrinsics is None:
            raise ValueError("FoundationPoseEstimator requires camera intrinsics.")

        metadata = metadata or {}
        request = {
            "rgb_image": rgb_image,
            "depth_image": depth_image,
            "intrinsics": intrinsics,
            "object_name": metadata.get("object_name"),
            "object_id": object_id,
            "object_mask": metadata.get("object_mask"),
            "object_bbox": metadata.get("object_bbox"),
            "object_depth": metadata.get("object_depth"),
            "filtered_depth_image": metadata.get("filtered_depth"),
            "metadata": metadata,
        }
        raw_result = self._call_backend(request)
        return self._normalize_backend_result(raw_result, base_T_camera, object_id)

    def _call_backend(self, request: Dict[str, object]) -> Dict[str, object]:
        if hasattr(self.backend, "estimate_pose"):
            return self.backend.estimate_pose(**request)
        if hasattr(self.backend_module, "estimate_pose"):
            return self.backend_module.estimate_pose(**request)
        if callable(self.backend):
            return self.backend(**request)
        raise RuntimeError(
            f"Backend module '{self.backend_module_name}' does not expose "
            "estimate_pose(...) or create_estimator()."
        )

    def _normalize_backend_result(
        self,
        raw_result: Dict[str, object],
        base_T_camera: np.ndarray,
        object_id: int,
    ) -> Dict[str, object]:
        if not isinstance(raw_result, dict):
            raise TypeError("FoundationPose backend must return a dict.")

        transform_matrix: np.ndarray
        frame = str(raw_result.get("frame", "camera"))

        if "camera_T_object" in raw_result:
            transform_matrix = np.asarray(raw_result["camera_T_object"], dtype=float)
            frame = "camera"
        elif "base_T_object" in raw_result:
            transform_matrix = np.asarray(raw_result["base_T_object"], dtype=float)
            frame = "base"
        elif "matrix" in raw_result:
            transform_matrix = np.asarray(raw_result["matrix"], dtype=float)
        elif "position" in raw_result and "orientation_xyzw" in raw_result:
            transform_matrix = pose_to_matrix(
                raw_result["position"],
                raw_result["orientation_xyzw"],
            )
        else:
            raise ValueError(
                "FoundationPose backend result must include one of "
                "camera_T_object/base_T_object/matrix or position+orientation."
            )

        if transform_matrix.shape != (4, 4):
            raise ValueError("Pose matrix returned by FoundationPose backend must be 4x4.")

        if frame == "base":
            camera_T_object = invert_transform(base_T_camera) @ transform_matrix
        elif frame == "camera":
            camera_T_object = transform_matrix
        else:
            raise ValueError(f"Unsupported pose frame '{frame}'. Expected 'camera' or 'base'.")

        position, orientation_xyzw = matrix_to_pose(camera_T_object)
        return {
            "object_id": object_id,
            "frame": "camera",
            "position": position,
            "orientation_xyzw": orientation_xyzw,
            "matrix": camera_T_object,
            "source": raw_result.get("source", self.backend_module_name),
        }
