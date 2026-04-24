from typing import Dict, Sequence, Tuple

import numpy as np
import pybullet as p

from utils.transform import invert_transform


class FixedCamera:
    """Fixed RGB-D camera wrapper for PyBullet."""

    def __init__(
        self,
        client_id: int,
        eye_position: Sequence[float] = (1.0, -0.6, 0.7),
        target_position: Sequence[float] = (0.6, 0.0, 0.0),
        up_vector: Sequence[float] = (0.0, 0.0, 1.0),
        image_width: int = 640,
        image_height: int = 480,
        fov: float = 60.0,
        near_val: float = 0.02,
        far_val: float = 3.0,
    ):
        self.client_id = client_id
        self.eye_position = np.asarray(eye_position, dtype=float)
        self.target_position = np.asarray(target_position, dtype=float)
        self.up_vector = np.asarray(up_vector, dtype=float)
        self.image_width = image_width
        self.image_height = image_height
        self.fov = fov
        self.near_val = near_val
        self.far_val = far_val
        self.aspect = float(image_width) / float(image_height)

    def capture(self) -> Tuple[Dict[str, np.ndarray], Dict[str, object]]:
        view_matrix = p.computeViewMatrix(
            cameraEyePosition=self.eye_position.tolist(),
            cameraTargetPosition=self.target_position.tolist(),
            cameraUpVector=self.up_vector.tolist(),
        )
        projection_matrix = p.computeProjectionMatrixFOV(
            fov=self.fov,
            aspect=self.aspect,
            nearVal=self.near_val,
            farVal=self.far_val,
        )

        _, _, rgba, depth_buffer, segmentation = p.getCameraImage(
            width=self.image_width,
            height=self.image_height,
            viewMatrix=view_matrix,
            projectionMatrix=projection_matrix,
            renderer=p.ER_TINY_RENDERER,
            physicsClientId=self.client_id,
        )

        rgb_image = np.asarray(rgba, dtype=np.uint8).reshape(
            self.image_height,
            self.image_width,
            4,
        )[:, :, :3]
        depth_buffer_image = np.asarray(depth_buffer, dtype=np.float32).reshape(
            self.image_height,
            self.image_width,
        )
        depth_image = self.depth_buffer_to_meters(depth_buffer_image)
        segmentation_mask = np.asarray(segmentation, dtype=np.int32).reshape(
            self.image_height,
            self.image_width,
        )

        base_T_camera = self.get_base_T_camera(view_matrix)
        camera_info = {
            "view_matrix": view_matrix,
            "projection_matrix": projection_matrix,
            "intrinsics": self.get_intrinsics(),
            "base_T_camera": base_T_camera,
        }
        observation = {
            "rgb": rgb_image,
            "depth": depth_image,
            "depth_buffer": depth_buffer_image,
            "segmentation": segmentation_mask,
        }
        return observation, camera_info

    def capture_rgb(self) -> Tuple[np.ndarray, Dict[str, object]]:
        observation, camera_info = self.capture()
        return observation["rgb"], camera_info

    def extract_object_observation(
        self,
        observation: Dict[str, np.ndarray],
        object_id: int,
    ) -> Dict[str, object]:
        """Build mask and depth products for one PyBullet body id."""
        segmentation = observation["segmentation"]
        depth_image = observation["depth"]
        object_mask = self.segmentation_to_body_mask(segmentation, object_id)
        valid_depth_mask = (
            np.isfinite(depth_image)
            & (depth_image > self.near_val)
            & (depth_image < self.far_val)
        )
        clean_object_mask = object_mask & valid_depth_mask
        filtered_depth = np.where(valid_depth_mask, depth_image, 0.0).astype(np.float32)
        object_depth = np.where(clean_object_mask, depth_image, 0.0).astype(np.float32)
        bbox = self.mask_to_bbox(clean_object_mask)

        if np.any(clean_object_mask):
            object_depth_values = depth_image[clean_object_mask]
            depth_stats = {
                "min": float(np.min(object_depth_values)),
                "max": float(np.max(object_depth_values)),
                "mean": float(np.mean(object_depth_values)),
                "pixel_count": int(clean_object_mask.sum()),
            }
        else:
            depth_stats = {
                "min": None,
                "max": None,
                "mean": None,
                "pixel_count": 0,
            }

        return {
            "object_mask": clean_object_mask,
            "object_depth": object_depth,
            "filtered_depth": filtered_depth,
            "bbox_xyxy": bbox,
            "depth_stats": depth_stats,
        }

    @staticmethod
    def segmentation_to_body_mask(segmentation: np.ndarray, object_id: int) -> np.ndarray:
        body_id_mask = (1 << 24) - 1
        body_ids = np.bitwise_and(segmentation.astype(np.int64), body_id_mask)
        return body_ids == int(object_id)

    @staticmethod
    def mask_to_bbox(mask: np.ndarray) -> tuple[int, int, int, int] | None:
        ys, xs = np.nonzero(mask)
        if len(xs) == 0:
            return None
        return int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())

    def depth_buffer_to_meters(self, depth_buffer: np.ndarray) -> np.ndarray:
        return (
            self.far_val
            * self.near_val
            / (self.far_val - (self.far_val - self.near_val) * depth_buffer)
        )

    def get_intrinsics(self) -> Dict[str, float]:
        focal_length = 0.5 * self.image_height / np.tan(np.deg2rad(self.fov) * 0.5)
        return {
            "fx": float(focal_length),
            "fy": float(focal_length),
            "cx": float(self.image_width / 2.0),
            "cy": float(self.image_height / 2.0),
            "width": float(self.image_width),
            "height": float(self.image_height),
            "near": float(self.near_val),
            "far": float(self.far_val),
        }

    def get_base_T_camera(self, view_matrix: Sequence[float] | None = None) -> np.ndarray:
        if view_matrix is None:
            view_matrix = p.computeViewMatrix(
                cameraEyePosition=self.eye_position.tolist(),
                cameraTargetPosition=self.target_position.tolist(),
                cameraUpVector=self.up_vector.tolist(),
            )

        world_to_camera = np.asarray(view_matrix, dtype=float).reshape((4, 4), order="F")
        return invert_transform(world_to_camera)
