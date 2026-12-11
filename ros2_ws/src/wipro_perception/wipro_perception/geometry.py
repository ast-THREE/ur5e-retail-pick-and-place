"""Pinhole camera geometry for rectified RGB and axial depth."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Camera:
    """Pinhole intrinsics in pixels for a rectified image."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_info(cls, info):
        if min(info.width, info.height, info.k[0], info.k[4]) <= 0:
            raise ValueError("CameraInfo does not contain usable calibration")
        if any(abs(value) > 1e-8 for value in info.d):
            raise ValueError("Expected the RGB-D sensor to publish rectified images")
        return cls(info.width, info.height, info.k[0], info.k[4], info.k[2], info.k[5])

    def project(self, optical_point):
        x, y, z = optical_point
        if z <= 0:
            raise ValueError("Cannot project a point behind the camera")
        return np.array([self.fx * x / z + self.cx, self.fy * y / z + self.cy])

    def unproject(self, u, v, z):
        """Convert image coordinates and axial depth in metres to optical XYZ."""
        return np.stack(((u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z), axis=-1)


@dataclass(frozen=True)
class RigidTransform:
    """Rotation and translation from the camera optical frame to world."""

    rotation: np.ndarray
    translation: np.ndarray

    @classmethod
    def from_message(cls, transform):
        q = transform.rotation
        vector = np.array([q.x, q.y, q.z, q.w], dtype=np.float64)
        x, y, z, w = vector / np.linalg.norm(vector)
        rotation = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        t = transform.translation
        return cls(rotation, np.array([t.x, t.y, t.z]))

    def to_world(self, optical_points):
        # Points are stored as rows, so applying R uses its transpose here.
        return optical_points @ self.rotation.T + self.translation

    def to_optical(self, world_points):
        return (world_points - self.translation) @ self.rotation


class DepthProjector:
    """Precompute pixel rays for the fixed camera and scale them by each depth image."""

    def __init__(self, camera, transform):
        self.camera = camera
        self.transform = transform
        u, v = np.meshgrid(
            np.arange(camera.width, dtype=np.float32), np.arange(camera.height, dtype=np.float32)
        )
        rays = camera.unproject(u, v, np.ones_like(u))
        self.world_rays = (rays @ transform.rotation.T).astype(np.float32)

    def world_points(self, depth):
        if depth.shape != self.world_rays.shape[:2]:
            raise ValueError("Depth resolution differs from the calibration")
        valid_depth = np.isfinite(depth) & (depth > 0)
        axial_depth = np.where(valid_depth, depth, np.nan)
        return self.world_rays * axial_depth[..., None] + self.transform.translation.astype(
            np.float32
        )
