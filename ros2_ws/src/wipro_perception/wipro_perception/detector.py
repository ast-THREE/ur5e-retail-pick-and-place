"""Classify shelf pixels with the trained forest, then locate carton front faces."""

from dataclasses import dataclass
import json
from pathlib import Path

import cv2
import numpy as np

FEATURE_VERSION = 1
MIN_VOTE = 0.65
MIN_REGION_PIXELS = 120
MIN_FACE_POINTS = 50
FRONT_SURFACE_BAND_M = 0.004


def color_features(rgb):
    """Return the eight appearance features used during training and inference.

    Columns are RGB ratios, local RGB ratios, brightness, and saturation.
    Keep this order in sync with FEATURE_VERSION and the saved model.
    """
    normalized = rgb.astype(np.float32) / 255.0
    nearby = cv2.blur(normalized, (5, 5))
    ratios = normalized / np.maximum(normalized.sum(axis=-1, keepdims=True), 1e-6)
    nearby_ratios = nearby / np.maximum(nearby.sum(axis=-1, keepdims=True), 1e-6)
    brightness = normalized.max(axis=-1, keepdims=True)
    saturation = (brightness - normalized.min(axis=-1, keepdims=True)) / np.maximum(
        brightness, 1e-6
    )
    return np.concatenate((ratios, nearby_ratios, brightness, saturation), axis=-1)


def in_workspace(points, lower, upper):
    return np.all((points >= lower) & (points <= upper), axis=-1)


def fit_front(points, size):
    """Locate the low-X face of an upright, shelf-aligned carton in world."""
    if len(points) < MIN_REGION_PIXELS:
        return None
    # The camera also sees side faces. Select points near the front X surface.
    x_front = np.quantile(points[:, 0], 0.12)
    surface = points[np.abs(points[:, 0] - x_front) <= FRONT_SURFACE_BAND_M]
    if len(surface) < MIN_FACE_POINTS:
        return None
    # Trim edge outliers before measuring the face width and height.
    low, high = np.quantile(surface[:, 1:], [0.02, 0.98], axis=0)
    extent = high - low
    face_size = size[1:]
    if np.any(extent < 0.58 * face_size) or np.any(extent > face_size + 0.012):
        return None
    y, z = (low + high) / 2
    return np.array([np.median(surface[:, 0]), y, z])


@dataclass
class Detection:
    name: str
    score: float
    xyxy: tuple
    front_center: np.ndarray
    size: np.ndarray

    @property
    def object_center(self):
        # The measured face is on the negative-X side of the box.
        return self.front_center + np.array([self.size[0] / 2, 0, 0])


class ProductDetector:
    """Find at most one visible carton per product ID inside the shelf volume."""

    def __init__(self, forest, class_names, sizes, workspace_min, workspace_max):
        self.forest = forest
        self.class_names = class_names
        self.sizes = {name: np.asarray(sizes[name], dtype=float) for name in class_names}
        self.lower = np.asarray(workspace_min, dtype=np.float32)
        self.upper = np.asarray(workspace_max, dtype=np.float32)
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))

    @classmethod
    def load(cls, path, sizes, workspace_min, workspace_max):
        info = json.loads(model_metadata(path).read_text())
        if info["feature_version"] != FEATURE_VERSION:
            raise ValueError("Detector feature version differs from the training artifact")
        forest = cv2.ml.RTrees_load(str(path))
        if not forest.isTrained():
            raise ValueError(f"Detector is not trained: {path}")
        return cls(forest, info["class_names"], sizes, workspace_min, workspace_max)

    def detect(self, rgb, points):
        workspace = in_workspace(points, self.lower, self.upper)
        if not np.any(workspace):
            return []
        samples = color_features(rgb)[workspace]
        votes = self.forest.getVotes(samples, 0)
        # OpenCV puts class IDs in the first row and per-sample votes below it.
        labels, vote_counts = votes[0], votes[1:]
        winning_class = vote_counts.argmax(axis=1)
        vote_shares = vote_counts[np.arange(len(vote_counts)), winning_class] / vote_counts.sum(
            axis=1
        )
        class_map = np.zeros(workspace.shape, dtype=np.uint8)
        class_map[workspace] = np.where(vote_shares >= MIN_VOTE, labels[winning_class], 0)
        confidence_image = np.zeros(workspace.shape, dtype=np.float32)
        confidence_image[workspace] = vote_shares
        detections = []
        for label, name in enumerate(self.class_names, start=1):
            predicted = class_map == label
            clean = cv2.morphologyEx(predicted.astype(np.uint8), cv2.MORPH_CLOSE, self.kernel)
            count, components, stats, _ = cv2.connectedComponentsWithStats(clean, connectivity=8)
            largest_first = sorted(
                range(1, count), key=lambda i: stats[i, cv2.CC_STAT_AREA], reverse=True
            )
            for index in largest_first:
                x, y, width, height, area = map(int, stats[index])
                if area < MIN_REGION_PIXELS:
                    break
                # Closing joins gaps; fit depth using the original classified pixels.
                component = (components == index) & predicted
                size = self.sizes[name]
                front = fit_front(points[component], size)
                if front is not None:
                    score = float(confidence_image[component].mean())
                    detections.append(
                        Detection(name, score, (x, y, x + width, y + height), front, size)
                    )
                    break
        return detections


def model_metadata(path):
    path = Path(path)
    return path.with_name(path.name.removesuffix(".xml.gz") + ".json")


def overlay(rgb, detections, processing_ms=None):
    annotated = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    font = cv2.FONT_HERSHEY_SIMPLEX
    placed = []
    if processing_ms is not None:
        status = f"{len(detections)} products | {processing_ms:.0f} ms"
        (width, _), _ = cv2.getTextSize(status, font, 0.5, 1)
        cv2.rectangle(annotated, (5, 5), (width + 19, 28), (34, 39, 44), -1)
        cv2.putText(annotated, status, (12, 21), font, 0.5, (244, 249, 255), 1, cv2.LINE_AA)
        placed.append((5, 5, width + 19, 28))
    for detection in detections:
        x, y, xmax, ymax = detection.xyxy
        cv2.rectangle(annotated, (x, y), (xmax - 1, ymax - 1), (43, 214, 199), 2)
    for detection in detections:
        x, y, _, ymax = detection.xyxy
        label = f"{detection.name} {detection.score:.2f}"
        (width, height), baseline = cv2.getTextSize(label, font, 0.45, 1)
        left = min(x, annotated.shape[1] - width - 8)
        label_height = height + baseline + 6
        for top in (y - label_height - 3, ymax + 3, y + 5, ymax + label_height + 6):
            top = max(0, min(annotated.shape[0] - label_height - 1, top))
            right, bottom = left + width + 7, top + label_height
            if not any(
                left < x2 and right > x1 and top < y2 and bottom > y1 for x1, y1, x2, y2 in placed
            ):
                break
        placed.append((left, top, right, bottom))
        cv2.rectangle(annotated, (left, top), (right, bottom), (34, 39, 44), -1)
        cv2.putText(
            annotated,
            label,
            (left + 3, top + height + 3),
            font,
            0.45,
            (244, 249, 255),
            1,
            cv2.LINE_AA,
        )
    return annotated
