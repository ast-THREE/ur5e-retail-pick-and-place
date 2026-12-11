"""Fit a random forest on synthetic RGB labels and evaluate held-out layouts."""

import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np

from .detector import (
    FEATURE_VERSION,
    ProductDetector,
    color_features,
    in_workspace,
    model_metadata,
    overlay,
)
from .geometry import Camera, DepthProjector, RigidTransform


def read_frame(path):
    with np.load(path, allow_pickle=False) as arrays:
        return arrays["rgb"], arrays["depth"], arrays["mask"]


def training_samples(manifest, data, projector, seed):
    """Sample labeled shelf pixels from training layouts and their color variants."""
    rng = np.random.default_rng(seed)
    samples, targets = [], []
    pixels_per_class = (300, *([140] * len(manifest["class_names"])))
    for entry in manifest["frames"]:
        if entry["split"] != "train":
            continue
        rgb, depth, mask = read_frame(data / entry["file"])
        workspace = in_workspace(
            projector.world_points(depth), manifest["workspace_min"], manifest["workspace_max"]
        )
        for variant in range(3):
            if variant:
                # Exposure and white balance jitter with a spatially constant
                # transform so the geometric labels remain valid.
                gain = rng.uniform(0.70, 1.27) * rng.uniform(0.88, 1.12, 3)
                offset = rng.uniform(-6.0, 7.0)
                image = np.clip(rgb.astype(np.float32) * gain + offset, 0, 255).astype(np.uint8)
            else:
                image = rgb
            features = color_features(image).reshape(-1, 8)
            for label, count in enumerate(pixels_per_class):
                indices = np.flatnonzero(workspace & (mask == label))
                if len(indices):
                    chosen = rng.choice(indices, size=min(count, len(indices)), replace=False)
                    samples.append(features[chosen])
                    targets.append(np.full(len(chosen), label, dtype=np.int32))
    features, labels = np.concatenate(samples), np.concatenate(targets)
    if set(np.unique(labels)) != set(range(len(pixels_per_class))):
        raise ValueError("Training layouts must show every catalog class and background")
    return features, labels


def mask_bbox(mask):
    rows, cols = np.nonzero(mask)
    return int(cols.min()), int(rows.min()), int(cols.max() + 1), int(rows.max() + 1)


def box_iou(a, b):
    """Return intersection over union for two (left, top, right, bottom) boxes."""
    overlap = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - overlap
    return overlap / union


def evaluate(detector, manifest, data, projector, split, preview=None):
    """Score detection boxes and front-center error on one held-out layout split."""
    names = manifest["class_names"]
    class_counts = {name: {"tp": 0, "fp": 0, "fn": 0} for name in names}
    frames = [entry for entry in manifest["frames"] if entry["split"] == split]
    ious, errors, duration = [], [], []
    exact_layouts = 0
    for entry in frames:
        rgb, depth, mask = read_frame(data / entry["file"])
        start = time.perf_counter()
        predictions = {d.name: d for d in detector.detect(rgb, projector.world_points(depth))}
        elapsed_ms = (time.perf_counter() - start) * 1e3
        duration.append(elapsed_ms)
        layout_ok = True
        for label, name in enumerate(names, start=1):
            present = name in entry["positions_m"]
            pred = predictions.get(name)
            iou = box_iou(pred.xyxy, mask_bbox(mask == label)) if present and pred else 0.0
            if present and pred and iou >= 0.5:
                class_counts[name]["tp"] += 1
                ious.append(iou)
                center = np.array(entry["positions_m"][name])
                center[0] -= manifest["sizes_m"][name][0] / 2
                errors.append(float(np.linalg.norm(pred.front_center - center) * 1e3))
            elif present or pred:
                class_counts[name]["fn"] += int(present)
                class_counts[name]["fp"] += int(pred is not None)
                layout_ok = False
        exact_layouts += int(layout_ok)
        if (
            preview is not None
            and len(predictions) == len(names)
            and layout_ok
            and not preview.exists()
        ):
            cv2.imwrite(str(preview), overlay(rgb, list(predictions.values()), elapsed_ms))

    totals = {
        metric: sum(counts[metric] for counts in class_counts.values())
        for metric in ("tp", "fp", "fn")
    }
    for counts in [*class_counts.values(), totals]:
        counts["precision"] = counts["tp"] / max(1, counts["tp"] + counts["fp"])
        counts["recall"] = counts["tp"] / max(1, counts["tp"] + counts["fn"])
    return {
        "layouts": len(frames),
        "empty_shelf_layouts": sum(not entry["positions_m"] for entry in frames),
        "exact_layouts": exact_layouts,
        "classes_at_iou_0.5": class_counts,
        "totals_at_iou_0.5": totals,
        "mean_matched_box_iou": float(np.mean(ious)) if ious else None,
        "front_center_error_mm_median": float(np.median(errors)) if errors else None,
        "front_center_error_mm_p95": float(np.quantile(errors, 0.95)) if errors else None,
        "front_center_error_mm_max": max(errors, default=None),
        "processing_ms_median": float(np.median(duration)),
        "processing_ms_p95": float(np.quantile(duration, 0.95)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=517)
    args = parser.parse_args()
    if not args.model.name.endswith(".xml.gz"):
        parser.error("Use a .xml.gz path for the OpenCV model")
    cv2.setNumThreads(2)
    cv2.setRNGSeed(args.seed)
    manifest_path = args.dataset / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    transform = manifest["optical_to_world"]
    projector = DepthProjector(
        Camera(**manifest["camera"]),
        RigidTransform(np.array(transform["rotation"]), np.array(transform["translation"])),
    )
    features, labels = training_samples(manifest, args.dataset, projector, args.seed)
    print(f"Training using {len(labels):,} labeled pixels", flush=True)
    forest = cv2.ml.RTrees_create()
    forest.setMaxDepth(11)
    forest.setMinSampleCount(6)
    forest.setMaxCategories(len(manifest["class_names"]) + 1)
    forest.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER, 36, 0))
    start = time.perf_counter()
    if not forest.train(features, cv2.ml.ROW_SAMPLE, labels):
        raise RuntimeError("OpenCV failed to train the forest")
    train_seconds = time.perf_counter() - start
    args.model.parent.mkdir(parents=True, exist_ok=True)
    forest.save(str(args.model))
    metadata = {
        "model": "OpenCV RTrees",
        "opencv_version": cv2.__version__,
        "feature_version": FEATURE_VERSION,
        "class_names": manifest["class_names"],
        "trees": 36,
        "max_depth": 11,
        "training_seed": args.seed,
        "dataset_seed": manifest["seed"],
        "dataset_manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
        "samples": int(len(labels)),
        "samples_by_class": {
            name: int((labels == label).sum())
            for label, name in enumerate(["background", *manifest["class_names"]])
        },
        "training_layouts": sum(entry["split"] == "train" for entry in manifest["frames"]),
    }
    model_metadata(args.model).write_text(json.dumps(metadata, indent=2) + "\n")
    detector = ProductDetector.load(
        args.model,
        manifest["sizes_m"],
        manifest["workspace_min"],
        manifest["workspace_max"],
    )
    args.report.parent.mkdir(parents=True, exist_ok=True)
    preview = args.report.with_name("held-out-detections.png")
    preview.unlink(missing_ok=True)
    report = {
        "training": metadata,
        "training_seconds": train_seconds,
        "validation": evaluate(detector, manifest, args.dataset, projector, "validation"),
        "test": evaluate(detector, manifest, args.dataset, projector, "test", preview=preview),
    }
    args.report.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
