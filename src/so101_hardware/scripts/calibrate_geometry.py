#!/usr/bin/env python3

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


# ============================================================
# Configuration
# ============================================================

DATASET_ROOT = (
    Path.home()
    / "pick_place_ws"
    / "calibration_data"
)

# RANSAC distance threshold in meters.
PLANE_THRESHOLD = 0.004

RANSAC_ITERATIONS = 1000

MIN_VALID_DEPTH = 0.10
MAX_VALID_DEPTH = 2.50

MIN_TABLE_POINTS = 500

RNG = np.random.default_rng(42)


# ============================================================
# Dataset discovery
# ============================================================

def find_captures(root):

    captures = []

    for marker in sorted(root.rglob("COMPLETE")):

        folder = marker.parent

        metadata_file = folder / "metadata.json"
        points_file = folder / "points_xyz_m.npy"

        if not metadata_file.exists():
            continue

        if not points_file.exists():
            continue

        metadata = json.loads(
            metadata_file.read_text()
        )

        captures.append({
            "folder": folder,
            "metadata": metadata,
        })

    return captures


# ============================================================
# Dataset summary
# ============================================================

def print_summary(captures):

    print()
    print("=" * 65)
    print("SO-101 CALIBRATION DATASET")
    print("=" * 65)

    for index, capture in enumerate(captures):

        data = capture["metadata"]

        print(
            f"[{index}] "
            f"{data['pose']:16s} "
            f"{data['view']:12s} "
            f"Valid depth: "
            f"{data['valid_depth_fraction'] * 100:.1f}%"
        )

        print("    ", capture["folder"].name)

    print("=" * 65)
    print()


# ============================================================
# Joint consistency
# ============================================================

def check_joint_consistency(captures):

    groups = {}

    for capture in captures:

        data = capture["metadata"]

        pose = data["pose"]

        if pose not in groups:
            groups[pose] = []

        groups[pose].append(
            np.array(
                data["joint_positions_deg"],
                dtype=np.float64,
            )
        )

    for pose, positions in groups.items():

        positions = np.stack(positions)

        variation = np.ptp(
            positions,
            axis=0,
        )

        names = captures[0]["metadata"]["joint_names"]

        print()
        print("Pose:", pose)
        print("Joint variation between captures")

        for name, delta in zip(names, variation):

            print(
                f"  {name:20s} "
                f"{delta:8.3f} deg"
            )

        if np.max(variation) > 0.5:

            print(
                "WARNING: Joint differences exceed "
                "0.5 degrees between views."
            )


# ============================================================
# Load XYZ point cloud
# ============================================================

def load_points(folder):

    points = np.load(
        folder / "points_xyz_m.npy"
    ).astype(np.float64)

    if points.ndim != 3 or points.shape[2] != 3:

        raise RuntimeError(
            "Unexpected point cloud shape"
        )

    valid = (
        np.all(np.isfinite(points), axis=2)
        & (points[:, :, 2] > MIN_VALID_DEPTH)
        & (points[:, :, 2] < MAX_VALID_DEPTH)
    )

    points[~valid] = np.nan

    return points, valid


# ============================================================
# Native depth preview
# ============================================================

def create_depth_preview(points, valid):

    depth = points[:, :, 2]

    normalized = np.clip(
        (depth - 0.2) / 1.3,
        0.0,
        1.0,
    )

    normalized = np.nan_to_num(
        normalized,
        nan=0.0,
    )

    image = cv2.applyColorMap(
        ((1.0 - normalized) * 255).astype(np.uint8),
        cv2.COLORMAP_TURBO,
    )

    image[~valid] = 0

    return image


# ============================================================
# Interactive tabletop selection
# ============================================================

def select_table_regions(preview):

    title = "Select TABLE regions"

    print()
    print("Select clear areas of the tabletop.")
    print("Draw a rectangle using the mouse.")
    print("Press SPACE or ENTER to confirm each rectangle.")
    print("Press ESC when all rectangles are selected.")
    print()
    print("Choose at least three separated regions.")
    print("Avoid the robot, cables, wall and clamp.")
    print()

    # Enlarge the display for easier selection.

    scale = 2

    enlarged = cv2.resize(
        preview,
        None,
        fx=scale,
        fy=scale,
        interpolation=cv2.INTER_NEAREST,
    )

    regions = cv2.selectROIs(
        title,
        enlarged,
        showCrosshair=True,
        fromCenter=False,
    )

    cv2.destroyWindow(title)

    if len(regions) < 3:

        raise RuntimeError(
            "Select at least three tabletop regions"
        )

    mask = np.zeros(
        preview.shape[:2],
        dtype=bool,
    )

    selected = []

    for rectangle in regions:

        x, y, w, h = [
            int(v / scale)
            for v in rectangle
        ]

        if w <= 0 or h <= 0:
            continue

        mask[y:y+h, x:x+w] = True

        selected.append([x, y, w, h])

    return mask, selected


# ============================================================
# Least-squares plane fitting
# ============================================================

def refine_plane(points):

    center = np.mean(
        points,
        axis=0,
    )

    centered = points - center

    _, singular_values, vt = np.linalg.svd(
        centered,
        full_matrices=False,
    )

    if singular_values[1] < 1e-8:

        raise RuntimeError(
            "Table samples are nearly collinear"
        )

    normal = vt[-1]

    normal /= np.linalg.norm(normal)

    d = -np.dot(normal, center)

    # Camera is above the table.
    # Orient the normal toward the camera.

    if d < 0:

        normal = -normal
        d = -d

    return normal, d


# ============================================================
# RANSAC plane detection
# ============================================================

def fit_table_plane(points):

    if len(points) < MIN_TABLE_POINTS:

        raise RuntimeError(
            "Insufficient valid tabletop points"
        )

    # Limit the RANSAC search size on the Jetson.

    if len(points) > 10000:

        indices = RNG.choice(
            len(points),
            10000,
            replace=False,
        )

        search_points = points[indices]

    else:

        search_points = points

    best_count = 0
    best_normal = None
    best_d = None

    for _ in range(RANSAC_ITERATIONS):

        indices = RNG.choice(
            len(search_points),
            3,
            replace=False,
        )

        p1, p2, p3 = search_points[indices]

        vector_1 = p2 - p1
        vector_2 = p3 - p1

        normal = np.cross(
            vector_1,
            vector_2,
        )

        length = np.linalg.norm(normal)

        if length < 1e-8:
            continue

        normal /= length

        d = -np.dot(normal, p1)

        distances = np.abs(
            search_points @ normal + d
        )

        count = np.count_nonzero(
            distances < PLANE_THRESHOLD
        )

        if count > best_count:

            best_count = count
            best_normal = normal
            best_d = d

    if best_normal is None:

        raise RuntimeError(
            "Unable to find a tabletop plane"
        )

    # Refine the plane using all candidate points.

    distances = np.abs(
        points @ best_normal + best_d
    )

    inliers = distances < PLANE_THRESHOLD

    for _ in range(3):

        if np.count_nonzero(inliers) < MIN_TABLE_POINTS:

            raise RuntimeError(
                "Insufficient plane inliers"
            )

        normal, d = refine_plane(
            points[inliers]
        )

        distances = np.abs(
            points @ normal + d
        )

        inliers = distances < PLANE_THRESHOLD

    if np.count_nonzero(inliers) < MIN_TABLE_POINTS:

        raise RuntimeError(
            "Plane refinement failed"
        )

    residuals = (
        points[inliers] @ normal + d
    )

    rms_mm = (
        np.sqrt(np.mean(residuals ** 2))
        * 1000.0
    )

    inlier_fraction = (
        np.count_nonzero(inliers)
        / len(points)
    )

    return {
        "normal": normal,
        "d": float(d),
        "rms_mm": float(rms_mm),
        "inlier_fraction": float(inlier_fraction),
        "inlier_count": int(
            np.count_nonzero(inliers)
        ),
    }


# ============================================================
# Height above table
# ============================================================

def calculate_height_map(points, plane):

    normal = plane["normal"]

    d = plane["d"]

    heights = points @ normal + d

    return heights


# ============================================================
# Height visualization
# ============================================================

def create_height_preview(heights):

    valid = np.isfinite(heights)

    normalized = np.clip(
        heights / 0.35,
        0.0,
        1.0,
    )

    normalized = np.nan_to_num(
        normalized,
        nan=0.0,
    )

    image = cv2.applyColorMap(
        (normalized * 255).astype(np.uint8),
        cv2.COLORMAP_TURBO,
    )

    # Tabletop is gray.

    table = valid & (
        np.abs(heights) < 0.005
    )

    image[table] = [120, 120, 120]

    # Points below the estimated tabletop are purple.

    below = valid & (
        heights < -0.005
    )

    image[below] = [180, 0, 180]

    # Invalid depth pixels are black.

    image[~valid] = 0

    return image


# ============================================================
# Interactive point measurement
# ============================================================

def inspect_points(
    points,
    heights,
    preview,
    folder,
):

    measurements = []

    scale = 2

    display = cv2.resize(
        preview,
        None,
        fx=scale,
        fy=scale,
        interpolation=cv2.INTER_NEAREST,
    )

    window = "SO-101 - Height above tabletop"

    def mouse_callback(event, x, y, flags, param):

        if event != cv2.EVENT_LBUTTONDOWN:
            return

        u = int(x / scale)
        v = int(y / scale)

        if (
            u < 0
            or v < 0
            or u >= points.shape[1]
            or v >= points.shape[0]
        ):
            return

        point = points[v, u]

        if not np.all(np.isfinite(point)):

            print("Invalid depth at this pixel")
            return

        height_mm = float(
            heights[v, u] * 1000.0
        )

        print()
        print("Selected pixel:", u, v)
        print(
            "Camera XYZ (mm):",
            np.round(point * 1000.0, 2),
        )

        print(
            f"Height above table: "
            f"{height_mm:.2f} mm"
        )

        measurements.append({
            "pixel": [u, v],
            "xyz_camera_m": point.tolist(),
            "height_mm": height_mm,
        })

        cv2.circle(
            display,
            (x, y),
            5,
            (255, 255, 255),
            -1,
        )

        cv2.putText(
            display,
            f"{height_mm:.1f} mm",
            (max(0, x - 30), max(25, y - 12)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            2,
        )

    cv2.namedWindow(window)

    cv2.setMouseCallback(
        window,
        mouse_callback,
    )

    print()
    print("Click points to inspect height.")
    print("Press Q to save and close.")

    while True:

        cv2.imshow(window, display)

        key = cv2.waitKey(30) & 0xFF

        if key in (ord("q"), 27):
            break

    cv2.destroyAllWindows()

    with open(
        folder / "measurements.json",
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            measurements,
            file,
            indent=4,
        )

    cv2.imwrite(
        str(folder / "measured_points.png"),
        display,
    )


# ============================================================
# Save calibration results
# ============================================================

def save_results(
    folder,
    plane,
    heights,
    preview,
    regions,
):

    output = folder / "geometry"

    output.mkdir(exist_ok=True)

    data = {

        "plane_normal_camera":
            plane["normal"].tolist(),

        "plane_d_m":
            plane["d"],

        "plane_rms_mm":
            plane["rms_mm"],

        "inlier_fraction":
            plane["inlier_fraction"],

        "inlier_count":
            plane["inlier_count"],

        "selected_regions":
            regions,

        "coordinates":
            "Depth camera optical frame",

        "units":
            "meters",
    }

    with open(
        output / "table_plane.json",
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            data,
            file,
            indent=4,
        )

    np.save(
        output / "height_map_m.npy",
        heights,
    )

    cv2.imwrite(
        str(output / "height_preview.png"),
        preview,
    )

    print()
    print("Saved results:", output)

    return output


# ============================================================
# Main calibration routine
# ============================================================

def process_capture(capture):

    folder = capture["folder"]

    metadata = capture["metadata"]

    print()
    print("=" * 60)
    print("Processing:", folder)
    print("=" * 60)

    print("Pose:", metadata["pose"])
    print("View:", metadata["view"])
    print("Camera:", metadata["camera_name"])

    print()
    print("Joint angles")

    for name, angle in zip(
        metadata["joint_names"],
        metadata["joint_positions_deg"],
    ):

        print(f"{name:20s} {angle:9.3f} deg")

    points, valid = load_points(folder)

    print()
    print("Point cloud shape:", points.shape)
    print("Valid points:", np.count_nonzero(valid))

    preview = create_depth_preview(
        points,
        valid,
    )

    table_mask, regions = select_table_regions(
        preview
    )

    table_points = points[
        table_mask & valid
    ]

    print()
    print(
        "Selected tabletop points:",
        len(table_points),
    )

    plane = fit_table_plane(table_points)

    print()
    print("=" * 60)
    print("TABLE PLANE RESULT")
    print("=" * 60)

    print(
        "Normal:",
        np.round(plane["normal"], 6),
    )

    print(
        f"Camera-to-table perpendicular distance: "
        f"{plane['d'] * 1000.0:.2f} mm"
    )

    print(
        f"RMS error: "
        f"{plane['rms_mm']:.3f} mm"
    )

    print(
        f"Inlier fraction: "
        f"{plane['inlier_fraction'] * 100:.2f}%"
    )

    print(
        "Inlier count:",
        plane["inlier_count"],
    )

    if (
        plane["rms_mm"] > 2.0
        or plane["inlier_fraction"] < 0.80
    ):

        print()
        print("WARNING: Review tabletop selection")
        print("before using these results.")

    heights = calculate_height_map(
        points,
        plane,
    )

    height_preview = create_height_preview(
        heights
    )

    output = save_results(
        folder,
        plane,
        heights,
        height_preview,
        regions,
    )

    inspect_points(
        points,
        heights,
        height_preview,
        output,
    )


# ============================================================
# Program entry point
# ============================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--list",
        action="store_true",
        help="List all completed captures",
    )

    parser.add_argument(
        "--index",
        type=int,
        help="Capture index to process",
    )

    parser.add_argument(
        "--root",
        type=Path,
        default=DATASET_ROOT,
        help="Calibration dataset directory",
    )

    args = parser.parse_args()

    captures = find_captures(args.root)

    if not captures:

        print("No completed captures found.")
        return

    print_summary(captures)

    check_joint_consistency(captures)

    if args.list:
        return

    if args.index is None:

        index = int(
            input("\nEnter capture index: ")
        )

    else:

        index = args.index

    if index < 0 or index >= len(captures):

        raise ValueError(
            "Invalid capture index"
        )

    process_capture(captures[index])


if __name__ == "__main__":
    main()