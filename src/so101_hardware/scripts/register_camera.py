#!/usr/bin/env python3

import argparse
import json
import xml.etree.ElementTree as ET

from pathlib import Path
from datetime import datetime, timezone

import cv2
import numpy as np
import trimesh

from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares


# ============================================================
# Configuration
# ============================================================

WORKSPACE = Path.home() / "pick_place_ws"

DATASET_ROOT = WORKSPACE / "calibration_data"

MODEL_PACKAGE = (
    WORKSPACE
    / "src"
    / "my_moveit_config"
)

URDF_FILE = (
    MODEL_PACKAGE
    / "urdf"
    / "so101_moveit.urdf"
)

# Existing simulation mounting convention.
# Verify this against the actual base mesh and mounting surface.
BASE_HEIGHT_M = 0.0024

MODEL_SAMPLE_COUNT = 80000

MIN_SELECTED_POINTS = 100

MAX_FIT_POINTS = 6000

DISPLAY_WIDTH = 640
DISPLAY_HEIGHT = 480

RNG = np.random.default_rng(42)


# ============================================================
# Dataset discovery
# ============================================================

def discover_captures():

    captures = []

    for file in sorted(
        DATASET_ROOT.rglob("table_plane.json")
    ):

        folder = file.parent.parent

        if not (folder / "COMPLETE").exists():
            continue

        metadata_file = folder / "metadata.json"
        points_file = folder / "points_xyz_m.npy"

        if not metadata_file.exists():
            continue

        if not points_file.exists():
            continue

        metadata = json.loads(
            metadata_file.read_text()
        )

        plane = json.loads(
            file.read_text()
        )

        captures.append({
            "folder": folder,
            "metadata": metadata,
            "plane": plane,
        })

    return captures


def print_captures(captures):

    print()
    print("=" * 70)
    print("SO-101 CAMERA REGISTRATION")
    print("=" * 70)

    for index, capture in enumerate(captures):

        metadata = capture["metadata"]
        plane = capture["plane"]

        registration_file = (
            capture["folder"]
            / "geometry"
            / "camera_to_base.json"
        )

        status = (
            "SAVED"
            if registration_file.exists()
            else "PENDING"
        )

        print(
            f"[{index}] "
            f"{metadata['pose']:16s} "
            f"{metadata['view']:12s} "
            f"RMS {plane['plane_rms_mm']:.3f} mm "
            f"{status}"
        )

        print("    ", capture["folder"].name)

    print("=" * 70)
    print()


# ============================================================
# Load base_link geometry from URDF
# ============================================================

def parse_vector(text, default):

    if text is None:
        return np.array(default, dtype=float)

    return np.array(
        [float(x) for x in text.split()],
        dtype=float,
    )


def resolve_mesh_path(filename):

    prefix = "package://my_moveit_config/"

    if filename.startswith(prefix):

        return MODEL_PACKAGE / filename[len(prefix):]

    if filename.startswith("file://"):

        return Path(filename[7:])

    if filename.startswith("package://"):

        raise RuntimeError(
            f"Unsupported mesh package: {filename}"
        )

    return URDF_FILE.parent / filename


def load_base_mesh():

    root = ET.parse(URDF_FILE).getroot()

    base = root.find("link[@name='base_link']")

    if base is None:

        raise RuntimeError(
            "base_link was not found in the URDF"
        )

    meshes = []

    print()
    print("Loading fixed base geometry")

    for visual in base.findall("visual"):

        mesh_element = visual.find("geometry/mesh")

        if mesh_element is None:
            continue

        filename = mesh_element.get("filename")

        path = resolve_mesh_path(filename)

        if not path.exists():

            raise FileNotFoundError(path)

        print("  Loading:", path.name)

        mesh = trimesh.load(
            str(path),
            force="mesh",
            process=False,
        )

        scale = parse_vector(
            mesh_element.get("scale"),
            [1, 1, 1],
        )

        mesh.vertices = mesh.vertices * scale

        origin = visual.find("origin")

        transform = np.eye(4)

        if origin is not None:

            xyz = parse_vector(
                origin.get("xyz"),
                [0, 0, 0],
            )

            rpy = parse_vector(
                origin.get("rpy"),
                [0, 0, 0],
            )

            transform[:3, :3] = (
                Rotation.from_euler(
                    "xyz",
                    rpy,
                ).as_matrix()
            )

            transform[:3, 3] = xyz

        mesh.apply_transform(transform)

        meshes.append(mesh)

    if not meshes:

        raise RuntimeError(
            "No visual meshes found for base_link"
        )

    combined = trimesh.util.concatenate(meshes)

    print()
    print("Base mesh bounds in mm")
    print(np.round(combined.bounds * 1000.0, 3))

    print()
    print("Base dimensions in mm")
    print(np.round(combined.extents * 1000.0, 3))

    return combined


def sample_base_mesh(mesh):

    np.random.seed(42)

    points, face_ids = trimesh.sample.sample_surface(
        mesh,
        MODEL_SAMPLE_COUNT,
    )

    normals = mesh.face_normals[face_ids]

    return (
        points.astype(np.float64),
        normals.astype(np.float64),
    )


# ============================================================
# Camera to leveled tabletop frame
# ============================================================

def create_table_transform(plane):

    normal = np.array(
        plane["plane_normal_camera"],
        dtype=np.float64,
    )

    length = np.linalg.norm(normal)

    if length < 1e-8:

        raise RuntimeError(
            "Invalid plane normal"
        )

    z_axis = normal / length

    d = float(plane["plane_d_m"]) / length

    # Project the camera's X axis onto the table plane.

    reference = np.array([1.0, 0.0, 0.0])

    x_axis = (
        reference
        - np.dot(reference, z_axis) * z_axis
    )

    if np.linalg.norm(x_axis) < 1e-6:

        reference = np.array([0.0, 1.0, 0.0])

        x_axis = (
            reference
            - np.dot(reference, z_axis) * z_axis
        )

    x_axis /= np.linalg.norm(x_axis)

    y_axis = np.cross(z_axis, x_axis)

    y_axis /= np.linalg.norm(y_axis)

    rotation = np.vstack([
        x_axis,
        y_axis,
        z_axis,
    ])

    transform = np.eye(4)

    transform[:3, :3] = rotation

    transform[2, 3] = d

    return transform


def transform_points(points, transform):

    return (
        points @ transform[:3, :3].T
        + transform[:3, 3]
    )


# ============================================================
# Base pose in leveled tabletop coordinates
# ============================================================

def base_to_table_transform(parameters, base_height):

    x, y, yaw = parameters

    c = np.cos(yaw)
    s = np.sin(yaw)

    transform = np.eye(4)

    transform[:3, :3] = np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0],
    ])

    transform[:3, 3] = [
        x,
        y,
        base_height,
    ]

    return transform


def camera_to_base_transform(
    camera_to_table,
    parameters,
    base_height,
):

    base_to_table = base_to_table_transform(
        parameters,
        base_height,
    )

    return np.linalg.inv(
        base_to_table
    ) @ camera_to_table


# ============================================================
# Create depth visualization
# ============================================================

def create_preview(points_table, valid):

    heights = points_table[:, :, 2]

    normalized = np.clip(
        heights / 0.30,
        0.0,
        1.0,
    )

    normalized = np.nan_to_num(
        normalized,
        nan=0.0,
    )

    preview = cv2.applyColorMap(
        (normalized * 255).astype(np.uint8),
        cv2.COLORMAP_TURBO,
    )

    table = valid & (
        np.abs(heights) < 0.005
    )

    preview[table] = [100, 100, 100]

    preview[valid & (heights < -0.005)] = [
        60, 20, 60
    ]

    preview[~valid] = 0

    return preview


# ============================================================
# Select stationary base geometry
# ============================================================

def select_base_points(
    preview,
    points_table,
    valid,
    max_height,
):

    print()
    print("SELECT FIXED BASE GEOMETRY")
    print()
    print("Draw rectangles around fixed base surfaces.")
    print("SPACE or ENTER confirms each rectangle.")
    print("ESC finishes selection.")
    print()
    print("Exclude moving arm links and the clamp.")
    print()

    scale = 2

    enlarged = cv2.resize(
        preview,
        None,
        fx=scale,
        fy=scale,
        interpolation=cv2.INTER_NEAREST,
    )

    rectangles = cv2.selectROIs(
        "Select fixed base",
        enlarged,
        showCrosshair=True,
        fromCenter=False,
    )

    cv2.destroyWindow("Select fixed base")

    if len(rectangles) == 0:

        raise RuntimeError(
            "No base regions selected"
        )

    mask = np.zeros(
        valid.shape,
        dtype=bool,
    )

    saved_rectangles = []

    for rectangle in rectangles:

        x, y, w, h = [
            int(v / scale)
            for v in rectangle
        ]

        mask[y:y+h, x:x+w] = True

        saved_rectangles.append([
            x, y, w, h
        ])

    heights = points_table[:, :, 2]

    mask &= valid

    # Exclude tabletop and high moving links.

    mask &= heights > 0.004
    mask &= heights < max_height

    selected = points_table[mask]

    if len(selected) < MIN_SELECTED_POINTS:

        raise RuntimeError(
            "Too few valid base points. "
            "Select a larger visible base region."
        )

    print("Selected base points:", len(selected))

    return selected, mask, saved_rectangles


# ============================================================
# Constrained ICP
# ============================================================

def refine_registration(
    observed,
    model_points,
    model_normals,
    initial_parameters,
    base_height,
):

    tree = cKDTree(model_points)

    parameters = initial_parameters.copy()

    if len(observed) > MAX_FIT_POINTS:

        indices = RNG.choice(
            len(observed),
            MAX_FIT_POINTS,
            replace=False,
        )

        observed = observed[indices]

    # Keep this local to the user's initial alignment.

    lower = initial_parameters - np.array([
        0.030,
        0.030,
        np.radians(25.0),
    ])

    upper = initial_parameters + np.array([
        0.030,
        0.030,
        np.radians(25.0),
    ])

    for iteration in range(35):

        base_to_table = base_to_table_transform(
            parameters,
            base_height,
        )

        observed_base = transform_points(
            observed,
            np.linalg.inv(base_to_table),
        )

        distances, indices = tree.query(
            observed_base
        )

        # Progressively reduce accepted distances.

        threshold = max(
            0.008,
            0.025 * (0.92 ** iteration),
        )

        keep = distances < threshold

        if np.count_nonzero(keep) < 50:

            raise RuntimeError(
                "Insufficient correspondences. "
                "Improve the initial alignment."
            )

        source = observed[keep]

        target = model_points[indices[keep]]

        normals = model_normals[indices[keep]]

        def residual(candidate):

            transform = base_to_table_transform(
                candidate,
                base_height,
            )

            source_base = transform_points(
                source,
                np.linalg.inv(transform),
            )

            difference = source_base - target

            # Point-to-plane component.

            surface_error = np.sum(
                difference * normals,
                axis=1,
            )

            # A small point-to-point component reduces
            # sliding on flat surfaces.

            point_error = (
                0.15 * difference.reshape(-1)
            )

            return np.concatenate([
                surface_error,
                point_error,
            ])

        result = least_squares(
            residual,
            parameters,
            bounds=(lower, upper),
            loss="soft_l1",
            f_scale=0.002,
            x_scale=[0.02, 0.02, 0.3],
            max_nfev=20,
        )

        difference = result.x - parameters

        parameters = result.x

        print(
            f"Iteration {iteration + 1:02d} | "
            f"Points {np.count_nonzero(keep):5d} | "
            f"X {parameters[0] * 1000:8.2f} mm | "
            f"Y {parameters[1] * 1000:8.2f} mm | "
            f"Yaw {np.degrees(parameters[2]):8.2f} deg"
        )

        if (
            np.linalg.norm(difference[:2]) < 0.00001
            and abs(difference[2]) < np.radians(0.01)
        ):
            break

    return parameters


# ============================================================
# Registration quality
# ============================================================

def evaluate_registration(
    observed,
    model_points,
    model_normals,
    parameters,
    base_height,
):

    tree = cKDTree(model_points)

    transform = base_to_table_transform(
        parameters,
        base_height,
    )

    observed_base = transform_points(
        observed,
        np.linalg.inv(transform),
    )

    distances, indices = tree.query(observed_base)

    inliers = distances < 0.005

    if not np.any(inliers):

        return {
            "median_mm": float(
                np.median(distances) * 1000
            ),
            "p90_mm": float(
                np.percentile(distances, 90) * 1000
            ),
            "rms_mm": None,
            "inlier_fraction": 0.0,
            "constraint_ratio": 0.0,
        }

    rms = np.sqrt(
        np.mean(distances[inliers] ** 2)
    )

    # Estimate how well the observed surfaces
    # constrain planar translation and yaw.

    p = observed_base[inliers]

    n = model_normals[indices[inliers]]

    jacobian = np.column_stack([
        n[:, 0],
        n[:, 1],
        (
            -p[:, 1] * n[:, 0]
            + p[:, 0] * n[:, 1]
        ) / 0.05,
    ])

    singular = np.linalg.svd(
        jacobian,
        compute_uv=False,
    )

    ratio = 0.0

    if len(singular) == 3 and singular[0] > 1e-9:

        ratio = float(
            singular[-1] / singular[0]
        )

    return {
        "median_mm": float(
            np.median(distances) * 1000.0
        ),
        "p90_mm": float(
            np.percentile(distances, 90) * 1000.0
        ),
        "rms_mm": float(rms * 1000.0),
        "inlier_fraction": float(
            np.mean(inliers)
        ),
        "constraint_ratio": ratio,
    }


# ============================================================
# Top-down alignment visualization
# ============================================================

def top_view(
    observed,
    model_points,
    parameters,
    center,
    base_height,
):

    size = 720

    image = np.full(
        (size, size, 3),
        25,
        dtype=np.uint8,
    )

    # Show 300 mm x 300 mm.

    pixels_per_meter = size / 0.30

    def project(points):

        x = (
            (points[:, 0] - center[0])
            * pixels_per_meter
            + size / 2
        )

        y = (
            -(points[:, 1] - center[1])
            * pixels_per_meter
            + size / 2
        )

        return (
            x.astype(int),
            y.astype(int),
        )

    # Grid at 10 mm intervals.

    for offset in np.arange(
        -0.15,
        0.151,
        0.01,
    ):

        pixel = int(
            size / 2 + offset * pixels_per_meter
        )

        cv2.line(
            image,
            (pixel, 0),
            (pixel, size),
            (45, 45, 45),
            1,
        )

        cv2.line(
            image,
            (0, pixel),
            (size, pixel),
            (45, 45, 45),
            1,
        )

    def draw_points(points, color):

        x, y = project(points)

        keep = (
            (x >= 0)
            & (x < size)
            & (y >= 0)
            & (y < size)
        )

        image[y[keep], x[keep]] = color

    # CAD geometry in orange.

    transform = base_to_table_transform(
        parameters,
        base_height,
    )

    model_table = transform_points(
        model_points,
        transform,
    )

    draw_points(
        model_table,
        (0, 150, 255),
    )

    # Camera observations in cyan.

    draw_points(
        observed,
        (255, 255, 0),
    )

    # Robot coordinate axes.

    axes = np.array([
        [0.0, 0.0, 0.0],
        [0.06, 0.0, 0.0],
        [0.0, 0.06, 0.0],
    ])

    axes = transform_points(
        axes,
        transform,
    )

    x, y = project(axes)

    origin = (int(x[0]), int(y[0]))

    cv2.arrowedLine(
        image,
        origin,
        (int(x[1]), int(y[1])),
        (0, 0, 255),
        3,
    )

    cv2.arrowedLine(
        image,
        origin,
        (int(x[2]), int(y[2])),
        (0, 255, 0),
        3,
    )

    cv2.putText(
        image,
        "X",
        (int(x[1]), int(y[1])),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 0, 255),
        2,
    )

    cv2.putText(
        image,
        "Y",
        (int(x[2]), int(y[2])),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 0),
        2,
    )

    text_lines = [
        "CYAN: RealSense   ORANGE: URDF",
        "Grid spacing: 10 mm",
        f"X: {parameters[0] * 1000:.1f} mm",
        f"Y: {parameters[1] * 1000:.1f} mm",
        f"Yaw: {np.degrees(parameters[2]):.1f} deg",
        "WASD: move | Q/E: rotate",
        "F: fine mode | R: refine ICP",
        "T: reset | S is move down",
        "ENTER: save | ESC: cancel",
    ]

    for i, line in enumerate(text_lines):

        cv2.putText(
            image,
            line,
            (12, 24 + 23 * i),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (235, 235, 235),
            1,
            cv2.LINE_AA,
        )

    return image


# ============================================================
# Camera overlay
# ============================================================

def camera_overlay(
    preview,
    model_points,
    transform,
    intrinsics,
):

    image = preview.copy()

    model_camera = transform_points(
        model_points,
        np.linalg.inv(transform),
    )

    model_camera = model_camera[
        model_camera[:, 2] > 0.01
    ]

    fx = intrinsics["fx"]
    fy = intrinsics["fy"]

    cx = intrinsics["ppx"]
    cy = intrinsics["ppy"]

    u = np.rint(
        fx * model_camera[:, 0]
        / model_camera[:, 2] + cx
    ).astype(int)

    v = np.rint(
        fy * model_camera[:, 1]
        / model_camera[:, 2] + cy
    ).astype(int)

    keep = (
        (u >= 0)
        & (u < image.shape[1])
        & (v >= 0)
        & (v < image.shape[0])
    )

    mask = np.zeros(
        image.shape[:2],
        dtype=np.uint8,
    )

    mask[v[keep], u[keep]] = 255

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        np.ones((3, 3), np.uint8),
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )

    cv2.drawContours(
        image,
        contours,
        -1,
        (0, 255, 255),
        2,
    )

    return cv2.resize(
        image,
        (960, 720),
        interpolation=cv2.INTER_NEAREST,
    )


# ============================================================
# Save camera-to-base transformation
# ============================================================

def save_registration(
    capture,
    transform,
    parameters,
    quality,
    regions,
    top_image,
    overlay,
    observed,
    base_height,
):

    folder = capture["folder"] / "geometry"

    metadata = capture["metadata"]

    result = {

        "pose": metadata["pose"],

        "view": metadata["view"],

        "camera_serial":
            metadata["camera_serial"],

        "created_utc":
            datetime.now(timezone.utc).isoformat(),

        "source_frame":
            "RealSense depth optical frame",

        "target_frame":
            "base_link",

        "units":
            "meters",

        "base_height_m":
            base_height,

        "camera_to_base":
            transform.tolist(),

        "base_to_camera":
            np.linalg.inv(transform).tolist(),

        "translation_m":
            transform[:3, 3].tolist(),

        "rotation_matrix":
            transform[:3, :3].tolist(),

        "quaternion_xyzw":
            Rotation.from_matrix(
                transform[:3, :3]
            ).as_quat().tolist(),

        "base_pose_in_table_frame": {
            "x_m": float(parameters[0]),
            "y_m": float(parameters[1]),
            "yaw_deg": float(
                np.degrees(parameters[2])
            ),
        },

        "selected_regions":
            regions,

        "quality":
            quality,

        "validation_status":
            "candidate_requires_review",
    }

    with open(
        folder / "camera_to_base.json",
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            result,
            file,
            indent=4,
            allow_nan=False,
        )

    np.save(
        folder / "camera_to_base.npy",
        transform,
    )

    np.save(
        folder / "selected_base_points_table_m.npy",
        observed,
    )

    cv2.imwrite(
        str(folder / "registration_top.png"),
        top_image,
    )

    cv2.imwrite(
        str(folder / "registration_overlay.png"),
        overlay,
    )

    print()
    print("Saved registration:", folder)
    print()
    print("Camera-to-base transformation")
    print(np.round(transform, 6))


# ============================================================
# Interactive registration
# ============================================================

def register_capture(capture, base_height):

    folder = capture["folder"]

    metadata = capture["metadata"]

    plane = capture["plane"]

    print()
    print("Processing:", folder)

    mesh = load_base_mesh()

    model_points, model_normals = (
        sample_base_mesh(mesh)
    )

    print()
    print(
        "Predicted bottom of base relative to table:",
        round(
            (mesh.bounds[0, 2] + base_height)
            * 1000,
            3,
        ),
        "mm",
    )

    points_camera = np.load(
        folder / "points_xyz_m.npy"
    ).astype(np.float64)

    valid = (
        np.all(np.isfinite(points_camera), axis=2)
        & (points_camera[:, :, 2] > 0.10)
        & (points_camera[:, :, 2] < 2.50)
    )

    points_camera[~valid] = np.nan

    camera_to_table = create_table_transform(
        plane
    )

    points_table = transform_points(
        points_camera,
        camera_to_table,
    )

    preview = create_preview(
        points_table,
        valid,
    )

    max_height = (
        mesh.bounds[1, 2]
        + base_height
        + 0.008
    )

    observed, mask, regions = select_base_points(
        preview,
        points_table,
        valid,
        max_height,
    )

    selection_image = preview.copy()

    selection_image[mask] = [255, 255, 0]

    cv2.imwrite(
        str(folder / "geometry" / "base_selection.png"),
        selection_image,
    )

    observed_center = np.median(
        observed[:, :2],
        axis=0,
    )

    model_center = np.mean(
        mesh.bounds[:, :2],
        axis=0,
    )

    initial = np.array([
        observed_center[0] - model_center[0],
        observed_center[1] - model_center[1],
        0.0,
    ])

    parameters = initial.copy()

    fine_mode = False

    print()
    print("W / S : Move up / down")
    print("A / D : Move left / right")
    print("Q / E : Rotate")
    print("F     : Toggle fine adjustment")
    print("R     : Run ICP")
    print("T     : Reset")
    print("ENTER : Save candidate registration")
    print("ESC   : Cancel")
    print()

    while True:

        transform = camera_to_base_transform(
            camera_to_table,
            parameters,
            base_height,
        )

        top_image = top_view(
            observed,
            model_points,
            parameters,
            observed_center,
            base_height,
        )

        overlay = camera_overlay(
            preview,
            model_points,
            transform,
            metadata["depth_intrinsics"],
        )

        cv2.imshow(
            "1 - Top view alignment",
            top_image,
        )

        cv2.imshow(
            "2 - Camera overlay",
            overlay,
        )

        key = cv2.waitKey(50) & 0xFF

        step = 0.0005 if fine_mode else 0.005

        angle = np.radians(
            0.5 if fine_mode else 5.0
        )

        if key == ord("w"):

            parameters[1] += step

        elif key == ord("s"):

            parameters[1] -= step

        elif key == ord("a"):

            parameters[0] -= step

        elif key == ord("d"):

            parameters[0] += step

        elif key == ord("q"):

            parameters[2] += angle

        elif key == ord("e"):

            parameters[2] -= angle

        elif key == ord("f"):

            fine_mode = not fine_mode

            print("Fine mode:", fine_mode)

        elif key == ord("t"):

            parameters = initial.copy()

            print("Alignment reset")

        elif key == ord("r"):

            try:

                parameters = refine_registration(
                    observed,
                    model_points,
                    model_normals,
                    parameters,
                    base_height,
                )

                quality = evaluate_registration(
                    observed,
                    model_points,
                    model_normals,
                    parameters,
                    base_height,
                )

                print()
                print("REGISTRATION QUALITY")
                print(json.dumps(quality, indent=4))

            except RuntimeError as error:

                print("ICP failed:", error)

        elif key in (10, 13):

            quality = evaluate_registration(
                observed,
                model_points,
                model_normals,
                parameters,
                base_height,
            )

            print()
            print("FINAL REGISTRATION QUALITY")
            print(json.dumps(quality, indent=4))

            if (
                quality["inlier_fraction"] < 0.70
                or quality["median_mm"] > 3.0
                or quality["constraint_ratio"] < 0.03
            ):

                print()
                print(
                    "WARNING: Weak or uncertain alignment."
                )

                print(
                    "Saving as an unverified candidate."
                )

            save_registration(
                capture,
                transform,
                parameters,
                quality,
                regions,
                top_image,
                overlay,
                observed,
                base_height,
            )

            break

        elif key == 27:

            print("Registration cancelled")
            break

    cv2.destroyAllWindows()


# ============================================================
# Entry point
# ============================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--list",
        action="store_true",
    )

    parser.add_argument(
        "--index",
        type=int,
    )

    parser.add_argument(
        "--base-height-mm",
        type=float,
        default=BASE_HEIGHT_M * 1000.0,
    )

    args = parser.parse_args()

    captures = discover_captures()

    if not captures:

        raise RuntimeError(
            "No calibrated table planes found"
        )

    print_captures(captures)

    if args.list:
        return

    index = args.index

    if index is None:

        index = int(
            input("Enter capture index: ")
        )

    if not 0 <= index < len(captures):

        raise ValueError(
            "Invalid capture index"
        )

    register_capture(
        captures[index],
        args.base_height_mm / 1000.0,
    )


if __name__ == "__main__":
    main()