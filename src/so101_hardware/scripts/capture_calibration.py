#!/usr/bin/env python3

import json
import threading
import time
import socket
import warnings

from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import pyrealsense2 as rs

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


# ============================================================
# Configuration
# ============================================================

OUTPUT_DIR = Path.home() / "pick_place_ws" / "calibration_data"

WIDTH = 640
HEIGHT = 480
FPS = 30

CAPTURE_FRAMES = 30

HTTP_HOST = "127.0.0.1"
HTTP_PORT = 8765

MAX_JOINT_AGE_NS = 100_000_000
MAX_JOINT_MOVEMENT_DEG = 0.5

JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

CAPTURE_OPTIONS = {
    "1": ("table_contact", "side"),
    "2": ("table_contact", "diagonal"),
    "3": ("table_contact", "overhead"),
    "4": ("sitting", "side"),
    "5": ("sitting", "diagonal"),
    "6": ("sitting", "overhead"),
    "7": ("validation", "side"),
    "8": ("validation", "diagonal"),
    "9": ("validation", "overhead"),
}


# ============================================================
# Shared preview data
# ============================================================

preview_lock = threading.Lock()
preview_jpeg = None
preview_status = "Starting camera"

stop_event = threading.Event()


def set_status(message):
    global preview_status

    with preview_lock:
        preview_status = message

    print(message, flush=True)


# ============================================================
# ROS joint state subscriber
# ============================================================

class JointReader(Node):

    def __init__(self):

        super().__init__("so101_calibration_reader")

        self.history = deque(maxlen=300)
        self.lock = threading.Lock()

        self.subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            qos_profile_sensor_data,
        )

    def joint_callback(self, msg):

        if len(msg.name) != len(msg.position):
            return

        positions = dict(zip(msg.name, msg.position))

        if not all(name in positions for name in JOINT_NAMES):
            return

        q = np.array(
            [positions[name] for name in JOINT_NAMES],
            dtype=np.float64,
        )

        if not np.all(np.isfinite(q)):
            return

        stamp_ns = (
            int(msg.header.stamp.sec) * 1_000_000_000
            + int(msg.header.stamp.nanosec)
        )

        sample = {
            "stamp_ns": stamp_ns,
            "arrival_ns": time.time_ns(),
            "position": q,
        }

        with self.lock:
            self.history.append(sample)

    def latest(self):

        with self.lock:

            if not self.history:
                return None

            return self.history[-1]

    def nearest(self, timestamp_ns):

        with self.lock:

            if not self.history:
                return None

            return min(
                self.history,
                key=lambda s: abs(
                    s["stamp_ns"] - timestamp_ns
                ),
            )

    def samples_between(self, start_ns, end_ns):

        with self.lock:

            return [
                sample
                for sample in self.history
                if start_ns <= sample["stamp_ns"] <= end_ns
            ]


# ============================================================
# Camera intrinsics
# ============================================================

def intrinsics_to_dict(intrinsics):

    return {
        "width": intrinsics.width,
        "height": intrinsics.height,
        "fx": intrinsics.fx,
        "fy": intrinsics.fy,
        "ppx": intrinsics.ppx,
        "ppy": intrinsics.ppy,
        "distortion_model": str(intrinsics.model),
        "distortion_coefficients": list(
            intrinsics.coeffs
        ),
    }


# ============================================================
# Browser preview
# ============================================================

HTML_PAGE = """
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SO-101 | RealSense Calibration</title>

<style>

body {
    background: #10161e;
    color: #e9eef6;
    font-family: Arial, sans-serif;
    margin: 0;
    padding: 24px;
}

.container {
    max-width: 1400px;
    margin: auto;
}

h1 {
    font-size: 26px;
    margin-bottom: 5px;
}

.subtitle {
    color: #9aaec3;
    margin-bottom: 24px;
}

img {
    width: 100%;
    border-radius: 10px;
    display: block;
    background: black;
}

.status {
    padding: 16px;
    margin-top: 16px;
    background: #1c2836;
    border-radius: 10px;
    color: #7ee2bc;
    font-size: 18px;
}

.info {
    margin-top: 20px;
    color: #afc1d5;
    line-height: 1.6;
}

table {
    width: 100%;
    border-collapse: collapse;
    margin-top: 18px;
    background: #182330;
    border-radius: 10px;
}

th, td {
    padding: 12px;
    text-align: left;
    border-bottom: 1px solid #304052;
}

th {
    color: #8ab7ec;
}

</style>
</head>

<body>

<div class="container">

<h1>SO-101 | RealSense Calibration</h1>

<div class="subtitle">
Read-only camera and joint feedback
</div>

<img id="camera" alt="Waiting for camera">

<div class="status" id="status">
Connecting...
</div>

<table>
<thead>
<tr>
<th>Joint</th>
<th>Radians</th>
<th>Degrees</th>
</tr>
</thead>
<tbody id="joints"></tbody>
</table>

<div class="info">
Left image &mdash; RGB camera<br>
Right image &mdash; Aligned depth<br>
Black depth pixels indicate missing measurements.<br>
Use the Jetson terminal to capture a dataset.
</div>

</div>

<script>

const image = document.getElementById("camera");

function refreshImage() {
    image.src = "/frame.jpg?t=" + Date.now();
}

image.onload = () => setTimeout(refreshImage, 125);
image.onerror = () => setTimeout(refreshImage, 1000);

refreshImage();

async function refreshData() {

    try {

        const response = await fetch(
            "/status.json",
            {cache: "no-store"}
        );

        const data = await response.json();

        document.getElementById("status").textContent =
            data.status;

        let rows = "";

        for (const joint of data.joints) {

            rows +=
                "<tr><td>" + joint.name +
                "</td><td>" + joint.radians.toFixed(4) +
                "</td><td>" + joint.degrees.toFixed(2) +
                "&deg;</td></tr>";
        }

        document.getElementById("joints").innerHTML = rows;

    } catch (error) {

        document.getElementById("status").textContent =
            "Connection interrupted";
    }

    setTimeout(refreshData, 300);
}

refreshData();

</script>

</body>
</html>
"""


class PreviewHandler(BaseHTTPRequestHandler):

    def reply(self, content, content_type, code=200):

        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()

        try:
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):

        path = self.path.split("?")[0]

        if path == "/":

            self.reply(
                HTML_PAGE.encode("utf-8"),
                "text/html; charset=utf-8",
            )

        elif path == "/frame.jpg":

            with preview_lock:
                jpeg = preview_jpeg

            if jpeg is None:

                self.reply(
                    b"Camera not ready",
                    "text/plain",
                    503,
                )
                return

            self.reply(jpeg, "image/jpeg")

        elif path == "/status.json":

            with preview_lock:
                status = preview_status

            sample = self.server.joint_reader.latest()

            joints = []

            if sample is not None:

                age_ns = abs(
                    time.time_ns() - sample["stamp_ns"]
                )

                if age_ns > MAX_JOINT_AGE_NS:

                    status += " | Joint states stale"

                else:

                    for name, angle in zip(
                        JOINT_NAMES,
                        sample["position"],
                    ):

                        joints.append({
                            "name": name,
                            "radians": float(angle),
                            "degrees": float(
                                np.degrees(angle)
                            ),
                        })

            else:

                status += " | Waiting for /joint_states"

            content = json.dumps({
                "status": status,
                "joints": joints,
            }).encode("utf-8")

            self.reply(content, "application/json")

        else:

            self.reply(b"Not found", "text/plain", 404)

    def log_message(self, format, *args):
        pass


# ============================================================
# RealSense camera
# ============================================================

class Camera:

    def __init__(self):

        self.pipeline = rs.pipeline()

        config = rs.config()

        config.enable_stream(
            rs.stream.depth,
            WIDTH,
            HEIGHT,
            rs.format.z16,
            FPS,
        )

        config.enable_stream(
            rs.stream.color,
            WIDTH,
            HEIGHT,
            rs.format.bgr8,
            FPS,
        )

        self.profile = self.pipeline.start(config)

        device = self.profile.get_device()

        self.camera_name = device.get_info(
            rs.camera_info.name
        )

        self.serial_number = device.get_info(
            rs.camera_info.serial_number
        )

        self.depth_scale = (
            device.first_depth_sensor().get_depth_scale()
        )

        color_profile = self.profile.get_stream(
            rs.stream.color
        ).as_video_stream_profile()

        depth_profile = self.profile.get_stream(
            rs.stream.depth
        ).as_video_stream_profile()

        self.color_intrinsics = (
            color_profile.get_intrinsics()
        )

        self.depth_intrinsics = (
            depth_profile.get_intrinsics()
        )

        extrinsics = depth_profile.get_extrinsics_to(
            color_profile
        )

        self.depth_to_color = {
            "rotation_column_major": list(
                extrinsics.rotation
            ),
            "translation_m": list(
                extrinsics.translation
            ),
        }

        self.align = rs.align(rs.stream.color)

        self.pointcloud = rs.pointcloud()

        print()
        print("Camera:", self.camera_name)
        print("Serial:", self.serial_number)
        print("Depth scale:", self.depth_scale)
        print("Color intrinsics:", self.color_intrinsics)
        print("Depth intrinsics:", self.depth_intrinsics)
        print()

        # Allow exposure to settle.

        for _ in range(30):
            self.pipeline.wait_for_frames(5000)

    def get_frame(self, calculate_points=False):

        frames = self.pipeline.wait_for_frames(5000)

        host_time_ns = time.time_ns()

        raw_depth_frame = frames.get_depth_frame()
        raw_color_frame = frames.get_color_frame()

        if not raw_depth_frame or not raw_color_frame:
            raise RuntimeError("Missing RealSense frame")

        aligned = self.align.process(frames)

        aligned_depth_frame = aligned.get_depth_frame()
        color_frame = aligned.get_color_frame()

        if not aligned_depth_frame or not color_frame:
            raise RuntimeError("Alignment failed")

        color = np.asanyarray(
            color_frame.get_data()
        ).copy()

        raw_depth = np.asanyarray(
            raw_depth_frame.get_data()
        ).copy()

        aligned_depth = np.asanyarray(
            aligned_depth_frame.get_data()
        ).copy()

        points_xyz = None

        if calculate_points:

            points = self.pointcloud.calculate(
                raw_depth_frame
            )

            points_xyz = (
                np.asanyarray(points.get_vertices())
                .view(np.float32)
                .reshape(HEIGHT, WIDTH, 3)
                .copy()
            )

        return {
            "color": color,
            "raw_depth": raw_depth,
            "aligned_depth": aligned_depth,
            "points_xyz": points_xyz,
            "host_time_ns": host_time_ns,
            "depth_timestamp_ms":
                raw_depth_frame.get_timestamp(),
            "color_timestamp_ms":
                raw_color_frame.get_timestamp(),
            "timestamp_domain": str(
                raw_depth_frame.get_frame_timestamp_domain()
            ),
            "frame_number":
                raw_depth_frame.get_frame_number(),
        }

    def stop(self):
        self.pipeline.stop()


# ============================================================
# Generate browser preview
# ============================================================

def update_preview(frame, depth_scale):

    global preview_jpeg

    color = frame["color"].copy()

    depth = (
        frame["aligned_depth"].astype(np.float32)
        * depth_scale
    )

    # Preview range of 0.2 to 1.5 meters.

    normalized = np.clip(
        (depth - 0.2) / 1.3,
        0.0,
        1.0,
    )

    depth_image = cv2.applyColorMap(
        ((1.0 - normalized) * 255).astype(np.uint8),
        cv2.COLORMAP_TURBO,
    )

    depth_image[depth <= 0] = 0

    cv2.putText(
        color,
        "RGB",
        (18, 34),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0, 255, 0),
        2,
    )

    cv2.putText(
        depth_image,
        "DEPTH",
        (18, 34),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (255, 255, 255),
        2,
    )

    preview = np.hstack([color, depth_image])

    success, encoded = cv2.imencode(
        ".jpg",
        preview,
        [cv2.IMWRITE_JPEG_QUALITY, 82],
    )

    if success:

        with preview_lock:
            preview_jpeg = encoded.tobytes()


# ============================================================
# Save calibration capture
# ============================================================

def save_capture(
    camera,
    node,
    frames,
    pose_name,
    view_name,
):

    start_ns = frames[0]["host_time_ns"]
    end_ns = frames[-1]["host_time_ns"]

    # Give ROS time to deliver samples around the final frame.

    time.sleep(0.12)

    if node.count_publishers("/joint_states") != 1:

        raise RuntimeError(
            "Expected exactly one /joint_states publisher"
        )

    joint_samples = node.samples_between(
        start_ns,
        end_ns,
    )

    if len(joint_samples) < 8:

        raise RuntimeError(
            "Insufficient joint feedback during capture"
        )

    all_positions = np.stack([
        sample["position"]
        for sample in joint_samples
    ])

    movement_deg = np.degrees(
        np.ptp(all_positions, axis=0)
    )

    if np.max(movement_deg) > MAX_JOINT_MOVEMENT_DEG:

        raise RuntimeError(
            "Robot moved during capture. Maximum change: "
            f"{np.max(movement_deg):.3f} degrees"
        )

    matched_positions = []
    matched_stamps = []
    time_errors_ms = []

    for frame in frames:

        sample = node.nearest(frame["host_time_ns"])

        if sample is None:
            raise RuntimeError("No matching joint reading")

        error_ns = abs(
            sample["stamp_ns"] - frame["host_time_ns"]
        )

        if error_ns > MAX_JOINT_AGE_NS:

            raise RuntimeError(
                "Joint state timing error exceeds 100 ms"
            )

        matched_positions.append(
            sample["position"]
        )

        matched_stamps.append(
            sample["stamp_ns"]
        )

        time_errors_ms.append(error_ns / 1e6)

    raw_depth = np.stack([
        frame["raw_depth"]
        for frame in frames
    ])

    aligned_depth = np.stack([
        frame["aligned_depth"]
        for frame in frames
    ])

    middle = frames[len(frames) // 2]

    if middle["points_xyz"] is None:

        raise RuntimeError("Missing point cloud")

    depth_m = (
        aligned_depth.astype(np.float32)
        * camera.depth_scale
    )

    depth_m[depth_m == 0] = np.nan

    with warnings.catch_warnings():

        warnings.simplefilter("ignore", RuntimeWarning)

        median_depth = np.nanmedian(
            depth_m,
            axis=0,
        )

    valid_count = np.sum(
        np.isfinite(depth_m),
        axis=0,
    )

    median_depth[valid_count < len(frames) // 2] = np.nan

    valid_fraction = float(
        np.mean(np.isfinite(median_depth))
    )

    timestamp = datetime.now(
        timezone.utc
    ).strftime("%Y%m%dT%H%M%S_%fZ")

    folder = (
        OUTPUT_DIR /
        pose_name /
        view_name /
        timestamp
    )

    folder.mkdir(parents=True, exist_ok=False)

    if not cv2.imwrite(
        str(folder / "color.png"),
        middle["color"],
    ):
        raise RuntimeError("Failed to save color image")

    if not cv2.imwrite(
        str(folder / "depth_aligned.png"),
        middle["aligned_depth"],
    ):
        raise RuntimeError("Failed to save depth image")

    depth_visual = np.nan_to_num(
        median_depth,
        nan=0.0,
    )

    depth_visual = np.clip(
        (depth_visual - 0.2) / 1.3,
        0.0,
        1.0,
    )

    depth_visual = cv2.applyColorMap(
        ((1.0 - depth_visual) * 255).astype(np.uint8),
        cv2.COLORMAP_TURBO,
    )

    depth_visual[~np.isfinite(median_depth)] = 0

    if not cv2.imwrite(
        str(folder / "depth_preview.png"),
        depth_visual,
    ):
        raise RuntimeError("Failed to save depth preview")

    np.save(
        folder / "median_depth_m.npy",
        median_depth,
    )

    np.save(
        folder / "points_xyz_m.npy",
        middle["points_xyz"],
    )

    np.savez_compressed(
        folder / "capture.npz",

        raw_depth=raw_depth,

        aligned_depth=aligned_depth,

        joint_positions_rad=np.stack(
            matched_positions
        ),

        joint_stamp_ns=np.array(
            matched_stamps,
            dtype=np.int64,
        ),

        frame_host_time_ns=np.array([
            frame["host_time_ns"]
            for frame in frames
        ], dtype=np.int64),

        camera_depth_timestamp_ms=np.array([
            frame["depth_timestamp_ms"]
            for frame in frames
        ]),

        camera_color_timestamp_ms=np.array([
            frame["color_timestamp_ms"]
            for frame in frames
        ]),

        frame_numbers=np.array([
            frame["frame_number"]
            for frame in frames
        ]),

        all_joint_positions_rad=all_positions,

        all_joint_stamps_ns=np.array([
            sample["stamp_ns"]
            for sample in joint_samples
        ], dtype=np.int64),
    )

    joint_median = np.median(
        all_positions,
        axis=0,
    )

    metadata = {

        "pose": pose_name,

        "view": view_name,

        "time_utc": timestamp,

        "camera_name": camera.camera_name,

        "camera_serial": camera.serial_number,

        "depth_scale_m": camera.depth_scale,

        "depth_intrinsics": intrinsics_to_dict(
            camera.depth_intrinsics
        ),

        "color_intrinsics": intrinsics_to_dict(
            camera.color_intrinsics
        ),

        "depth_to_color": camera.depth_to_color,

        "camera_timestamp_domain":
            middle["timestamp_domain"],

        "number_of_frames": len(frames),

        "capture_duration_s":
            (end_ns - start_ns) / 1e9,

        "joint_names": JOINT_NAMES,

        "joint_positions_rad":
            joint_median.tolist(),

        "joint_positions_deg":
            np.degrees(joint_median).tolist(),

        "joint_movement_deg":
            movement_deg.tolist(),

        "max_joint_time_difference_ms":
            float(max(time_errors_ms)),

        "valid_depth_fraction":
            valid_fraction,

        "point_cloud_frame":
            "RealSense depth optical frame",

        "point_cloud_units": "meters",

        "depth_image_units":
            "Raw integer multiplied by depth_scale_m",

        "joint_time_matching":
            "Nearest ROS timestamp to camera host receipt time",
    }

    with open(
        folder / "metadata.json",
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            metadata,
            file,
            indent=4,
            allow_nan=False,
        )

    # Written last so incomplete captures are recognizable.

    (folder / "COMPLETE").write_text(
        "Capture saved successfully\n"
    )

    print()
    print("=" * 55)
    print("CAPTURE SAVED")
    print("=" * 55)
    print("Folder:", folder)
    print("Pose:", pose_name)
    print("View:", view_name)
    print("Frames:", len(frames))
    print("Joint samples:", len(joint_samples))

    print(
        "Valid depth:",
        f"{valid_fraction * 100:.1f}%",
    )

    print(
        "Maximum joint movement:",
        f"{np.max(movement_deg):.3f} degrees",
    )

    print(
        "Maximum time difference:",
        f"{max(time_errors_ms):.1f} ms",
    )

    print()

    for name, value in zip(
        JOINT_NAMES,
        np.degrees(joint_median),
    ):

        print(f"{name:20s} {value:9.3f} deg")

    print("=" * 55)
    print()

    set_status(
        f"Saved {pose_name} / {view_name}"
    )


# ============================================================
# Terminal controls
# ============================================================

capture_lock = threading.Lock()
capture_request = None
capture_busy = False


def keyboard_loop():

    global capture_request

    while not stop_event.is_set():

        try:

            command = input().strip().lower()

        except EOFError:

            stop_event.set()
            break

        if command == "q":

            stop_event.set()
            break

        if command not in CAPTURE_OPTIONS:

            print("Enter 1-9 to capture or q to quit")
            continue

        with capture_lock:

            if capture_request is not None or capture_busy:

                print("Capture already in progress")
                continue

            capture_request = CAPTURE_OPTIONS[command]


# ============================================================
# Main
# ============================================================

def main():

    global capture_request
    global capture_busy

    rclpy.init()

    node = JointReader()

    ros_thread = threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True,
    )

    ros_thread.start()

    camera = None
    server = None

    try:

        camera = Camera()

        server = ThreadingHTTPServer(
            (HTTP_HOST, HTTP_PORT),
            PreviewHandler,
        )

        server.joint_reader = node

        web_thread = threading.Thread(
            target=server.serve_forever,
            daemon=True,
        )

        web_thread.start()

        input_thread = threading.Thread(
            target=keyboard_loop,
            daemon=True,
        )

        input_thread.start()

        print()
        print("=" * 55)
        print("SO-101 CALIBRATION CAPTURE")
        print("=" * 55)
        print()
        print("Preview: http://127.0.0.1:8765")
        print()
        print("1  Table contact - Side")
        print("2  Table contact - Diagonal")
        print("3  Table contact - Overhead")
        print()
        print("4  Sitting - Side")
        print("5  Sitting - Diagonal")
        print("6  Sitting - Overhead")
        print()
        print("7  Validation - Side")
        print("8  Validation - Diagonal")
        print("9  Validation - Overhead")
        print()
        print("q  Quit")
        print()
        print("Enter a number followed by Enter.")
        print("=" * 55)
        print()

        set_status("Live preview ready")

        preview_time = 0.0

        while rclpy.ok() and not stop_event.is_set():

            frame = camera.get_frame()

            now = time.monotonic()

            if now - preview_time > 0.12:

                update_preview(
                    frame,
                    camera.depth_scale,
                )

                preview_time = now

            with capture_lock:

                request = capture_request

                if request is not None:

                    capture_request = None
                    capture_busy = True

            if request is None:
                continue

            try:

                pose_name, view_name = request

                if node.count_publishers(
                    "/joint_states"
                ) != 1:

                    raise RuntimeError(
                        "Expected exactly one joint publisher"
                    )

                sample = node.latest()

                if sample is None:

                    raise RuntimeError(
                        "No joint states received"
                    )

                if abs(
                    time.time_ns() - sample["stamp_ns"]
                ) > MAX_JOINT_AGE_NS:

                    raise RuntimeError(
                        "Joint feedback is stale"
                    )

                set_status(
                    f"Keep still - {pose_name} / {view_name}"
                )

                # Allow camera and robot to settle.

                for _ in range(30):
                    camera.get_frame()

                frames = []

                for index in range(CAPTURE_FRAMES):

                    frame = camera.get_frame(
                        calculate_points=(
                            index == CAPTURE_FRAMES // 2
                        )
                    )

                    frames.append(frame)

                    if index % 5 == 0:

                        update_preview(
                            frame,
                            camera.depth_scale,
                        )

                set_status("Checking and saving capture")

                save_capture(
                    camera,
                    node,
                    frames,
                    pose_name,
                    view_name,
                )

            except Exception as error:

                set_status(
                    f"Capture failed: {error}"
                )

            finally:

                with capture_lock:
                    capture_busy = False

    except KeyboardInterrupt:

        print("\nStopping capture")

    finally:

        stop_event.set()

        if server is not None:

            server.shutdown()
            server.server_close()

        if camera is not None:
            camera.stop()

        if rclpy.ok():
            rclpy.shutdown()

        ros_thread.join(timeout=2.0)

        node.destroy_node()

        print("Camera released")


if __name__ == "__main__":
    main()