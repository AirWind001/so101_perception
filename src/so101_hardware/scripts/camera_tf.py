#!/usr/bin/env python3
"""Measure the fixed A4 board or replay a saved base_link -> camera_link TF."""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

# This specific print measures 94 mm on the ruler and 60 mm per black square.
# Board coordinates in mm, centered on the trimmed edge between the front feet.
CENTERS = [(91, 0), (144, 98.5), (144, -98.5), (42, 98.5), (42, -98.5)]
BOARD = np.array([[[64.635 + .94*x + dx, .94*y + dy, -2.4]
                   for dx, dy in [(30,30), (30,-30), (-30,-30), (-30,30)]]
                  for x, y in CENTERS], dtype=float) / 1000


def markers(gray):
    ar = cv2.aruco
    dictionary = ar.getPredefinedDictionary(ar.DICT_APRILTAG_36h11)
    if hasattr(ar, 'ArucoDetector'):
        params = ar.DetectorParameters()
        params.cornerRefinementMethod = ar.CORNER_REFINE_APRILTAG
        corners, ids, _ = ar.ArucoDetector(dictionary, params).detectMarkers(gray)
    else:
        params = ar.DetectorParameters_create()
        params.cornerRefinementMethod = ar.CORNER_REFINE_APRILTAG
        corners, ids, _ = ar.detectMarkers(gray, dictionary, parameters=params)
    if ids is None or len(set(ids.ravel())) != len(ids):
        return {}
    return {int(k): c.reshape(4, 2) for k, c in zip(ids.ravel(), corners) if 0 <= k < 5}


def estimate(frames, K, D):
    ids = sorted(set.intersection(*(set(f) for f in frames)))
    if len(ids) < 3 or np.linalg.matrix_rank(
            BOARD[ids].mean(axis=1)[:, :2] - BOARD[ids[0]].mean(axis=0)[:2]) < 2:
        raise ValueError('Need three non-collinear tag centers or more')
    uv = np.array([np.vstack([f[k] for k in ids]) for f in frames], dtype=float)
    if np.std(uv, axis=0).max() > 1.0:
        raise ValueError('Camera or tags moving')
    xy = np.median(uv, axis=0)
    xyz = BOARD[ids].reshape(-1, 3)
    ok, r, t, keep = cv2.solvePnPRansac(
        xyz, xy, K, D, iterationsCount=500, reprojectionError=1.6, confidence=.999)
    if not ok or keep is None:
        raise ValueError('Pose estimation failed')
    idx = keep.ravel()
    for _ in range(3):
        if len(idx) < 10 or np.count_nonzero(np.bincount(idx//4) >= 3) < 3:
            raise ValueError('Too few reliable corners')
        r, t = cv2.solvePnPRefineLM(xyz[idx], xy[idx], K, D, r, t)
        err = np.linalg.norm(cv2.projectPoints(xyz, r, t, K, D)[0].reshape(-1, 2) - xy, axis=1)
        idx = np.flatnonzero(err <= 1.6)
    rms = float(np.sqrt(np.mean(err[idx]**2)))
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(r)[0].T
    T[:3, 3] = -T[:3, :3] @ t.ravel()
    if (len(idx) < 10 or not np.isfinite(rms) or rms > 1.0 or T[2, 3] <= 0 or
            np.min((xyz @ T[:3, :3] + t.ravel())[:, 2]) <= 0):
        raise ValueError('Inconsistent board pose')
    return T, ids, len(idx), rms


def matrix(transform):
    p, q = transform.translation, transform.rotation
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    m[:3, 3] = [p.x, p.y, p.z]
    return m


def measure(node):
    buf = Buffer()
    listener = TransformListener(buf, node)
    bridge = CvBridge()
    messages = {}
    for name, typ in [('camera_info', CameraInfo), ('image_raw', Image)]:
        node.create_subscription(typ, '/camera/camera/color/' + name,
                                 lambda msg, key=name: messages.update({key: msg}),
                                 qos_profile_sensor_data)
    deadline = time.monotonic() + 35
    frames = []
    reason = 'Waiting for RealSense color stream, camera info and optical TF'
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.25)
        msg = messages.pop('image_raw', None)
        info = messages.get('camera_info')
        if msg is None or info is None:
            continue
        optical = msg.header.frame_id
        if (optical != info.header.frame_id or (msg.width, msg.height) != (info.width, info.height)
                or not buf.can_transform(optical, 'camera_link', rclpy.time.Time())):
            continue
        frame = markers(bridge.imgmsg_to_cv2(msg, 'mono8'))
        frames = (frames + [frame])[-12:]
        reason = 'Visible tag IDs ' + str(sorted(frame))
        if len(frames) < 12:
            continue
        try:
            T, ids, count, rms = estimate(frames, np.array(info.k).reshape(3, 3), np.array(info.d))
        except ValueError as exc:
            reason += ' / ' + str(exc)
            continue
        optical_from_link = buf.lookup_transform(optical, 'camera_link', rclpy.time.Time())
        return dict(parent='base_link', child='camera_link', tags=ids, corners=count,
                    rms_px=rms, optical_frame=optical, base_from_optical_m=T.tolist(),
                    base_from_camera_link_m=(T @ matrix(optical_from_link.transform)).tolist())
    raise RuntimeError(reason + '. Previous file left unchanged.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--measure', action='store_true', help='Measure, save and exit')
    parser.add_argument('--file', type=Path, default=Path.home()/'.config/so101/camera_tf.json')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('so101_camera_tf')
    try:
        if args.measure:
            data = measure(node)
            args.file.parent.mkdir(parents=True, exist_ok=True)
            tmp = args.file.with_suffix('.tmp')
            tmp.write_text(json.dumps(data, indent=2) + '\n')
            tmp.replace(args.file)
            print('Saved', args.file, 'tags', data['tags'], 'corners', data['corners'],
                  'RMS pixels', round(data['rms_px'], 3), flush=True)
            return
        data = json.loads(args.file.read_text())
        T = np.array(data['base_from_camera_link_m'])
        if (data['parent'], data['child']) != ('base_link', 'camera_link') or T.shape != (4, 4) or not np.isfinite(T).all():
            raise ValueError('Invalid camera transform')
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = data['parent'], data['child']
        msg.header.stamp = node.get_clock().now().to_msg()
        p, q = msg.transform.translation, msg.transform.rotation
        p.x, p.y, p.z = T[:3, 3].tolist()
        q.x, q.y, q.z, q.w = Rotation.from_matrix(T[:3, :3]).as_quat().tolist()
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(msg)
        print('Publishing base_link -> camera_link from', args.file, flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
