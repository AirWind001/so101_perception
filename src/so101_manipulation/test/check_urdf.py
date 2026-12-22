"""Forward-kinematics check of the C++ path using the actual URDF transforms."""

from math import cos, sin, dist
from pathlib import Path
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET


def numbers(text):
    return tuple(float(x) for x in text.split())


def transform(origin, point, angle=0.0):
    roll, pitch, yaw = numbers(origin.get("rpy"))
    x, y, z = point
    x, y = cos(angle) * x - sin(angle) * y, sin(angle) * x + cos(angle) * y
    y, z = cos(roll) * y - sin(roll) * z, sin(roll) * y + cos(roll) * z
    x, z = cos(pitch) * x + sin(pitch) * z, cos(pitch) * z - sin(pitch) * x
    x, y = cos(yaw) * x - sin(yaw) * y, sin(yaw) * x + cos(yaw) * y
    return tuple(a + b for a, b in zip((x, y, z), numbers(origin.get("xyz"))))


package = Path(__file__).resolve().parents[1]
urdf = package / "urdf/so101_new_calib.urdf"
robot = ET.parse(urdf)
world = ET.parse(package / "worlds/table.sdf")
joints = [
    robot.find(f"joint[@name='{n}']")
    for n in (
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    )
]
for joint in joints:
    assert numbers(joint.find("axis").get("xyz")) == (0, 0, 1)
for mesh in robot.iter("mesh"):
    data = (urdf.parent / mesh.get("filename")).read_bytes()
    assert len(data) == 84 + 50 * struct.unpack_from("<I", data, 80)[0]


def fk(angles, point):
    for joint, angle in reversed(list(zip(joints, angles))):
        point = transform(joint.find("origin"), point, angle)
    x, y, z = point
    return x, y, z + 0.0024


cube = world.find("world/model[@name='cube']")
assert numbers(cube.findtext("link/collision/geometry/box/size")) == (0.025,) * 3
x0, y0, _ = numbers(cube.findtext("pose"))[:3]
goal = (0.21204038, -0.1, 0.0125)
lines = subprocess.check_output([sys.argv[1], "--dump"], text=True).splitlines()
for line in lines:
    step, *angles = line.rsplit(" ", 6)
    q = tuple(map(float, angles))
    if step == "fold before centering":
        assert abs(q[0] + 0.09206) < 0.0001 and abs(q[4] - 1.54287) < 0.0001
    for angle, joint in zip(q, joints):
        limits = joint.find("limit")
        assert float(limits.get("lower")) <= angle <= float(limits.get("upper"))
    # Follow the open-finger clearance as it is taken up during the pinch.
    gap = 0.0015 * (q[5] * 180 / 3.141592653589793 - 7.26) / (25 - 7.26)
    p = fk(q[:5], (0.0046 + gap, 0, -0.098))
    if step in ("close", "grasp dwell"):
        assert dist(p, (x0, y0, 0.0125)) < 0.0005, p
    if step == "turn right":
        assert abs(p[2] - 0.0575) < 0.0005, p
    if step in ("open", "release dwell"):
        assert dist(p, goal) < 0.0005, p
    # Tip points from the inner edges of the two jaw meshes.
    assert fk(q[:5], (-0.010, 0, -0.10443))[2] > 0.002
    assert fk(q, (-0.010, -0.082, 0.0189))[2] > 0.002
print("URDF, mesh sizes, approach, lift, turn and release passed")
