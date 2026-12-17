"""Exercise the hardware binary on a Linux pseudo-terminal, never the robot."""

import fcntl
import json
import termios
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time

NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


def trial(exe, mode, fault=None, launch=False, keys=None):
    master, slave = pty.openpty()
    keyboard, terminal = pty.openpty()
    saved = termios.tcgetattr(terminal)
    stops = []
    resume_at = None
    waiting_for_hold = False

    def control_terminal():
        os.setsid()
        if keys != "no_tty":
            fcntl.ioctl(0, termios.TIOCSCTTY, 0)

    registers = {}
    cal = {}
    writes = []
    goals = []
    for motor, name in enumerate(NAMES, start=1):
        lo, hi = (600, 3496) if motor < 6 else (1200, 2450)
        if motor == 4 and fault == "short_range":
            lo, hi = 1548, 2548
        if motor == 5:
            lo, hi = 0, 4095
        cal[name] = dict(id=motor, range_min=lo, range_max=hi, drive_mode=0, homing_offset=-32)
        b = registers[motor] = bytearray(90)
        struct.pack_into("<HB", b, 3, 777, motor)
        struct.pack_into("<HH", b, 9, lo, hi)
        struct.pack_into("<H", b, 31, 2048 + (33 if fault == "offset" else 32))
        struct.pack_into("<H", b, 48, 500)
        struct.pack_into("<H", b, 56, 2048 if motor < 6 else 1570)
        b[63] = 65 if fault == "hot" else 30
        b[40] = int(mode == "release")
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "follower.json"
        path.write_text(json.dumps(cal))
        port = os.ttyname(slave)
        if launch:
            cmd = [
                "ros2",
                "launch",
                "so101_pick_place",
                "real.launch.py",
                f"calibration:={path}",
                f"port:={port}",
                f"mode:={mode}",
            ]
        else:
            cmd = [
                exe,
                "--ros-args",
                "-p",
                f"calibration:={path}",
                "-p",
                f"port:={port}",
                "-p",
                f"mode:={mode}",
                "-p",
                "speed:=1.0",
            ]
        with tempfile.TemporaryFile() as output:
            proc = subprocess.Popen(
                cmd,
                stdin=terminal,
                stdout=output,
                stderr=subprocess.STDOUT,
                preexec_fn=control_terminal,
            )
            data = bytearray()
            start = time.monotonic()
            try:
                while proc.poll() is None:
                    if (
                        keys == "cancel"
                        and not stops
                        and not termios.tcgetattr(terminal)[3] & termios.ICANON
                    ):
                        os.write(keyboard, b" ")
                        stops.append(0)
                    if resume_at and time.monotonic() > resume_at:
                        assert len(goals) == stops[-1] + 1, "Unexpected motion while stopped"
                        os.write(keyboard, b"h")
                        resume_at = None
                    if time.monotonic() - start > 130:
                        raise TimeoutError("Serial test timed out")
                    if not select.select([master], [], [], 0.05)[0]:
                        continue
                    data.extend(os.read(master, 1024))
                    while len(data) >= 4 and len(data) >= data[3] + 4:
                        n = data[3] + 4
                        packet = data[:n]
                        del data[:n]
                        assert packet[:2] == b"\xff\xff" and sum(packet[2:]) & 255 == 255
                        motor, _, opcode, address, size = packet[2:7]
                        if opcode == 2:
                            if fault == "lost_torque" and len(goals) >= 5:
                                registers[1][40] = 0
                            if fault == "goal" and len(goals) >= 5:
                                registers[1][42] ^= 1
                            values = registers[motor][address : address + size]
                            reply = bytearray([255, 255, motor, size + 2, 0]) + values
                            reply.append((~sum(reply[2:])) & 255)
                            if fault == "checksum":
                                reply[-1] ^= 1
                            os.write(master, reply)
                            continue
                        assert opcode == 0x83 and motor == 254
                        assert (address, size) in {(40, 1), (42, 6), (48, 2)}
                        writes.append(address)
                        for i in range(7, n - 1, size + 1):
                            b = registers[packet[i]]
                            b[address : address + size] = packet[i + 1 : i + size + 1]
                            if address == 42 and b[40]:
                                b[56:58] = b[42:44]
                        if address == 42:
                            goals.append(
                                [struct.unpack_from("<H", b, 42)[0] for b in registers.values()]
                            )
                            if keys == "abort":
                                latest = goals[-1]
                                if waiting_for_hold:
                                    assert (
                                        latest == goals[-2]
                                    ), "Stop did not hold measured pose"
                                    waiting_for_hold = False
                                    resume_at = time.monotonic() + 1.1
                                elif (not stops and latest[0] >= 2388 and latest[3] < 2840) or (
                                    len(stops) == 1 and not resume_at and latest[3] > 2870
                                ):
                                    os.write(keyboard, b" h")
                                    stops.append(len(goals))
                                    waiting_for_hold = True
            finally:
                if proc.poll() is None:
                    proc.kill()
                proc.wait()
                os.close(master)
                os.close(slave)
                restored = termios.tcgetattr(terminal)
                os.close(keyboard)
                os.close(terminal)
            output.seek(0)
            log = output.read().decode()
            if launch:
                print(log)
            assert saved == restored, "Terminal was not restored"
            if keys == "no_tty":
                assert proc.returncode != 0 and not writes and "foreground terminal" in log, log
                return
            assert (proc.returncode == 0) == (fault is None), log
            if keys == "cancel":
                assert stops and not writes and "Cancelled before torque" in log, log
                return
            if keys == "abort":
                assert len(stops) == 2 and log.count("HOLD. Check path") == 2, log
                assert "Abort recovery complete" in log and "Cycle complete" not in log, log
                held = goals[stops[0] :]
                assert len({g[5] for g in held}) == 1
                assert next(g for g in held if g[0] < 2388)[3] > 2930
                assert goals[-1][:5] == [2048, 1024, 3015, 2617, 2048], goals[-1]
                print(
                    "stop, hold, clearance lift, second stop, retained jaw, seated return passed"
                )
                return
            if fault == "goal":
                assert len(goals) == 5 and "Goal readback mismatch" in log, log
            elif fault == "lost_torque":
                assert len(goals) == 5 and "Lost torque" in log, log
            elif mode == "check" or fault:
                assert not writes, log
                if not fault:
                    assert "Read-only checks passed" in log, log
            elif mode == "release":
                assert writes == [40] and all(b[40] == 0 for b in registers.values())
            else:
                assert writes[:3] == [48, 42, 40] and len(goals) > 200, log
                assert goals[-1] == [2048, 1024, 3015, 2617, 2048, 1200], goals[-1]
                if mode == "home":
                    assert all(row[0] == 2048 for row in goals)
                    return
                assert max(row[0] for row in goals) == 2389
                assert max(row[3] for row in goals) < 3100
                assert struct.unpack_from("<H", registers[6], 48)[0] == 250
                assert abs(goals[-1][0] - 2048) < 2
                assert "Cycle complete" in log
                if mode == "run":
                    assert min(row[5] for row in goals if row[0] > 2100) < 1400
                else:
                    assert min(row[5] for row in goals if row[0] > 2100) > 1500
            print(mode, fault, "passed", len(writes), "writes", flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "--launch":
        trial("", sys.argv[2], launch=True, keys=sys.argv[3] if len(sys.argv) > 3 else None)
    elif len(sys.argv) > 2:
        trial(sys.argv[1], "run", keys="no_tty")
        trial(sys.argv[1], "run", keys="cancel")
        trial(sys.argv[1], "run", keys="abort")
    else:
        trial(sys.argv[1], "check")
        for error in ("offset", "checksum", "short_range", "hot", "lost_torque", "goal"):
            trial(sys.argv[1], "run", error)
        trial(sys.argv[1], "release")
        trial(sys.argv[1], "run")
