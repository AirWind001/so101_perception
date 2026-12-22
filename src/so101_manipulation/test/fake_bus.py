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


def trial(exe, mode, fault=None, launch=False, keys=None, taught=False):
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
        struct.pack_into("<H", b, 56, [2048, 1024, 3015, 2617, 2048, 1200][motor - 1])
        if mode == "capture" or taught:
            struct.pack_into("<H", b, 56, [2042, 1105, 3071, 2568, 2044, 1211][motor - 1])
        if fault == "roll" and motor == 5:
            struct.pack_into("<H", b, 56, 3300)
        if fault == "pan" and motor == 1:
            struct.pack_into("<H", b, 56, 2250)
        if fault == "neutral" and motor < 6:
            struct.pack_into("<H", b, 56, 2048)
        if fault in ("rest", "rest_home", "below_rest", "rest_centered", "returned", "returned_home", "shift", "bent", "wide"):
            lo, hi, offset, tick = [
                (736, 3456, -1812, 2036), (842, 3240, -897, 853),
                (897, 3096, -1825, 3092), (832, 3143, -1587, 2896),
                (0, 4095, -368, 3004), (2041, 3488, 645, 2038)
            ][motor-1]
            if fault in ("returned", "returned_home", "shift", "bent", "wide"):
                tick = (2037, 853, 3093, 2859, 2017, 2269)[motor-1]
                if fault == "bent" and motor == 4:
                    tick = 2740
                if fault == "wide" and motor == 6:
                    tick = 2440
            if fault == "rest_centered" and motor in (1, 5):
                tick = (lo + hi) // 2
            if fault == "below_rest" and motor == 6:
                tick -= 1
            cal[name].update(range_min=lo, range_max=hi, homing_offset=offset)
            struct.pack_into("<HH", b, 9, lo, hi)
            struct.pack_into("<H", b, 31, 2048-offset if offset < 0 else offset)
            struct.pack_into("<H", b, 56, tick)
        if fault == "shift" or (fault and fault.startswith("shared")):
            lo, hi, offset, tick = [
                (847, 3211, -1798, 1987), (770, 3162, -817, 772),
                (936, 3135, -1867, 3137 if fault == "shared_over" else (3135 if fault == "shared_contact" else 3125)),
                (847, 3131, -1556, 2866 if fault in ("shared_contact", "shared_over") else 2820), (0, 4095, 630, 2095), (2041, 2047, 652, 2047),
            ][motor-1]
            cal[name].update(range_min=lo, range_max=hi, homing_offset=offset)
            struct.pack_into("<HH", b, 9, lo, hi)
            struct.pack_into("<H", b, 31, 2048-offset if offset < 0 else offset)
            struct.pack_into("<H", b, 56, tick)
        b[63] = 65 if fault == "hot" else 30
        if mode == "cycle":
            lo, hi, offset, tick = [
                (710,3454,-1813,2015), (846,3273,-908,946), (839,3051,-1777,2977),
                (799,3142,-1551,2713), (0,4095,575,2047), (2038,3528,632,2044),
            ][motor-1]
            cal[name].update(range_min=lo, range_max=hi, homing_offset=offset)
            struct.pack_into("<HH", b, 9, lo, hi)
            struct.pack_into("<H", b, 31, 2048-offset if offset < 0 else offset)
            struct.pack_into("<H", b, 56, tick)
        b[40] = int(mode == "release")
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "follower.json"
        path.write_text(json.dumps(cal))
        if taught:
            (Path(tmp) / "seat.txt").write_text("-0.5 -82.9 89.9 45.7 -0.3 -9")
        # The test's virtual motors have their own matching ament configuration.
        marker = Path(tmp) / "share/ament_index/resource_index/packages/so101_hardware"
        marker.parent.mkdir(parents=True)
        marker.touch()
        cfg = Path(tmp) / "share/so101_hardware/config/joint_offsets.json"
        cfg.parent.mkdir(parents=True)
        offsets = (-2.3, -6.4, -0.8) if fault == "shift" or (fault and fault.startswith("shared")) else (0, 0, 0)
        fitted = {n: dict(cal[n], offset_deg=v) for n, v in zip(NAMES[:4], (6.2 if fault == "shared" else 0., *offsets))}
        if mode == "cycle":
            fitted = {n:dict(cal[n], offset_deg=v) for n,v in zip(NAMES[:4], (6.2,-2.3,-6.55,-2.15))}
        if fault == "shared_mismatch":
            fitted["elbow_flex"]["range_max"] += 1
        cfg.write_text(json.dumps(fitted))
        env = dict(os.environ, AMENT_PREFIX_PATH=tmp + ":" + os.getenv("AMENT_PREFIX_PATH", ""))
        port = os.ttyname(slave)
        if launch:
            cmd = [
                "ros2",
                "launch",
                "so101_manipulation",
                "real.launch.py",
                f"calibration:={path}",
                f"port:={port}",
                f"mode:={mode}",
                f"seated_file:={tmp}/seat.txt",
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
                "-p",
                f"seated_file:={tmp}/seat.txt",
            ]
        with tempfile.TemporaryFile() as output:
            proc = subprocess.Popen(
                cmd,
                stdin=terminal,
                env=env,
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
                            if fault == "shift" and motor == 2 and address == 40 and time.monotonic()-start > 2:
                                struct.pack_into("<H", registers[2], 56, 843)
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
            if fault == "shared_over":
                assert not writes and proc.returncode != 0 and "3137 exceeds stored maximum 3135" in log, log
                return
            if fault == "shared_mismatch":
                assert not writes and proc.returncode != 0 and "mismatched joint_offsets" in log, log
                return
            if fault in ("shared_contact", "returned_home", "returned"):
                assert not writes and proc.returncode != 0 and "MoveIt contact" in log, log
                return
            if fault == "shared":
                assert proc.returncode == 0, log
                if mode == "check_home":
                    assert not writes and "Read-only checks passed" in log, log
                    assert "(-107.267 deg)" in log and "(72.255 deg)" in log, log
                else:
                    assert "Cycle complete" in log, log
                    assert goals[0] == [1987, 772, 3125, 2820, 2095, 2047]
                    assert goals[-1] == [1958, 968, 3075, 2567, 2048, 2041], goals[-1]
                    assert all(936 <= g[2] <= 3135 and 2041 <= g[5] <= 2047 for g in goals)
                    assert len(goals) > 100
                    for prev, cur in zip(goals, goals[1:]):
                        assert cur[1] >= prev[1] and cur[2] <= prev[2] and cur[3] <= prev[3]
                        if cur[1:4] != goals[-1][1:4]:
                            assert cur[0] == goals[0][0] and cur[4:] == goals[0][4:]
                return
            if fault == "shift":
                assert not writes and proc.returncode != 0 and "during countdown" in log, log
                return
            if fault in ("rest", "rest_centered"):
                assert not writes and proc.returncode == 0 and "Natural rest recognized" in log, log
                assert "Read-only checks passed" not in log, log
                assert "encoder_deg=-104.44 rest_estimate_deg=-107.79" in log, log
                assert "encoder_deg=-10.26 rest_estimate_deg=-10.00" in log, log
                return
            if mode == "cycle":
                assert proc.returncode == 0 and "Cycle complete" in log, log
                assert writes[:3]==[48,42,40] and goals[0]==[2015,946,2977,2713,2047,2044]
                assert goals[-1]==[2016,941,2976,2754,2047,2044]
                assert max(g[0] for g in goals)>2300 and max(g[5] for g in goals)>2400
                print("Sit-to-sit pick and place passed",len(goals),"virtual goals")
                return
            if mode == "release":
                assert proc.returncode != 0 and not writes and "Sit calibration mismatch" in log, log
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
            elif mode == "capture" and not fault:
                assert not writes and len((Path(tmp) / "seat.txt").read_text().split()) == 6, log
                assert -83.1 < float((Path(tmp) / "seat.txt").read_text().split()[1]) < -82.7
            elif mode == "check" or fault:
                assert not writes, log
                if not fault:
                    assert "Read-only checks passed" in log, log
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
    elif sys.argv[2:] == ["--cycle"]:
        trial(sys.argv[1], "cycle")
    elif len(sys.argv) > 2:
        trial(sys.argv[1], "run", keys="no_tty")
        trial(sys.argv[1], "run", keys="cancel")
        trial(sys.argv[1], "run", keys="abort")
    else:
        trial(sys.argv[1], "home", "shared_contact")
        trial(sys.argv[1], "home", "shared_over")
        trial(sys.argv[1], "home", "shared_mismatch")
        trial(sys.argv[1], "check_home", "shared")
        trial(sys.argv[1], "home", "shared")
        trial(sys.argv[1], "check")
        for case in ("returned", "bent", "wide"):
            trial(sys.argv[1], "check", case)
        trial(sys.argv[1], "home", "shift")
        trial(sys.argv[1], "home", "returned_home")
        trial(sys.argv[1], "check", "rest")
        trial(sys.argv[1], "check", "rest_centered")
        trial(sys.argv[1], "check", "below_rest")
        trial(sys.argv[1], "home", "rest_home")
        trial(sys.argv[1], "capture")
        trial(sys.argv[1], "check", taught=True)
        trial(sys.argv[1], "capture", "neutral")
        for error in ("pan", "roll", "neutral", "offset", "checksum", "short_range", "hot", "lost_torque", "goal"):
            trial(sys.argv[1], "run", error)
        trial(sys.argv[1], "release")
        trial(sys.argv[1], "run")
