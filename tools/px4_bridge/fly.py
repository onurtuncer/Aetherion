#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Fly a vehicle profile with stock PX4 SITL through aetherion_px4_bridge (ADR-0008).

Starts the bridge and PX4, arms PX4 without force, sends it to a point ahead and checks that it then holds altitude,
airspeed and bank. The PX4 checkout stays unchanged: its `etc` tree is copied to a temporary directory and the
airframe file is added there.

    pip install pymavlink
    python fly.py --px4 PX4-Autopilot/build/px4_sitl_default --bridge build/tools/px4_bridge/aetherion_px4_bridge \
                  --fmus build/models/fmi2 --scenario 1e-2

Exit status 0 if PX4 armed and stayed within the limits. See doc/howto/fly_f16_with_px4_bridge.rst.
"""
import argparse
import csv
import itertools
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v20 import common as mav  # noqa: E402

HERE = Path(__file__).resolve().parent
SETTLING_S = 75.0  # from arming
# Largest deviation after that: altitude [m], true airspeed [m/s], bank [deg]. The limits of the probe.
LIMITS = {"altitude [m]": 60.0, "true airspeed [m/s]": 10.0, "bank [deg]": 10.0}

# PX4's altitude reference starts at 0 m and follows no faster than the climb rate allows. Until just before PX4 arms,
# the rate is high, so that the reference catches up, and TECS does not integrate the pitch that this asks for: 20 deg
# of it made the vehicle climb by 265 m (ADR-0008, Implementation status). From then on the airframe file's values hold.
UNTIL_ARMED = {"FW_T_CLMB_R_SP": 150.0, "FW_T_I_GAIN_PIT": 0.0}


def airframe_file(airframe_id):
    (path,) = (HERE / "airframes").glob(f"{airframe_id}_*")
    return path


def airframe_value(airframe_id, name):
    """The value an airframe file gives a parameter."""
    text = airframe_file(airframe_id).read_text(encoding="utf-8")
    return float(re.search(rf"^param set-default {name} (\S+)", text, re.MULTILINE)[1])


def start_px4(build, airframe_id, instance, log):
    """PX4 on a copy of its `etc` tree, with our airframe file in it."""
    build = Path(build).resolve()
    run = Path(tempfile.mkdtemp(prefix="aetherion_px4_"))
    shutil.copytree(build / "etc", run / "etc")
    airframe = airframe_file(airframe_id)
    shutil.copy(airframe, run / "etc" / "init.d-posix" / "airframes" / airframe.name)
    env = dict(os.environ, PX4_SYS_AUTOSTART=str(airframe_id))
    env.update({f"PX4_PARAM_{name}": str(value) for name, value in UNTIL_ARMED.items()})
    command = [str(build / "bin" / "px4"), "-i", str(instance), "-d", str(run / "etc")]
    return subprocess.Popen(command, cwd=run, env=env, stdout=log, stderr=subprocess.STDOUT), run


def rows(log, count=None):
    """The rows of a bridge log, all or the first `count`."""
    with open(log, encoding="utf-8") as f:
        return list(itertools.islice(csv.DictReader(line for line in f if not line.startswith("#")), count))


class GroundStation(threading.Thread):
    """Lets PX4 settle, arms it without force and sends it to a point ahead at the altitude of the start."""

    def __init__(self, port, arm_at_s, log, parameters):
        super().__init__(daemon=True)
        self.port, self.arm_at_s, self.log, self.parameters = port, arm_at_s, log, parameters
        self.result = None  # MAV_RESULT of the arm command

    def run(self):
        c = mavutil.mavlink_connection(f"udpin:127.0.0.1:{self.port}")
        c.wait_heartbeat()

        def beat():
            while True:
                c.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                time.sleep(0.5)

        threading.Thread(target=beat, daemon=True).start()
        # PX4's boot time is the simulation time.
        while c.recv_match(type="ATTITUDE", blocking=True).time_boot_ms < 1000 * self.arm_at_s:
            pass
        for name, value in self.parameters.items():
            c.mav.param_set_send(c.target_system, c.target_component, name.encode(), value,
                                 mav.MAV_PARAM_TYPE_REAL32)
        self.wait(c, 1.0)
        c.mav.command_long_send(c.target_system, c.target_component, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0,
                                0, 0)
        while (ack := c.recv_match(type="COMMAND_ACK", blocking=True)).command != mav.MAV_CMD_COMPONENT_ARM_DISARM:
            pass
        self.result = ack.result
        self.wait(c, 0.3)  # PX4 accepts a target only once it has detected the take-off
        p = c.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
        course = math.atan2(p.vy, p.vx)
        lat = p.lat + round(1e7 * 0.9 * math.cos(course))
        lon = p.lon + round(1e7 * 0.9 * math.sin(course) / math.cos(math.radians(p.lat * 1e-7)))
        c.mav.command_int_send(c.target_system, c.target_component, mav.MAV_FRAME_GLOBAL, mav.MAV_CMD_DO_REPOSITION, 0,
                               0, -1, 1, 6000, float("nan"), lat, lon, float(rows(self.log, 1)[0]["alt_m"]))

    @staticmethod
    def wait(c, seconds):
        """Waits in simulated time, dropping what arrives."""
        start = c.recv_match(type="ATTITUDE", blocking=True).time_boot_ms
        while c.recv_match(type="ATTITUDE", blocking=True).time_boot_ms < start + 1000 * seconds:
            pass


def evaluate(log, limits):
    """Largest deviations from the first row once PX4 has settled, and whether they are within the limits."""
    flight = rows(log)
    first = flight[0]
    flown = [r for r in flight if r["mode"] == "PX4"]
    if not flown:
        print("FAIL: PX4 never flew")
        return False
    armed = float(flown[0]["t_s"])
    settled = [r for r in flown if float(r["t_s"]) > armed + SETTLING_S]
    if not settled:
        print("FAIL: the run is too short to settle")
        return False
    ok = True
    for (name, limit), column in zip(limits.items(), ("alt_m", "tas_m_s", "roll_rad")):
        target = 0.0 if column == "roll_rad" else float(first[column])
        scale = math.degrees(1.0) if column == "roll_rad" else 1.0
        worst = scale * max(abs(float(r[column]) - target) for r in settled)
        ok &= worst <= limit
        print(f"{name}: worst deviation {worst:.1f}, limit {limit:.0f}")
    print(f"highest altitude after handover: {max(float(r['alt_m']) for r in flown):.0f} m")
    print("PASS" if ok else "FAIL")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--px4", required=True, help="PX4 build directory, e.g. build/px4_sitl_default")
    ap.add_argument("--bridge", required=True, help="the aetherion_px4_bridge program")
    ap.add_argument("--fmus", required=True, help="directory the profile's FMU paths start from")
    ap.add_argument("--profile", default=str(HERE / "profiles" / "f16.json"))
    ap.add_argument("--scenario", default="calm")
    ap.add_argument("--duration", type=float, default=200.0, help="simulated time [s]")
    ap.add_argument("--arm-at", type=float, default=65.0, help="simulated time [s]")
    ap.add_argument("--speed", choices=("realtime", "max"), default="realtime")
    ap.add_argument("--instance", type=int, default=0)
    ap.add_argument("--log", default="px4_bridge.csv", help="the bridge's log")
    ap.add_argument("--px4-log", default="px4.log", help="PX4's console output")
    ap.add_argument("--ulog", help="copy PX4's flight log to this file")
    a = ap.parse_args()

    airframe = json.loads(Path(a.profile).read_text(encoding="utf-8"))["px4"]["airframe"]
    bridge = subprocess.Popen([a.bridge, "--profile", a.profile, "--fmus", a.fmus, "--scenario", a.scenario,
                               "--duration", str(a.duration), "--speed", a.speed, "--instance", str(a.instance),
                               "--log", a.log])
    px4, run = None, None
    try:
        with open(a.px4_log, "w", encoding="utf-8") as out:
            px4, run = start_px4(a.px4, airframe, a.instance, out)
            # The offboard link: every PX4 instance uses the same port for the ground station's.
            pilot = GroundStation(14540 + a.instance, a.arm_at, a.log,
                                  {name: airframe_value(airframe, name) for name in UNTIL_ARMED})
            pilot.start()
            status = bridge.wait()
    finally:
        for p in (bridge, px4):
            if p and p.poll() is None:
                p.terminate()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()
        logs = sorted(run.rglob("*.ulg")) if run else []
        if a.ulog and logs:
            shutil.copy(logs[-1], a.ulog)
        if run:
            shutil.rmtree(run, ignore_errors=True)
    print(f"arm command result: {pilot.result} (0 = accepted)")
    return 0 if status == 0 and evaluate(a.log, LIMITS) and pilot.result == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
