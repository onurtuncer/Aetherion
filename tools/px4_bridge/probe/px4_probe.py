#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Fly the F16Plant FMU with stock PX4 SITL: the feasibility probe of ADR-0008.

This is a test script, not the bridge. Sensor data are the plant's truth with
small white noise, and the magnetic field is a constant for the start position.
F16Autopilot flies until PX4 arms; PX4 then flies to a point ahead.

    pip install fmpy pymavlink numpy
    python px4_probe.py --px4 PX4-Autopilot/build/px4_sitl_default \
                        --fmus build/models/fmi2 --turbulence 1.8

Exit status 0 if PX4 armed without force and then held altitude, airspeed and
bank within the limits below. See doc/howto/fly_f16_with_px4_probe.rst.
"""
import argparse
import math
import os
import random
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
import numpy as np  # noqa: E402
from fmpy import extract, read_model_description  # noqa: E402
from fmpy.fmi2 import FMU2Slave  # noqa: E402
from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v20 import common as mav  # noqa: E402

DT = 0.004
AIRFRAME = "22016_aetherion_f16"
CTRL = ["ctrl.ail_deg", "ctrl.el_deg", "ctrl.rdr_deg", "ctrl.pwr_pct"]
OUT = ["lat_deg", "lon_deg", "alt_m", "yaw_rad", "pitch_rad", "roll_rad", "p_rad_s", "q_rad_s", "r_rad_s",
       "v_north_m_s", "v_east_m_s", "v_down_m_s", "qbar_Pa", "P_Pa", "T_K", "specificForce_x_m_s2",
       "specificForce_y_m_s2", "specificForce_z_m_s2", "vt_m_s"]
# World Magnetic Model at 36.0 N, 75.7 W, 3052 m, 2026.75 [gauss], NED.
B_NED = 0.4835 * np.array([math.cos(math.radians(62.05)) * math.cos(math.radians(-10.985)),
                           math.cos(math.radians(62.05)) * math.sin(math.radians(-10.985)),
                           math.sin(math.radians(62.05))])
# Settled flight: deviation from 3052 m, from 172.4 m/s, and bank.
LIMITS = {"altitude [m]": 60.0, "true airspeed [m/s]": 10.0, "bank [deg]": 10.0}


def load(folder, name, params=None):
    fmu = str(Path(folder) / name / f"{name}.fmu")
    md = read_model_description(fmu)
    refs = {v.name: v.valueReference for v in md.modelVariables}
    slave = FMU2Slave(guid=md.guid, unzipDirectory=extract(fmu),
                      modelIdentifier=md.coSimulation.modelIdentifier, instanceName=name)
    slave.instantiate()
    slave.setupExperiment(startTime=0.0)
    slave.enterInitializationMode()
    if params:
        slave.setReal([refs[k] for k in params], list(params.values()))
    slave.exitInitializationMode()
    return slave, refs


def ned_to_body(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = (f(a) for a in (yaw, pitch, roll) for f in (math.cos, math.sin))
    return np.array([[cp * cy, cp * sy, -sp],
                     [sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp],
                     [cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp]])


def fit(value, scale, bits=16):
    """Scaled integer for a signed MAVLink field; refuses what does not fit."""
    n = round(value * scale)
    if abs(n) >= 2 ** (bits - 1):
        raise OverflowError(f"{value} does not fit a {bits}-bit field")
    return n


class Pilot(threading.Thread):
    """The ground station: lets PX4 settle, arms it without force, sends a target."""

    def __init__(self, arm_time_s):
        super().__init__(daemon=True)
        self.arm_time_s = arm_time_s
        self.sim_time_s = 0.0
        self.result = None

    def command(self, conn, message, *args):
        getattr(conn.mav, message)(conn.target_system, conn.target_component, *args)
        return conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)

    def run(self):
        conn = mavutil.mavlink_connection("udpin:0.0.0.0:14550")
        conn.wait_heartbeat()
        while self.sim_time_s < self.arm_time_s:
            conn.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(0.5)
        for name, value in ((b"FW_T_CLMB_R_SP", 5.0), (b"FW_T_CLMB_MAX", 15.0)):
            conn.mav.param_set_send(conn.target_system, conn.target_component, name, value,
                                    mav.MAV_PARAM_TYPE_REAL32)
        time.sleep(1)
        while conn.recv_match(blocking=False):
            pass
        ack = self.command(conn, "command_long_send", mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        self.result = ack.result if ack else None
        time.sleep(3)  # PX4 must have detected the take-off before it accepts a flying target
        while conn.recv_match(blocking=False):
            pass
        pos = conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        self.command(conn, "command_int_send", mav.MAV_FRAME_GLOBAL, mav.MAV_CMD_DO_REPOSITION, 0, 0, -1, 1, 6000,
                     float("nan"), pos.lat + int(0.6e7), pos.lon + int(0.7e7), 3052.0)
        while True:
            conn.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(0.5)


def start_px4(build, log):
    build = Path(build).resolve()
    run = Path(tempfile.mkdtemp(prefix="px4_probe_"))
    shutil.copytree(build / "etc", run / "etc", symlinks=False)
    source = Path(__file__).resolve().parents[1] / "airframes" / AIRFRAME
    shutil.copy(source, run / "etc" / "init.d-posix" / "airframes" / AIRFRAME)
    # Until PX4 arms, its altitude reference has to catch up from 0 m (ADR-0008, Evidence).
    env = dict(os.environ, PX4_SYS_AUTOSTART=AIRFRAME.split("_")[0], PX4_PARAM_FW_T_CLMB_R_SP="150",
               PX4_PARAM_FW_T_CLMB_MAX="150")
    return subprocess.Popen([str(build / "bin" / "px4"), "-d", str(run / "etc")], cwd=run, env=env,
                            stdout=log, stderr=subprocess.STDOUT), run


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--px4", required=True, help="PX4 build directory, e.g. build/px4_sitl_default")
    ap.add_argument("--fmus", required=True, help="directory with F16Plant/F16Plant.fmu and F16Autopilot/")
    ap.add_argument("--turbulence", type=float, default=0.0, help="Dryden RMS gust [m/s]")
    ap.add_argument("--duration", type=float, default=200.0)
    ap.add_argument("--arm-at", type=float, default=65.0)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()

    random.seed(a.seed)
    gusts = {f"turb.sigma_{k}_mps": a.turbulence for k in "uvw"} | {"turb.seed": a.seed} if a.turbulence else None
    plant, pr = load(a.fmus, "F16Plant", gusts)
    pilot0, ar = load(a.fmus, "F16Autopilot")
    feedback = [k for k in ar if k.startswith("fb.") and "out." + k[3:] in pr]
    out_refs = [pr["out." + k] for k in OUT]
    trim = plant.getReal([pr[k] for k in CTRL])

    server = socket.create_server(("127.0.0.1", 4560))
    server.settimeout(60)
    log = open("px4_probe.log", "w", encoding="utf-8")
    px4, run_dir = start_px4(a.px4, log)
    history = []
    try:
        conn, _ = server.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.setblocking(False)
        tx, rx = mav.MAVLink(None, 1, 200), mav.MAVLink(None)
        gcs = Pilot(a.arm_at)
        gcs.start()
        controls = None
        armed = False
        wall0 = time.time()
        for k in range(1, round(a.duration / DT) + 1):
            t = k * DT
            if armed:
                c = controls
                cmd = [max(-lim, min(lim, trim[i] - lim * c[i])) for i, lim in enumerate((21.5, 25.0, 30.0))]
                cmd.append(100.0 * max(0.0, min(1.0, c[3])))
            else:
                pilot0.setReal([ar[f] for f in feedback], plant.getReal([pr["out." + f[3:]] for f in feedback]))
                pilot0.doStep(t - DT, DT)
                cmd = pilot0.getReal([ar[n] for n in CTRL])
            plant.setReal([pr[n] for n in CTRL], cmd)
            plant.doStep(t - DT, DT)
            o = dict(zip(OUT, plant.getReal(out_refs)))
            n = lambda s: random.gauss(0.0, s)  # noqa: E731
            f = [o[f"specificForce_{x}_m_s2"] + n(0.05) for x in "xyz"]
            w = [o[f"{x}_rad_s"] + n(0.002) for x in "pqr"]
            b = ned_to_body(o["yaw_rad"], o["pitch_rad"], o["roll_rad"]) @ B_NED
            fields = 0x3F | (0x1FC0 if k % 5 == 0 else 0)
            packet = tx.hil_sensor_encode(k * 4000, *f, *w, *[v + n(0.002) for v in b], (o["P_Pa"] + n(3)) / 100,
                                          (o["qbar_Pa"] + n(10)) / 100, o["alt_m"], o["T_K"] - 273.15, fields,
                                          0).pack(tx)
            if k % 25 == 0:
                v = [o[f"v_{x}_m_s"] + n(0.05) for x in ("north", "east", "down")]
                packet += tx.hil_gps_encode(k * 4000, 3, fit(o["lat_deg"], 1e7, 32), fit(o["lon_deg"], 1e7, 32),
                                            fit(o["alt_m"] + n(0.3), 1000, 32), 90, 150,
                                            round(100 * math.hypot(v[0], v[1])), *[fit(x, 100) for x in v], 65535,
                                            14).pack(tx)
            conn.setblocking(True)
            conn.sendall(packet)
            conn.setblocking(False)
            replied = controls is None  # PX4 does not answer until its outputs are running
            deadline = time.time() + 10
            while True:
                try:
                    data = conn.recv(8192)
                except BlockingIOError:
                    data = b""
                for msg in (rx.parse_buffer(data) or []) if data else []:
                    if msg.get_type() == "HIL_ACTUATOR_CONTROLS":
                        replied, controls = True, msg.controls
                        now = bool(msg.mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                        if now != armed:
                            armed = now
                            print(f"t = {t:.2f} s: PX4 {'armed and flying' if armed else 'disarmed'}", flush=True)
                if replied:
                    break
                if time.time() > deadline:
                    raise TimeoutError(f"no controls from PX4 at t = {t:.2f} s")
            gcs.sim_time_s = t
            history.append((t, armed, o["alt_m"], o["vt_m_s"], math.degrees(o["roll_rad"])))
            if k % 5000 == 0:
                print(f"t = {t:.0f} s: altitude {o['alt_m']:.0f} m, airspeed {o['vt_m_s']:.1f} m/s, "
                      f"bank {math.degrees(o['roll_rad']):.1f} deg", flush=True)
            time.sleep(max(0.0, min(0.05, wall0 + t - time.time())))
    finally:
        px4.terminate()
        try:
            px4.wait(10)
        except subprocess.TimeoutExpired:
            px4.kill()
        log.close()
        shutil.rmtree(run_dir, ignore_errors=True)

    h = np.array(history, dtype=float)
    print(f"arm command result: {gcs.result} (0 = accepted)")
    settled = h[(h[:, 1] == 1) & (h[:, 0] > a.arm_at + 75)]
    if gcs.result != 0 or not len(settled):
        print("FAIL: PX4 did not arm, or the run was too short")
        return 1
    ok = True
    for (name, limit), column, target in zip(LIMITS.items(), (2, 3, 4), (3052.0, 172.4, 0.0)):
        worst = np.abs(settled[:, column] - target).max()
        ok &= worst <= limit
        print(f"{name}: worst deviation {worst:.1f}, limit {limit:.0f}")
    flying = h[h[:, 1] == 1]
    print(f"highest altitude after handover: {flying[:, 2].max():.0f} m")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
