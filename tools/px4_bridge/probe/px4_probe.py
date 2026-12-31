#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Fly the F16Plant FMU with stock PX4 SITL: the feasibility probe of ADR-0008.

This is a test script, not the bridge. By default the sensor data are the
plant's truth with small white noise, and the magnetic field is a constant for
the start position. Another script can pass a sensor source of its own to
fly(): any object whose measure() returns the ports of the PX4 measurement
contract (interfaces/px4_measurement_v1.json).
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


class IdealSensors:
    """Truth with small white noise, as the ports of the measurement contract."""

    def __init__(self, seed):
        self.random = random.Random(seed)
        self.values = {"meas_contract_version": 1, "imu_count": 0, "baro_count": 0, "gnss_count": 0, "mag_count": 0,
                       "diffp_count": 0}

    def new_sample(self, channel, t, **values):
        self.values[f"{channel}_count"] += 1
        self.values[f"{channel}_t_s"] = t
        self.values |= {f"{channel}_{name}": value for name, value in values.items()}

    def magnetic_and_airspeed(self, k, t, o):
        """Both channels at 50 Hz: a constant field for the start position, and dynamic pressure."""
        if k % 5 == 0:
            b = 100.0 * ned_to_body(o["yaw_rad"], o["pitch_rad"], o["roll_rad"]) @ B_NED
            self.new_sample("mag", t, **{f"{x}_ut": v + self.random.gauss(0.0, 0.2) for x, v in zip("xyz", b)})
            self.new_sample("diffp", t, pa=o["qbar_Pa"] + self.random.gauss(0.0, 10.0))

    def measure(self, k, o):
        """The newest samples after step `k` (from 1), which ended with the plant outputs `o`."""
        t, n = k * DT, self.random.gauss
        self.new_sample("imu", t, **{f"f_{x}_m_s2": o[f"specificForce_{x}_m_s2"] + n(0.0, 0.05) for x in "xyz"},
                        **{f"{x}_rad_s": o[f"{x}_rad_s"] + n(0.0, 0.002) for x in "pqr"})
        self.magnetic_and_airspeed(k, t, o)
        if k % 5 == 0:
            self.new_sample("baro", t, p_pa=o["P_Pa"] + n(0.0, 3.0), temp_c=o["T_K"] - 273.15)
        if k % 25 == 0:
            self.new_sample("gnss", t, fix_type=3, lat_deg=o["lat_deg"], lon_deg=o["lon_deg"],
                            alt_m=o["alt_m"] + n(0.0, 0.3), h_acc_m=0.9, v_acc_m=1.5, s_acc_m_s=0.05,
                            **{f"v_{x}_m_s": o[f"v_{x}_m_s"] + n(0.0, 0.05) for x in ("north", "east", "down")})
        return self.values

    def close(self):
        pass


def hil_messages(tx, k, m, sent):
    """HIL_SENSOR, and HIL_GPS when there is a new epoch, for the contract values `m`. Updates the counts in `sent`."""
    fresh = {c for c in ("imu", "baro", "gnss", "mag", "diffp") if m.get(f"{c}_count", 0) != sent.get(c, 0)}
    if m["imu_count"] != sent.get("imu", 0) + 1:
        raise RuntimeError(f"step {k}: IMU count went from {sent.get('imu', 0)} to {m['imu_count']}")
    sent |= {c: m[f"{c}_count"] for c in fresh}
    g = m.get
    fields = 0x3F | ("mag" in fresh and 0x1C0) | ("baro" in fresh and 0x1A00) | ("diffp" in fresh and 0x400)
    altitude = 44330.77 * (1.0 - (g("baro_p_pa", 101325.0) / 101325.0) ** 0.190263)
    packet = tx.hil_sensor_encode(
        k * 4000, *[m[f"imu_f_{x}_m_s2"] for x in "xyz"], *[m[f"imu_{x}_rad_s"] for x in "pqr"],
        *[g(f"mag_{x}_ut", 0.0) * 0.01 for x in "xyz"], g("baro_p_pa", 0.0) * 0.01, g("diffp_pa", 0.0) * 0.01, altitude,
        g("baro_temp_c", 0.0), fields, 0).pack(tx)
    if "gnss" in fresh:
        v = [m[f"gnss_v_{x}_m_s"] for x in ("north", "east", "down")]
        packet += tx.hil_gps_encode(
            round(m["gnss_t_s"] * 1e6), m["gnss_fix_type"], fit(m["gnss_lat_deg"], 1e7, 32),
            fit(m["gnss_lon_deg"], 1e7, 32), fit(m["gnss_alt_m"], 1000, 32), min(65534, round(100 * m["gnss_h_acc_m"])),
            min(65534, round(100 * m["gnss_v_acc_m"])), round(100 * math.hypot(v[0], v[1])),
            *[fit(x, 100) for x in v], 65535, 14).pack(tx)
    return packet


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
        for name, value in ((b"FW_T_CLMB_R_SP", 5.0), (b"FW_T_I_GAIN_PIT", 0.1)):
            conn.mav.param_set_send(conn.target_system, conn.target_component, name, value,
                                    mav.MAV_PARAM_TYPE_REAL32)
        time.sleep(1)
        while conn.recv_match(blocking=False):
            pass
        ack = self.command(conn, "command_long_send", mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        self.result = ack.result if ack else None
        time.sleep(0.5)  # PX4 must have detected the take-off before it accepts a flying target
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
    # Until PX4 arms, its altitude reference has to catch up from 0 m, without integrating the pitch that this asks
    # for. See UNTIL_ARMED in ../fly.py.
    env = dict(os.environ, PX4_SYS_AUTOSTART=AIRFRAME.split("_")[0], PX4_PARAM_FW_T_CLMB_R_SP="150",
               PX4_PARAM_FW_T_I_GAIN_PIT="0")
    return subprocess.Popen([str(build / "bin" / "px4"), "-d", str(run / "etc")], cwd=run, env=env,
                            stdout=log, stderr=subprocess.STDOUT), run


def arguments(description=__doc__):
    """The options of the probe, for a script that adds its own."""
    ap = argparse.ArgumentParser(description=description, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--px4", required=True, help="PX4 build directory, e.g. build/px4_sitl_default")
    ap.add_argument("--fmus", required=True, help="directory with F16Plant/F16Plant.fmu and F16Autopilot/")
    ap.add_argument("--turbulence", type=float, default=0.0, help="Dryden RMS gust [m/s]")
    ap.add_argument("--duration", type=float, default=200.0)
    ap.add_argument("--arm-at", type=float, default=65.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--ulog", help="copy PX4's flight log to this file")
    return ap


def fly(a, make_sensors=lambda a, truth: IdealSensors(a.seed), on_step=None):
    """Flies one run with the options `a` and returns the exit status.

    `make_sensors(a, truth)` gets the plant's outputs at t = 0 and returns the sensor source. `on_step(t, armed,
    truth, measured)` is called after every step.
    """
    gusts = {f"turb.sigma_{k}_mps": a.turbulence for k in "uvw"} | {"turb.seed": a.seed} if a.turbulence else None
    plant, pr = load(a.fmus, "F16Plant", gusts)
    pilot0, ar = load(a.fmus, "F16Autopilot")
    feedback = [k for k in ar if k.startswith("fb.") and "out." + k[3:] in pr]
    out_refs = [pr["out." + k] for k in OUT]
    trim = plant.getReal([pr[k] for k in CTRL])
    sensors = make_sensors(a, dict(zip(OUT, plant.getReal(out_refs))))
    sent = {}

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
            measured = sensors.measure(k, o)
            if measured["meas_contract_version"] != 1:
                raise RuntimeError("the sensor source implements another version of the measurement contract")
            packet = hil_messages(tx, k, measured, sent)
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
            if on_step:
                on_step(t, armed, o, measured)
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
        sensors.close()
        logs = sorted((run_dir / "log").rglob("*.ulg")) + sorted((run_dir / "rootfs" / "log").rglob("*.ulg"))
        if a.ulog and logs:
            shutil.copy(logs[-1], a.ulog)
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
    sys.exit(fly(arguments().parse_args()))
