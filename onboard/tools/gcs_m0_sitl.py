#!/usr/bin/env python3
"""GCS_PLAN.md M0: four questions answered in ArduCopter SITL, not from docs.

  1. FAILSAFE MASK. With a ground station on SERIAL1 (tcp:5762, sysid 255) and
     the companion on SERIAL0 (tcp:5760), cut the ground station's heartbeat in
     flight. Does FS_GCS fire -- with the companion at sysid 255 (today's
     onboard default), and at 1/191 (the proposal)?
  2. COMPANION AT 1/191: are its mode change, arm, takeoff, GUIDED velocity
     setpoint and RC override accepted?
  3. FORWARDING: which of the companion's messages (K-line STATUSTEXT,
     NAMED_VALUE_FLOAT, ODOMETRY at 30 Hz, OBSTACLE_DISTANCE at 10 Hz) does
     ArduPilot pass on to the ground station's port?
  4. BUDGET: bytes per second on the ground station's port, against a
     57.6 kbaud SiK radio (5760 B/s).

    python3 onboard/tools/gcs_m0_sitl.py ARDUCOPTER_BINARY COPTER_PARM [OUT.txt]

ARDUCOPTER_BINARY is build/sitl/bin/arducopter; COPTER_PARM is
Tools/autotest/default_params/copter.parm from the same ArduPilot checkout.
Needs pymavlink. Each case starts a fresh SITL; the whole run takes ~6 min.
"""
import os
import subprocess
import sys
import tempfile
import threading
import time

from pymavlink import mavutil

GUIDED, RTL, LAND = 4, 6, 9
MODE_NAME = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
             9: "LAND", 16: "POSHOLD", 17: "BRAKE", 21: "SMART_RTL"}

# The stream set `kestrel gcs` asks for (message id -> Hz).
GCS_STREAMS = {30: 10, 33: 4, 32: 4, 74: 4, 1: 2, 147: 1, 193: 2, 24: 2, 245: 1, 65: 2, 241: 1}


class Side:
    """One MAVLink client on one SITL port: heartbeats on a thread, every
    incoming message tallied by (type, source) on another."""

    def __init__(self, url, sysid, compid, mav_type):
        self.c = mavutil.mavlink_connection(url, source_system=sysid, source_component=compid,
                                            autoreconnect=False)
        self.mav_type = mav_type
        self.beat = True
        self.alive = True
        self.lock = threading.Lock()
        self.count = {}
        self.texts = []
        self.vehicle = {}
        self.window_bytes = 0
        threading.Thread(target=self._hb, daemon=True).start()
        threading.Thread(target=self._rx, daemon=True).start()

    def _hb(self):
        while self.alive:
            if self.beat:
                self.c.mav.heartbeat_send(self.mav_type, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1.0)

    def _rx(self):
        while self.alive:
            m = self.c.recv_match(blocking=True, timeout=0.5)
            if m is None:
                continue
            t = m.get_type()
            if t == "BAD_DATA":
                continue
            src = (m.get_srcSystem(), m.get_srcComponent())
            with self.lock:
                key = (t, src)
                self.count[key] = self.count.get(key, 0) + 1
                self.window_bytes += len(m.get_msgbuf())
                if src == (1, 1):
                    self.vehicle[t] = m
                if t == "STATUSTEXT":
                    self.texts.append((time.time(), src, m.text))

    def last(self, t):
        with self.lock:
            return self.vehicle.get(t)

    def mode(self):
        hb = self.last("HEARTBEAT")
        return None if hb is None else hb.custom_mode

    def armed(self):
        hb = self.last("HEARTBEAT")
        return bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def take_window(self):
        with self.lock:
            b, c = self.window_bytes, dict(self.count)
            self.window_bytes = 0
            self.count = {}
        return b, c

    def close(self):
        self.alive = False
        time.sleep(0.6)
        self.c.close()


def start_sitl(binary, parm):
    d = tempfile.mkdtemp(prefix="m0sitl_")
    log = open(os.path.join(d, "sitl.log"), "w")
    p = subprocess.Popen([binary, "--model", "+", "--speedup", "1", "-I0", "-w", "--defaults", parm],
                         cwd=d, stdout=log, stderr=subprocess.STDOUT)
    time.sleep(2.0)
    return p


def wait(pred, timeout, step=0.2):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(step)
    return False


def cmd(side, command, *p, target=(1, 1)):
    p = list(p) + [0] * (7 - len(p))
    side.c.mav.command_long_send(target[0], target[1], command, 0, *p)


def set_mode(side, mode):
    cmd(side, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, mode)


def arm_and_takeoff(commander, watcher, alt, log):
    """GUIDED, arm, take off: all sent from `commander`, judged on `watcher`."""
    ok = False
    t0 = time.time()
    while time.time() - t0 < 150:
        set_mode(commander, GUIDED)
        time.sleep(0.5)
        if watcher.mode() == GUIDED:
            cmd(commander, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if wait(watcher.armed, 3):
                ok = True
                break
        time.sleep(2.0)
    if not ok:
        log("  could not arm in 150 s")
        return False
    log("  armed after %.0f s" % (time.time() - t0))
    cmd(commander, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
    up = wait(lambda: (watcher.last("GLOBAL_POSITION_INT") is not None and
                       watcher.last("GLOBAL_POSITION_INT").relative_alt > (alt - 1.5) * 1000), 40)
    log("  airborne: %s" % up)
    return up


def request_streams(side, streams):
    for mid, hz in streams.items():
        cmd(side, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mid, int(1e6 / hz))


def case_failsafe(binary, parm, comp_sys, log):
    log("\n== Q1: ground station heartbeat cut in flight; companion at sysid %d/191" % comp_sys)
    sitl = start_sitl(binary, parm)
    try:
        comp = Side("tcp:127.0.0.1:5760", comp_sys, 191, mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER)
        gcs = Side("tcp:127.0.0.1:5762", 255, 190, mavutil.mavlink.MAV_TYPE_GCS)
        if not wait(lambda: gcs.mode() is not None, 30):
            log("  no vehicle heartbeat on 5762")
            return None
        request_streams(gcs, {33: 4})
        gcs.c.mav.param_set_send(1, 1, b"FS_GCS_ENABLE", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
        time.sleep(1)
        if not arm_and_takeoff(gcs, gcs, 10, log):
            return None
        time.sleep(3)
        log("  cutting the ground station's heartbeat (its link stays open, companion keeps beating)")
        t_cut = time.time()
        gcs.beat = False
        fired = wait(lambda: gcs.mode() in (RTL, LAND, 21), 20)
        dt = time.time() - t_cut
        fs_texts = [t for (ts, s, t) in gcs.texts if ts >= t_cut and "ailsafe" in t]
        log("  mode after %.1f s: %s; failsafe text: %s" %
            (dt, MODE_NAME.get(gcs.mode(), gcs.mode()), fs_texts[:2] or "none"))
        log("  -> FS_GCS %s" % ("FIRED" if fired else "did NOT fire (masked)"))
        comp.close(); gcs.close()
        return fired
    finally:
        sitl.kill(); sitl.wait()


def case_companion(binary, parm, log):
    log("\n== Q2-Q4: companion at 1/191, ground station at 255/190 beating throughout")
    sitl = start_sitl(binary, parm)
    res = {}
    try:
        comp = Side("tcp:127.0.0.1:5760", 1, 191, mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER)
        gcs = Side("tcp:127.0.0.1:5762", 255, 190, mavutil.mavlink.MAV_TYPE_GCS)
        if not wait(lambda: gcs.mode() is not None, 30):
            log("  no vehicle heartbeat on 5762")
            return res
        # Q4 baseline: what the ground port carries before anyone asks.
        gcs.take_window(); time.sleep(10); b0, _ = gcs.take_window()
        log("  Q4 ground port, no stream requests: %.0f B/s" % (b0 / 10))
        request_streams(gcs, GCS_STREAMS)
        request_streams(comp, {33: 4})
        time.sleep(3); gcs.take_window(); time.sleep(10); b1, c1 = gcs.take_window()
        log("  Q4 ground port, kestrel gcs stream set: %.0f B/s  (57.6 kbaud SiK carries ~5760 B/s)"
            % (b1 / 10))

        # Q2: everything from the COMPANION's link.
        res["arm_takeoff"] = arm_and_takeoff(comp, gcs, 5, log)
        log("  Q2 mode change + arm + takeoff from 1/191: %s" % ("ACCEPTED" if res["arm_takeoff"] else "refused"))
        if res["arm_takeoff"]:
            time.sleep(2)
            t0 = time.time()
            while time.time() - t0 < 4:
                comp.c.mav.set_position_target_local_ned_send(
                    0, 1, 1, mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, 0b0000111111000111,
                    0, 0, 0, 2.0, 0, 0, 0, 0, 0, 0, 0)
                time.sleep(0.1)
            g = gcs.last("GLOBAL_POSITION_INT")
            sp = (g.vx ** 2 + g.vy ** 2) ** 0.5 / 100 if g else 0
            res["velocity"] = sp > 1.0
            log("  Q2 GUIDED velocity 2 m/s from 1/191: ground speed %.2f m/s -> %s"
                % (sp, "ACCEPTED" if res["velocity"] else "refused"))
        # RC override of an unused channel (6), read back in RC_CHANNELS.
        request_streams(gcs, {65: 5})
        for _ in range(20):
            comp.c.mav.rc_channels_override_send(1, 1, 0, 0, 0, 0, 0, 1777, 0, 0)
            time.sleep(0.1)
        rc = gcs.last("RC_CHANNELS")
        res["rc_override"] = bool(rc and rc.chan6_raw == 1777)
        log("  Q2 RC override ch6=1777 from 1/191: ch6 reads %s -> %s"
            % (rc.chan6_raw if rc else "?", "ACCEPTED" if res["rc_override"] else "refused (as expected)"))

        # Q3: the companion's own traffic; what reaches the ground port?
        gcs.take_window()
        stop = time.time() + 10
        n = {"STATUSTEXT": 0, "NAMED_VALUE_FLOAT": 0, "ODOMETRY": 0, "OBSTACLE_DISTANCE": 0}
        k = 0
        while time.time() < stop:
            now_us = int(time.time() * 1e6) & 0xFFFFFFFFFFFF
            comp.c.mav.odometry_send(now_us, mavutil.mavlink.MAV_FRAME_LOCAL_FRD, mavutil.mavlink.MAV_FRAME_BODY_FRD,
                                     0, 0, 0, [1, 0, 0, 0], 0, 0, 0, 0, 0, 0, [float("nan")] + [0] * 20,
                                     [float("nan")] + [0] * 20, 0, 3, 100)
            n["ODOMETRY"] += 1
            if k % 3 == 0:
                comp.c.mav.obstacle_distance_send(now_us, 0, [500] * 72, 5, 20, 2000, 0, 0, 12)
                n["OBSTACLE_DISTANCE"] += 1
            if k % 30 == 0:
                comp.c.mav.statustext_send(6, b"K SCRIPT LIVE RC GO")
                comp.c.mav.named_value_float_send(int(time.time() * 1000) & 0xFFFFFFFF, b"K_vioq", 0.9)
                n["STATUSTEXT"] += 1; n["NAMED_VALUE_FLOAT"] += 1
            k += 1
            time.sleep(1 / 30)
        time.sleep(1)
        b3, c3 = gcs.take_window()
        log("  Q3 sent by the companion in 10 s, and seen on the ground port from 1/191:")
        for t, sent in n.items():
            got = c3.get((t, (1, 191)), 0)
            res["fwd_" + t] = got
            log("    %-18s sent %4d  forwarded %4d" % (t, sent, got))
        log("  Q4 ground port while the companion streams: %.0f B/s" % (b3 / 11))
        comp.close(); gcs.close()
        return res
    finally:
        sitl.kill(); sitl.wait()


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    binary, parm = sys.argv[1], sys.argv[2]
    out = open(sys.argv[3], "w") if len(sys.argv) > 3 else None

    def log(s):
        print(s, flush=True)
        if out:
            out.write(s + "\n"); out.flush()

    log("GCS_PLAN.md M0, measured %s, %s" % (time.strftime("%Y-%m-%d"), os.path.basename(binary)))
    r255 = case_failsafe(binary, parm, 255, log)
    r1 = case_failsafe(binary, parm, 1, log)
    res = case_companion(binary, parm, log)
    log("\n== Summary")
    log("  Q1 FS_GCS on ground-link loss: companion at 255 -> %s; at 1/191 -> %s"
        % ({True: "fired", False: "MASKED", None: "not measured"}[r255],
           {True: "fired", False: "MASKED", None: "not measured"}[r1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
