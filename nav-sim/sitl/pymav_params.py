"""The reference for `kestrel gcs`'s parameter fetch (GCS_PLAN M3): pymavlink
fetches the same autopilot's whole list on its own link and compares it
with the .parm file the station wrote.

    pymav_params.py --connect tcp:127.0.0.1:5762 --compare gcs_params.parm
                    [--expect NAME=VALUE ...] [--ignore PREFIX ...]

Equal means: the same names, and each value the same float32 the autopilot
sent (the file's text must read back to it). Exit 0 equal, 1 not, 2 no list.
"""
import argparse
import struct
import sys
import time

from pymavlink import mavutil


def f32(x):
    return struct.unpack("<f", struct.pack("<f", float(x)))[0]


def fetch(conn, timeout=90.0):
    m = mavutil.mavlink_connection(conn, source_system=250, source_component=190)
    if not m.wait_heartbeat(timeout=30):
        sys.exit("pymav_params: no heartbeat on " + conn)
    m.mav.param_request_list_send(m.target_system, m.target_component)
    got, count, t0, last = {}, None, time.time(), time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is not None:
            name = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode()
            count = msg.param_count
            got[msg.param_index] = (name.rstrip("\x00"), msg.param_value)
            last = time.time()
        if count is not None and len([i for i in got if i < count]) >= count:
            break
        if count is not None and time.time() - last > 1.0:          # the gaps, by index
            for i in [i for i in range(count) if i not in got][:20]:
                m.mav.param_request_read_send(m.target_system, m.target_component, b"", i)
            last = time.time()
    if count is None:
        sys.exit(2)
    return {n: v for i, (n, v) in got.items() if i < count and i != 65535}, count


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--connect", required=True)
    ap.add_argument("--compare", required=True)
    ap.add_argument("--expect", action="append", default=[])
    ap.add_argument("--ignore", action="append", default=[], help="name prefix that changes on its own")
    a = ap.parse_args()

    ref, count = fetch(a.connect)
    print("pymav_params: pymavlink fetched %d of %d" % (len(ref), count))
    mine = {}
    for line in open(a.compare):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        n, v = line.split(",")
        mine[n] = v
    print("pymav_params: %s holds %d" % (a.compare, len(mine)))
    bad = 0
    if len(ref) != count:
        print("  pymavlink itself did not get the whole list")
        bad += 1
    for n in sorted(set(ref) | set(mine)):
        if any(n.startswith(p) for p in a.ignore):
            continue
        if n not in mine:
            print("  only pymavlink has %s" % n); bad += 1
        elif n not in ref:
            print("  only kestrel has %s" % n); bad += 1
        elif f32(mine[n]) != f32(ref[n]):
            print("  %s: kestrel %s, pymavlink %r" % (n, mine[n], ref[n])); bad += 1
    for e in a.expect:
        n, v = e.split("=")
        if n not in ref or f32(ref[n]) != f32(v):
            print("  expected %s = %s, the autopilot has %r" % (n, v, ref.get(n))); bad += 1
    print("pymav_params: %s" % ("EQUAL" if not bad else "%d difference(s)" % bad))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
