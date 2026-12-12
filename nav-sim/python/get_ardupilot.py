"""ArduPilot's own Windows SITL, fetched once into kestrel's ardupilot/ folder.

`kestrel sitl --get-ardupilot` (the Sitl panel's "get ArduPilot SITL") runs
this. It is the build Mission Planner's simulator downloads: ArduCopter for
SITL compiled under Cygwin by ArduPilot's own CI (Tools/scripts/cygwin_build.sh
in their tree) and published at firmware.ardupilot.org/Tools/MissionPlanner/sitl/
with the Cygwin DLLs it needs and git.txt naming the commit. With it there,
`kestrel sitl --ardupilot auto` -- the window's default, and the GCS tab's
START SITL FLIGHT -- starts ArduPilot itself; nothing else to install.

Also fetched: ArduPilot's default copter parameters
(Tools/autotest/default_params/copter.parm). kestrel writes its own
kestrel_*.parm beside them when it starts SITL.

ArduPilot is free software under the GNU GPL v3; README.txt in the folder says
where its source is. Standard library only.

  python get_ardupilot.py --out DIR [--force]
"""
import argparse
import datetime as dt
import os
import re
import sys
import urllib.request

BASE = "https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/"
COPTER_PARM = ("https://raw.githubusercontent.com/ArduPilot/ardupilot/master/"
               "Tools/autotest/default_params/copter.parm")
UA = "kestrel ardupilot-sitl fetch (https://github.com/henriharmaala1-source/Assembly-grapher)"


def get(url, timeout=120):
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--force", action="store_true", help="fetch again even if it is there")
    a = ap.parse_args()
    if not sys.platform.startswith(("win", "cygwin")):
        print("[ardupilot] this fetches ArduPilot's WINDOWS build. Elsewhere, build arducopter "
              "(RUN_ME_windows.txt, SITL: ./waf configure --board sitl && ./waf copter) and put it in "
              + a.out + "/arducopter")
        return 2
    os.makedirs(a.out, exist_ok=True)
    print("[ardupilot] listing %s" % BASE, flush=True)
    page = get(BASE).decode("utf-8", "replace")
    dlls = sorted(set(re.findall(r'href="(?:[^"]*/)?(cyg[^"/]*\.dll)"', page)))
    if "ArduCopter.elf.exe" not in page:
        print("[ardupilot] ArduCopter.elf.exe is not listed at %s any more: get SITL from Mission Planner's "
              "simulator instead (RUN_ME_windows.txt)" % BASE)
        return 1
    files = ["ArduCopter.elf.exe", "git.txt"] + dlls
    for f in files:
        p = os.path.join(a.out, f)
        if os.path.exists(p) and os.path.getsize(p) > 0 and not a.force:
            print("[ardupilot]   %-22s already here" % f, flush=True)
            continue
        body = get(BASE + f)
        with open(p, "wb") as fh:
            fh.write(body)
        print("[ardupilot]   %-22s %8.1f kB" % (f, len(body) / 1024.0), flush=True)
    parm = os.path.join(a.out, "copter.parm")
    if not os.path.exists(parm) or a.force:
        with open(parm, "wb") as fh:
            fh.write(get(COPTER_PARM))
        print("[ardupilot]   %-22s ArduPilot's default copter parameters" % "copter.parm", flush=True)
    commit = ""
    try:
        with open(os.path.join(a.out, "git.txt"), encoding="utf-8", errors="replace") as fh:
            commit = fh.readline().strip()
    except OSError:
        pass
    with open(os.path.join(a.out, "README.txt"), "w", encoding="utf-8") as fh:
        fh.write("ArduCopter SITL for Windows: ArduPilot's own Cygwin build, fetched %s from\n%s\n"
                 "(the build Mission Planner's simulator uses). git.txt names the commit%s.\n\n"
                 "ArduPilot is free software under the GNU GPL v3: its source is at\n"
                 "https://github.com/ArduPilot/ardupilot (that commit). The cyg*.dll files are\n"
                 "Cygwin's (https://cygwin.com). copter.parm is ArduPilot's\n"
                 "Tools/autotest/default_params/copter.parm; kestrel_*.parm are kestrel's own.\n\n"
                 "kestrel sitl --ardupilot auto starts ArduCopter.elf.exe from this folder; its\n"
                 "eeprom.bin, logs and arducopter.log land here.\n"
                 % (dt.date.today().isoformat(), BASE, (": " + commit) if commit else ""))
    print("[ardupilot] done: %s (%s). kestrel sitl --ardupilot auto now starts it." % (a.out, commit or "commit unknown"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
