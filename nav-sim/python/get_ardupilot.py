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
import urllib.parse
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
    hrefs = [h.split("/")[-1] for h in re.findall(r'href="([^"?#]+)"', page)]
    hrefs = [urllib.parse.unquote(h) for h in hrefs if h and not h.endswith("/")]
    dlls = sorted(set(h for h in hrefs if re.match(r"(?i)cyg.*\.dll$", h)))
    # THE COPTER, BY WHATEVER NAME IT HAS THERE: ArduPilot's build script
    # calls it ArduCopter.elf.exe, Mission Planner has fetched ArduCopter.elf;
    # take what the page lists, else try the names directly.
    listed = [h for h in hrefs if re.match(r"(?i)arducopter(\.elf)?(\.exe)?$", h)]
    tries = sorted(set(listed), key=lambda h: (not h.lower().endswith(".exe"), h)) + \
        ["ArduCopter.elf.exe", "ArduCopter.elf", "ArduCopter.exe"]
    exe = os.path.join(a.out, "ArduCopter.elf.exe")      # what kestrel starts, whatever it was called there
    got = None
    if os.path.exists(exe) and os.path.getsize(exe) > 0 and not a.force:
        got = "already here"
    for name in ([] if got else tries):
        try:
            body = get(BASE + urllib.parse.quote(name))
        except Exception as e:  # 404 and the like: the next name
            print("[ardupilot]   %-22s not there (%s)" % (name, e), flush=True)
            continue
        if len(body) < 100000 or body[:2] != b"MZ":
            print("[ardupilot]   %-22s is not a Windows program (%d bytes)" % (name, len(body)), flush=True)
            continue
        with open(exe, "wb") as fh:
            fh.write(body)
        got = name
        print("[ardupilot]   %-22s %8.1f kB -> ArduCopter.elf.exe" % (name, len(body) / 1024.0), flush=True)
        break
    if not got:
        print("[ardupilot] no ArduCopter program at %s. What the page lists:" % BASE)
        for h in hrefs[:60]:
            print("[ardupilot]     " + h)
        print("[ardupilot] Paste this output back; meanwhile Mission Planner's simulator works (RUN_ME_windows.txt).")
        return 1
    if not dlls:   # the page did not list them: the ones a Cygwin C++ program needs
        dlls = ["cygwin1.dll", "cyggcc_s-seh-1.dll", "cygstdc++-6.dll"]
    for f in ["git.txt"] + dlls:
        p = os.path.join(a.out, f)
        if os.path.exists(p) and os.path.getsize(p) > 0 and not a.force:
            print("[ardupilot]   %-22s already here" % f, flush=True)
            continue
        try:
            body = get(BASE + urllib.parse.quote(f))
        except Exception as e:
            print("[ardupilot]   %-22s not fetched (%s)%s" % (f, e, "" if f == "git.txt" else " -- SITL may not start"),
                  flush=True)
            continue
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
