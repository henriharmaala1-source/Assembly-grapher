#!/bin/bash
# Builds DragCAD.exe with the solver inside. Usage: ./build.sh <folder with the OpenFOAM Windows bin folder> <folder with OpenFOAM sources: COPYING, etc/> <folder with mpi.h>
# Needs: go, node with three@0.180 and esbuild in web/node_modules, x86_64-w64-mingw32-gcc, xz, python3.
# If solver.tar.xz is already there it is reused: ./build.sh
set -e; cd "$(dirname "$0")"; if [ -n "$1" ] || [ ! -e solver.tar.xz ]; then B=${1:?}; SRC=${2:?}; MPI=${3:?}; W=${WORK:-$(mktemp -d)}; P=$W/pack; rm -rf "$P"; mkdir -p "$P/bin" "$P/etc"
python3 - "$B" "$P/bin" <<'PY'
import os, re, shutil, subprocess, sys                                    # copy only the programs we run and the libraries they load
B, O = sys.argv[1:]; have = {f.lower(): f for f in os.listdir(B)}; seen = set()
todo = ['blockmesh.exe', 'snappyhexmesh.exe', 'decomposepar.exe', 'simplefoam.exe', 'libforces.dll', 'libfieldfunctionobjects.dll', 'libsampling.dll', 'libutilityfunctionobjects.dll', 'libscotchdecomp.dll', 'libdecompositionmethods.dll', 'libturbulencemodels.dll', 'libincompressibleturbulencemodels.dll']
while todo:
    f = todo.pop().lower()
    if f in seen or f not in have: continue
    seen.add(f); shutil.copy(os.path.join(B, have[f]), O); subprocess.run(['x86_64-w64-mingw32-strip', os.path.join(O, have[f])], stderr=subprocess.DEVNULL)
    todo += re.findall(r'DLL Name: (\S+)', subprocess.run(['x86_64-w64-mingw32-objdump', '-p', os.path.join(B, have[f])], capture_output=True, text=True).stdout)
print(len(os.listdir(O)), 'solver files')
PY
x86_64-w64-mingw32-gcc -O2 -shared -static-libgcc -I"$MPI" -o "$P/bin/msmpi.dll" minimpi/minimpi.c minimpi/stubs.c
cp "$SRC/etc/controlDict" "$SRC/etc/cellModels" "$P/etc/"; cp "$SRC/COPYING" "$P/COPYING-OpenFOAM.txt"
tar -C "$P" --sort=name --owner=0 --group=0 --numeric-owner --mtime=2025-12-22 -cf - . | xz -9e -T0 > solver.tar.xz; sha256sum solver.tar.xz | cut -c1-12 | tr -d '\n' > solver.id; fi
node web/build.mjs; mkdir -p dist; GOOS=windows GOARCH=amd64 CGO_ENABLED=0 go build -trimpath -tags pack -ldflags "-s -w -H windowsgui" -o dist/DragCAD.exe .
ls -l dist/DragCAD.exe solver.tar.xz
