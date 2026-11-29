"""Download llama.cpp + GGUF models on first run and start/stop the two llama-server processes.

Everything lands inside the project folder (llama/, models/). Downloads resume if interrupted.
"""
from __future__ import annotations

import atexit
import os
import re
import shutil
import subprocess
import sys
import time
import zipfile
from pathlib import Path

import httpx

from sim.config import ROOT, data_dir

IS_WINDOWS = sys.platform.startswith("win")
EXE = "llama-server.exe" if IS_WINDOWS else "llama-server"
RELEASES_API = "https://api.github.com/repos/ggml-org/llama.cpp/releases"


def _path(p: str) -> Path:
    q = Path(p)
    return q if q.is_absolute() else ROOT / q


def find_server_binary(sc: dict) -> Path | None:
    explicit = sc.get("server_binary")
    if explicit and _path(explicit).exists():
        return _path(explicit)
    d = _path(sc.get("llama_dir", "llama"))
    if d.exists():
        for p in d.rglob(EXE):
            return p
    found = shutil.which("llama-server")
    return Path(found) if found else None


def has_nvidia_gpu() -> bool:
    return shutil.which("nvidia-smi") is not None


def download(url: str, dest: Path, label: str, client: httpx.Client | None = None) -> None:
    """Stream to dest.part with resume and a console progress line, then rename."""
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_suffix(dest.suffix + ".part")
    have = part.stat().st_size if part.exists() else 0
    headers = {"Range": f"bytes={have}-"} if have else {}
    own = client is None
    client = client or httpx.Client(follow_redirects=True, timeout=httpx.Timeout(60, read=300))
    try:
        with client.stream("GET", url, headers=headers) as r:
            if r.status_code == 416:  # already complete
                part.replace(dest)
                return
            if r.status_code >= 400:
                raise RuntimeError(f"HTTP {r.status_code} for {url}")
            if have and r.status_code != 206:
                have = 0  # server ignored the range: start over
            total = int(r.headers.get("content-length", 0)) + have
            done, last = have, 0.0
            with part.open("ab" if have else "wb") as f:
                for chunk in r.iter_bytes(1 << 20):
                    f.write(chunk)
                    done += len(chunk)
                    now = time.monotonic()
                    if now - last > 0.5:
                        last = now
                        pct = f"{done / total * 100:5.1f}%" if total else ""
                        print(f"\r  {label}: {done / 1e6:8.1f} MB {pct}", end="", flush=True)
        print(f"\r  {label}: {done / 1e6:8.1f} MB done.          ")
        part.replace(dest)
    finally:
        if own:
            client.close()


def pick_release_assets(assets: list[dict], build: str, fallback: bool = True) -> list[dict]:
    """Choose the Windows llama.cpp zip (and CUDA runtime zip) from a GitHub release asset list."""
    names = {a["name"]: a for a in assets}
    if build == "cuda":
        main = [n for n in names if re.search(r"bin-win-cuda-?(12|cu12)[\d.]*-x64\.zip$", n)]
        if not main:
            main = [n for n in names if re.search(r"bin-win-cuda.*-x64\.zip$", n)]
        if not main:
            return pick_release_assets(assets, "vulkan") if fallback else []
        main.sort()
        chosen = main[-1]
        ver = re.search(r"cuda-?(?:cu)?([\d.]+)", chosen)
        rt = [n for n in names if n.startswith("cudart") and "win" in n and (not ver or ver.group(1) in n)]
        return [names[chosen]] + ([names[sorted(rt)[-1]]] if rt else [])
    pattern = {"vulkan": r"bin-win-vulkan-x64\.zip$", "cpu": r"bin-win-(cpu|avx2)-x64\.zip$"}[build]
    main = [n for n in names if re.search(pattern, n)]
    if not main and build == "vulkan" and fallback:
        return pick_release_assets(assets, "cpu")
    return [names[sorted(main)[-1]]] if main else []


def find_release_assets(releases: list[dict], build: str) -> tuple[str, list[dict]]:
    """Newest release that actually contains the wanted Windows build. GitHub's "latest" release is not
    always a build release, so we scan the recent list (preferred build first, then fallbacks)."""
    order = {"cuda": ["cuda", "vulkan", "cpu"], "vulkan": ["vulkan", "cpu"], "cpu": ["cpu"]}[build]
    for b in order:
        for rel in releases:
            if rel.get("draft"):
                continue
            assets = pick_release_assets(rel.get("assets", []), b, fallback=False)
            if assets:
                return rel.get("tag_name", "?"), assets
    return "", []


def _extract_local_zips(target: Path) -> None:
    """Extract any llama.cpp zips sitting in the llama folder (also supports manual downloads)."""
    for z in sorted(target.glob("*.zip")):
        try:
            with zipfile.ZipFile(z) as zf:
                zf.extractall(target)
            z.unlink()
        except zipfile.BadZipFile:
            print(f"  {z.name} is not a valid zip (incomplete download?) - delete it and try again.")
    exe = next(target.rglob(EXE), None)
    if exe is not None and exe.parent != target:
        for dll in target.glob("*.dll"):  # CUDA runtime DLLs must sit next to llama-server.exe
            dest = exe.parent / dll.name
            if not dest.exists():
                shutil.copy2(dll, dest)


MANUAL_HELP = (
    "  Manual fix: open https://github.com/ggml-org/llama.cpp/releases, pick the newest release that has\n"
    "  'llama-...-bin-win-cuda-12.x-x64.zip' and 'cudart-llama-bin-win-cuda-12.x-x64.zip' under Assets,\n"
    "  download both and put the .zip files (no need to unzip) into: {target}\n"
    "  Then start the simulator again."
)


def ensure_llama(sc: dict) -> Path | None:
    target = _path(sc.get("llama_dir", "llama"))
    target.mkdir(parents=True, exist_ok=True)
    _extract_local_zips(target)
    binary = find_server_binary(sc)
    if binary:
        return binary
    if not IS_WINDOWS:
        print("  llama-server not found. On Linux/macOS install llama.cpp yourself and set "
              "llm.servers.server_binary in config.yaml.")
        return None
    build = sc.get("build", "auto")
    if build == "auto":
        build = "cuda" if has_nvidia_gpu() else "vulkan"
    print(f"Downloading llama.cpp ({build} build) from GitHub - one time...")
    tag = sc.get("release_tag")
    url = f"{RELEASES_API}/tags/{tag}" if tag else f"{RELEASES_API}?per_page=30"
    try:
        with httpx.Client(follow_redirects=True, timeout=60) as c:
            r = c.get(url, headers={"Accept": "application/vnd.github+json"})
            if r.status_code == 403:
                raise RuntimeError("GitHub API rate limit reached; wait an hour or download manually")
            r.raise_for_status()
            data = r.json()
            tag, assets = find_release_assets(data if isinstance(data, list) else [data], build)
            if not assets:
                raise RuntimeError("no Windows llama.cpp build found in the recent releases")
            print(f"  using llama.cpp release {tag}: " + ", ".join(a["name"] for a in assets))
            for a in assets:
                download(a["browser_download_url"], target / a["name"], a["name"], c)
    except Exception:
        print(MANUAL_HELP.format(target=target))
        raise
    _extract_local_zips(target)
    binary = find_server_binary(sc)
    if binary is None:
        print(MANUAL_HELP.format(target=target))
        raise RuntimeError("llama-server.exe not found after extracting")
    return binary


def ensure_models(sc: dict) -> dict:
    out = {}
    models = _path(sc.get("models_dir", "models"))
    for role in ("citizen", "gm"):
        m = sc[role]
        dest = models / m["file"]
        if not dest.exists():
            print(f"Downloading {role} model {m['file']} - one time (about {m.get('size_gb', '?')} GB)...")
            download(m["url"], dest, m["file"])
        out[role] = dest
    return out


class ServerManager:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.sc = cfg["llm"].get("servers", {})
        self.procs: dict[str, subprocess.Popen] = {}
        self.message = ""
        atexit.register(self.stop)

    def prepare_and_start(self) -> str:
        """Blocking: download if needed, then launch servers. Returns a status message."""
        if not self.sc.get("autostart", True):
            self.message = "autostart off: using the servers configured in llm.citizen/gm.base_url"
            return self.message
        try:
            binary = ensure_llama(self.sc)
            if binary is None:
                self.message = "llama-server not available; running numbers only"
                return self.message
            models = ensure_models(self.sc)
        except Exception as exc:  # network trouble must not stop the simulation
            self.message = f"LLM setup failed ({exc}); running numbers only. Fix and restart to retry."
            return self.message
        for role in ("citizen", "gm"):
            self._launch(role, binary, models[role])
        self.message = "starting local LLM servers"
        return self.message

    def _launch(self, role: str, binary: Path, model: Path) -> None:
        rc = self.cfg["llm"][role]
        m = self.sc[role]
        port = int(rc["base_url"].rstrip("/").rsplit(":", 1)[1].split("/")[0])
        if _port_open(port):
            return  # something (perhaps an earlier run) is already serving there
        args = [str(binary), "-m", str(model), "--host", "127.0.0.1", "--port", str(port),
                "-ngl", str(m.get("gpu_layers", 99)), "-c", str(m.get("ctx", 8192)),
                "-np", str(rc.get("parallel", 4))] + [str(a) for a in m.get("extra_args", [])]
        log = (data_dir(self.cfg, "logs") / f"llama-{role}.log").open("w", encoding="utf-8")
        flags = subprocess.CREATE_NO_WINDOW if IS_WINDOWS else 0
        self.procs[role] = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, cwd=str(binary.parent),
                                            creationflags=flags)

    def stop(self) -> None:
        for p in self.procs.values():
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
        self.procs.clear()

    def crashed(self) -> list[str]:
        return [r for r, p in self.procs.items() if p.poll() is not None]


def _port_open(port: int) -> bool:
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.3)
        return s.connect_ex(("127.0.0.1", port)) == 0
