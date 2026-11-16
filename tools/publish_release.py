#!/usr/bin/env python3
"""Publish a release to GitHub: what every bench's SYSTEM > CHECK FOR UPDATES then offers.

    python tools/publish_release.py              build, write the manifest, commit, push
    python tools/publish_release.py --no-push    the same, but don't push
    python tools/publish_release.py --skip-build reuse the last firmware build

Run it from a clean checkout (commit your changes first). It:
  1. builds the firmware with PlatformIO (firmware/platformio.ini, env fbpcb);
  2. copies the app image and the full factory image to firmware/release/;
  3. writes release/manifest.json: the app version (pi/flowbench/__init__.py) and every app file
     under pi/ as committed, with its SHA-256, plus the firmware version (FW_VERSION in
     firmware/src/main.cpp) and the two images' SHA-256;
  4. commits that and pushes.

Benches only offer an update whose version number is higher than what they run, so bump
__version__ and/or FW_VERSION first.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FW_DIR = ROOT / "firmware"
BUILD = FW_DIR / ".pio" / "build" / "fbpcb"
RELEASE_FW = FW_DIR / "release"
MANIFEST = ROOT / "release" / "manifest.json"
KEEP_LOCAL = ("config.yaml", "state.json", "state_sim.json", "hub_state.json")

sys.path.insert(0, str(ROOT / "pi"))
from flowbench.hub import check_image, version_tuple  # noqa: E402


def git(*args: str, binary: bool = False):
    out = subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, check=True)
    return out.stdout if binary else out.stdout.decode("utf-8").strip()


def read_version(path: Path, pattern: str) -> str:
    m = re.search(pattern, path.read_text(encoding="utf-8"))
    if not m:
        sys.exit(f"no version found in {path}")
    return m.group(1)


def find_pio() -> str:
    for p in (shutil.which("pio"), Path.home() / ".platformio/penv/Scripts/pio.exe",
              Path.home() / ".platformio/penv/bin/pio"):
        if p and Path(p).exists():
            return str(p)
    sys.exit("PlatformIO not found: install it, or pass --skip-build with a build already made")


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--no-push", action="store_true")
    ap.add_argument("--skip-build", action="store_true")
    ap.add_argument("--notes", default="", help="a line for the manifest, shown nowhere yet")
    args = ap.parse_args()

    dirty = git("status", "--porcelain", "--", "pi", "firmware/src", "firmware/platformio.ini")
    if dirty:
        sys.exit("Commit these first, so the release matches what's on GitHub:\n" + dirty)

    app_version = read_version(ROOT / "pi/flowbench/__init__.py", r'__version__\s*=\s*"([^"]+)"')
    fw_version = read_version(FW_DIR / "src/main.cpp", r'#define\s+FW_VERSION\s+"([^"]+)"')
    if MANIFEST.exists():
        old = json.loads(MANIFEST.read_text(encoding="utf-8"))
        if version_tuple(app_version) <= version_tuple(old["app"]["version"]) and \
                version_tuple(fw_version) <= version_tuple(old["firmware"]["version"]):
            print(f"Note: neither version went up (app {app_version}, firmware {fw_version}); "
                  "benches won't offer this release as an update.")

    if not args.skip_build:
        env = dict(os.environ)
        env.pop("MSYSTEM", None)          # pioarduino refuses to run under Git Bash's MSYS
        print("Building the firmware...")
        subprocess.run([find_pio(), "run", "-e", "fbpcb", "-d", str(FW_DIR)], check=True, env=env)

    app_img = (BUILD / "firmware.bin").read_bytes()
    factory_img = (BUILD / "firmware.factory.bin").read_bytes()
    check_image(app_img)
    check_image(factory_img)
    if f'"{fw_version}"'.encode() not in app_img and fw_version.encode() not in app_img:
        sys.exit(f"the firmware build doesn't contain FW_VERSION {fw_version}: rebuild it")
    RELEASE_FW.mkdir(exist_ok=True)
    (RELEASE_FW / "flowbench-fw.bin").write_bytes(app_img)
    (RELEASE_FW / "flowbench-fw-factory.bin").write_bytes(factory_img)

    # The app files exactly as committed: what raw.githubusercontent.com will serve.
    files = []
    for path in git("ls-files", "pi").splitlines():
        rel = path[len("pi/"):]
        if Path(rel).name in KEEP_LOCAL:
            continue
        blob = git("cat-file", "blob", f"HEAD:{path}", binary=True)
        files.append({"path": rel, "sha256": sha256(blob), "size": len(blob)})

    manifest = {
        "schema": 1,
        "published": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "commit": git("rev-parse", "HEAD"),
        "notes": args.notes,
        "app": {"version": app_version, "root": "pi", "files": files},
        "firmware": {
            "version": fw_version, "board": "FB-PCB-1", "chip": "esp32s3",
            "app": {"path": "firmware/release/flowbench-fw.bin", "offset": "0x10000",
                    "sha256": sha256(app_img), "size": len(app_img)},
            "factory": {"path": "firmware/release/flowbench-fw-factory.bin", "offset": "0x0",
                        "sha256": sha256(factory_img), "size": len(factory_img)},
        },
    }
    MANIFEST.parent.mkdir(exist_ok=True)
    MANIFEST.write_text(json.dumps(manifest, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(f"Release: app {app_version} ({len(files)} files), firmware {fw_version} "
          f"({len(app_img):,} bytes)")

    git("add", "release/manifest.json", "firmware/release/flowbench-fw.bin",
        "firmware/release/flowbench-fw-factory.bin")
    if git("diff", "--cached", "--name-only"):
        git("commit", "-m", f"Release: app {app_version}, firmware {fw_version}")
        print("Committed.")
    else:
        print("Nothing changed since the last release.")
    if not args.no_push:
        subprocess.run(["git", "-C", str(ROOT), "push"], check=True)
        print("Pushed. Benches see it at their next update check (start-up, or SYSTEM).")


if __name__ == "__main__":
    main()
