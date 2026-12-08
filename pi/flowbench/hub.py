"""The GitHub hub: install updates from the code's repository, and share test data through the
team's data repository.

Two repositories, as for the DIY Dyno: the code (github.com/TheESTest/Flow_Bench) is public, so
every bench installs updates from one place without a token; the test data
(github.com/TheESTest/Flow_Bench_Data) is private, because each test names a customer and a part.
Set hub.data_repo to the code's repository to keep everything in one.

  Data       Each test folder goes to data/<bench id>/<test folder>/ in the data repository, one
             commit per sync. Tests are queued as they're saved and synced in the background, so a
             test finished while the network is down still reaches the repository later.
  Updates    release/manifest.json names the current app files and firmware images with their
             SHA-256. Everything is downloaded to a staging folder and checked (hashes, and that
             the Python compiles) before anything is replaced; the old files are kept in a backup
             folder. config.yaml is never touched: it belongs to the bench.
  Firmware   The image is downloaded and checked the same way (plus its ESP32-S3 header), then
             flashed with esptool over the board's USB link. Flashing is always a separate,
             deliberate step: it restarts the board that switches the vacuum motors.

The token (a fine-grained personal access token with read/write access to the data repository's
contents, and nothing else) comes from FLOWBENCH_GITHUB_TOKEN or the token file
(~/.config/flowbench/github_token by default). It is only ever sent to api.github.com, and only for
the data repository while the code has its own; it never goes into a log, a dialog or a data file.
Updating from the public code repository needs no token; uploading always does.

Command line (for SSH, or a bench without the screen):
    python3 -m flowbench.hub status | check | update [--yes] | flash [--port P] [--factory] | sync [--all]
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import py_compile
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Callable, Optional

from . import __version__

DEFAULTS = {
    "repo": "TheESTest/Flow_Bench",      # the code: public, so updates need no token
    "branch": "main",
    "data_repo": "TheESTest/Flow_Bench_Data",   # the test data: private; uploads need the token
    "data_branch": "main",
    "bench_id": None,                    # None: the hostname plus a stable machine id
    "token_file": "~/.config/flowbench/github_token",
    "auto_upload": True,                 # sync saved tests in the background
    "sync_minutes": 10,                  # how often, while there's something to send
    "check_updates": True,               # look for a newer release at start-up
}
TOKEN_ENV = "FLOWBENCH_GITHUB_TOKEN"
MANIFEST_PATH = "release/manifest.json"
DATA_DIR = "data"
UPLOAD_MAX_BYTES = 20 * 1024 * 1024
TIMEOUT_S = 30
ESP32S3_CHIP_ID = 9                      # esptool's image header: chip id of the ESP32-S3
# Never replaced by an update: the bench's own settings, state and secrets.
KEEP_LOCAL = ("config.yaml", "state.json", "state_sim.json", "hub_state.json")


class HubError(Exception):
    """Something the operator should be told, in plain words."""


# ================================================================ configuration
def hub_config(cfg: Optional[dict]) -> dict:
    out = dict(DEFAULTS)
    out.update({k: v for k, v in ((cfg or {}).get("hub") or {}).items() if v is not None})
    return out


def read_token(conf: dict) -> Optional[str]:
    tok = os.environ.get(TOKEN_ENV, "").strip()
    if tok:
        return tok
    try:
        return Path(conf["token_file"]).expanduser().read_text(encoding="utf-8").strip() or None
    except OSError:
        return None


def bench_id(conf: dict) -> str:
    """Names this bench's folder under data/. Set hub.bench_id to choose it; otherwise the hostname
    plus a short id that stays the same for this machine, so two Pis called "flowbench" don't mix."""
    if conf.get("bench_id"):
        return _safe_name(str(conf["bench_id"]))
    host = _safe_name(socket.gethostname() or "bench")
    mid = ""
    for p in ("/etc/machine-id", "/var/lib/dbus/machine-id"):
        try:
            mid = Path(p).read_text().strip()
            break
        except OSError:
            continue
    if not mid:
        import uuid
        mid = f"{uuid.getnode():012x}"
    return f"{host}-{hashlib.sha256(mid.encode()).hexdigest()[:6]}"


def _safe_name(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "-", s).strip("-.")[:60] or "bench"


def scrub(text, token: Optional[str]) -> str:
    """Never let a token reach a dialog, a log line or a saved file."""
    s = str(text)
    return s.replace(token, "<token>") if token else s


def version_tuple(v: Optional[str]) -> tuple:
    nums = re.findall(r"\d+", v or "")
    return tuple(int(n) for n in nums[:3]) if nums else ()


def is_newer(remote: Optional[str], local: Optional[str]) -> bool:
    r, l = version_tuple(remote), version_tuple(local)
    return bool(r) and (not l or r > l)


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


# ================================================================ GitHub
Http = Callable[[str, str, dict, Optional[bytes]], tuple]   # (method, url, headers, body) -> (status, bytes)


def urllib_http(method: str, url: str, headers: dict, body: Optional[bytes]) -> tuple:
    req = urllib.request.Request(url, data=body, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=TIMEOUT_S) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


class GitHub:
    API = "https://api.github.com"
    RAW = "https://raw.githubusercontent.com"

    def __init__(self, repo: str, branch: str = "main", token: Optional[str] = None,
                 http: Http = urllib_http):
        self.repo, self.branch, self.token, self.http = repo, branch, token, http

    # ------------------------------------------------------------ plumbing
    def _call(self, method: str, url: str, body=None, accept: str = "application/vnd.github+json",
              ok=(200, 201)) -> bytes:
        headers = {"Accept": accept, "User-Agent": f"flowbench/{__version__}",
                   "X-GitHub-Api-Version": "2022-11-28"}
        data = None
        if body is not None:
            data = json.dumps(body).encode()
            headers["Content-Type"] = "application/json"
        if self.token and url.startswith(self.API):
            headers["Authorization"] = f"Bearer {self.token}"
        try:
            status, raw = self.http(method, url, headers, data)
        except Exception as e:                      # DNS, timeout, refused...
            raise HubError(f"can't reach GitHub ({scrub(e, self.token)})") from None
        if status not in ok:
            raise HubError(self._explain(status, raw, url))
        return raw

    def _explain(self, status: int, raw: bytes, url: str) -> str:
        try:
            msg = json.loads(raw.decode("utf-8", "replace")).get("message", "")
        except (ValueError, AttributeError):
            msg = ""
        if status in (401, 403):
            return ("GitHub refused the token: it needs read and write access to the contents of "
                    f"{self.repo}" if self.token else f"{self.repo} needs a GitHub token")
        if status == 404:
            return (f"not found on GitHub: {self._short(url)}"
                    + ("" if self.token else f" (if {self.repo} is private, this bench needs a token)"))
        return scrub(f"GitHub said HTTP {status}{': ' + msg if msg else ''}", self.token)

    def _short(self, url: str) -> str:
        return urllib.parse.unquote(url.split(self.repo, 1)[-1].lstrip("/"))

    def _api(self, path: str) -> str:
        return f"{self.API}/repos/{self.repo}/{path}"

    # ------------------------------------------------------------ reading
    def fetch(self, path: str, ref: Optional[str] = None) -> bytes:
        """One file, from the branch or from a given commit. With a token through the API (works
        for private repos), without one from raw.githubusercontent.com (public repos)."""
        ref = ref or self.branch
        quoted = urllib.parse.quote(path)
        if self.token:
            return self._call("GET", self._api(f"contents/{quoted}?ref={ref}"),
                              accept="application/vnd.github.raw")
        return self._call("GET", f"{self.RAW}/{self.repo}/{ref}/{quoted}")

    # ------------------------------------------------------------ writing
    def commit(self, files: dict, message: str, attempts: int = 3) -> str:
        """Create or replace (bytes) and delete (None) files in ONE commit on the branch.
        Retries if someone else pushed in between. Returns the new commit sha."""
        if not self.token:
            raise HubError("uploading needs a GitHub token (see README: Updates and data sharing)")
        blobs = {}
        for path, data in files.items():
            if data is not None:
                blobs[path] = json.loads(self._call("POST", self._api("git/blobs"), {
                    "content": base64.b64encode(data).decode("ascii"), "encoding": "base64"}))["sha"]
        for attempt in range(attempts):
            head = json.loads(self._call("GET", self._api(f"git/ref/heads/{self.branch}")))["object"]["sha"]
            base_tree = json.loads(self._call("GET", self._api(f"git/commits/{head}")))["tree"]["sha"]
            entries = [{"path": p, "mode": "100644", "type": "blob", "sha": blobs.get(p)} for p in files]
            tree = json.loads(self._call("POST", self._api("git/trees"),
                                         {"base_tree": base_tree, "tree": entries}))["sha"]
            new = json.loads(self._call("POST", self._api("git/commits"),
                                        {"message": message, "tree": tree, "parents": [head]}))["sha"]
            try:
                self._call("PATCH", self._api(f"git/refs/heads/{self.branch}"), {"sha": new, "force": False})
                return new
            except HubError:
                if attempt == attempts - 1:
                    raise
                time.sleep(1.0 + attempt)       # another bench pushed first: rebuild on top of it
        raise HubError("could not update the branch")


# ================================================================ updates
def check_image(data: bytes) -> None:
    """Refuse anything that isn't an ESP32-S3 flash image."""
    if len(data) < 24 or data[0] != 0xE9:
        raise HubError("the firmware file isn't an ESP32 image")
    chip = int.from_bytes(data[12:14], "little")
    if chip != ESP32S3_CHIP_ID:
        raise HubError(f"the firmware is for a different chip (id {chip}), not this board's ESP32-S3")


class Updater:
    """Fetch the release manifest; install app updates; download firmware for flashing."""

    def __init__(self, gh: GitHub, app_root: Path, cache_dir: Optional[Path] = None):
        self.gh = gh
        self.app_root = Path(app_root)
        self.cache_dir = Path(cache_dir) if cache_dir else self.app_root / "firmware_cache"

    def manifest(self) -> dict:
        try:
            m = json.loads(self.gh.fetch(MANIFEST_PATH).decode("utf-8"))
        except ValueError:
            raise HubError("the release manifest on GitHub is damaged") from None
        if m.get("schema") != 1 or "app" not in m:
            raise HubError("the release manifest is in a format this app doesn't know: update by hand")
        return m

    def check(self, board_fw: Optional[str] = None) -> dict:
        m = self.manifest()
        app_remote = m["app"].get("version")
        fw_remote = (m.get("firmware") or {}).get("version")
        return {"manifest": m, "app_local": __version__, "app_remote": app_remote,
                "app_newer": is_newer(app_remote, __version__), "fw_board": board_fw,
                "fw_remote": fw_remote, "fw_newer": is_newer(fw_remote, board_fw)}

    def install_app(self, manifest: dict, log: Callable[[str], None] = lambda s: None) -> dict:
        """Download, check, back up, replace. Nothing changes unless every file checks out."""
        app = manifest["app"]
        root = app.get("root", "pi").strip("/")
        files = [f for f in app.get("files", []) if Path(f["path"]).name not in KEEP_LOCAL]
        if not files:
            raise HubError("the release lists no app files")
        for f in files:
            rel = Path(f["path"])
            if rel.is_absolute() or ".." in rel.parts:
                raise HubError(f"refusing a file outside the app folder: {f['path']}")
        unwritable = [str(self.app_root / f["path"]) for f in files
                      if (self.app_root / f["path"]).exists() and not os.access(self.app_root / f["path"], os.W_OK)]
        if unwritable or not os.access(self.app_root, os.W_OK):
            raise HubError("can't write the app's files (were they created with sudo?) — "
                           f"fix with: sudo chown -R $USER {self.app_root}")

        # The files as they were when the release was published (its commit), not whatever the
        # branch holds now: a later push without a release can't break an install.
        ref = manifest.get("commit")
        staging = Path(tempfile.mkdtemp(prefix="flowbench-update-", dir=self.app_root))
        try:
            for i, f in enumerate(files, 1):
                log(f"Downloading {i}/{len(files)}: {f['path']}")
                data = self.gh.fetch(f"{root}/{f['path']}", ref=ref)
                if sha256(data) != f["sha256"]:
                    raise HubError(f"{f['path']} didn't download intact (checksum mismatch); nothing was changed")
                dest = staging / f["path"]
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(data)
                if dest.suffix == ".py":
                    try:
                        py_compile.compile(str(dest), doraise=True, cfile=str(dest) + "c.tmp")
                    except py_compile.PyCompileError as e:
                        raise HubError(f"{f['path']} doesn't compile; nothing was changed ({e.msg.strip()})") from None
                    finally:
                        Path(str(dest) + "c.tmp").unlink(missing_ok=True)

            stamp = time.strftime("%Y%m%d_%H%M%S")
            backup = self.app_root / "backups" / f"before_{app.get('version', 'update')}_{stamp}"
            for f in files:
                cur = self.app_root / f["path"]
                if cur.exists():
                    (backup / f["path"]).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(cur, backup / f["path"])
            changed = 0
            for f in files:
                target = self.app_root / f["path"]
                target.parent.mkdir(parents=True, exist_ok=True)
                new = (staging / f["path"]).read_bytes()
                if target.exists() and target.read_bytes() == new:
                    continue
                tmp = target.with_name(target.name + ".new")
                tmp.write_bytes(new)
                if target.exists():
                    shutil.copymode(target, tmp)
                elif target.suffix == ".sh":
                    tmp.chmod(0o755)
                os.replace(tmp, target)            # never a half-written file where the real one was
                changed += 1
            log(f"Installed {changed} changed files; previous copies in {backup}")
            return {"version": app.get("version"), "changed": changed, "backup": str(backup)}
        finally:
            shutil.rmtree(staging, ignore_errors=True)

    def fetch_firmware(self, manifest: dict, factory: bool = False) -> tuple:
        """Download and check the firmware image. Returns (path, offset, version)."""
        fw = manifest.get("firmware") or {}
        img = fw.get("factory" if factory else "app")
        if not img:
            raise HubError("the release has no firmware image")
        data = self.gh.fetch(img["path"])
        if sha256(data) != img["sha256"]:
            raise HubError("the firmware didn't download intact (checksum mismatch)")
        check_image(data)
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        path = self.cache_dir / f"flowbench-fw-{fw.get('version', 'x')}{'-factory' if factory else ''}.bin"
        path.write_bytes(data)
        return path, img.get("offset", "0x0" if factory else "0x10000"), fw.get("version")


# ================================================================ flashing
def find_esptool() -> Optional[list]:
    """esptool from: the venv flash_from_pi.sh makes, the PATH, or this Python."""
    home = Path.home()
    for p in (home / ".venvs/esptool/bin/esptool.py", home / ".venvs/esptool/bin/esptool"):
        if p.exists():
            return [str(p)]
    for name in ("esptool", "esptool.py"):
        found = shutil.which(name)
        if found:
            return [found]
    try:
        import esptool  # noqa: F401
        return [sys.executable, "-m", "esptool"]
    except ImportError:
        return None


def flash(port: str, image: Path, offset: str, log: Callable[[str], None] = lambda s: None) -> None:
    """Write an image to the board and restart it. Raises HubError on failure."""
    data = Path(image).read_bytes()
    check_image(data)
    tool = find_esptool()
    if not tool:
        raise HubError("esptool isn't installed. On the Pi: firmware/flash_from_pi.sh installs it, "
                       "or: python3 -m venv ~/.venvs/esptool && ~/.venvs/esptool/bin/pip install esptool")
    cmd = tool + ["--chip", "esp32s3", "--port", port, "--baud", "921600",
                  "--before", "default_reset", "--after", "hard_reset",
                  "write_flash", "--flash_mode", "keep", "--flash_freq", "keep", "--flash_size", "keep",
                  offset, str(image)]
    log(f"Flashing {Path(image).name} at {offset} on {port}...")
    # esptool prints Unicode progress bars; into a pipe on Windows that would crash it mid-flash
    # under the legacy code page. UTF-8 both ways.
    env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUTF8="1")
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace",
                             timeout=240, env=env)
    except (OSError, subprocess.SubprocessError) as e:
        raise HubError(f"couldn't run esptool: {e}") from None
    text = (out.stdout or "") + (out.stderr or "")
    if out.returncode != 0 or "Hash of data verified" not in text:
        tail = "\n".join(text.strip().splitlines()[-6:])
        raise HubError(f"esptool failed (exit {out.returncode}):\n{tail}")
    log("Flashed and verified; the board is restarting.")


# ================================================================ data
class DataSync:
    """Queue saved tests and publish them under data/<bench id>/.

    The app marks a test as it saves; sync() runs on a background thread. A test saved again
    while its upload is in flight stays queued (each entry remembers when it was marked)."""

    def __init__(self, gh_factory: Callable[[], GitHub], bench: str, state_file: Path,
                 repo: Optional[str] = None, legacy_repo: Optional[str] = None):
        """repo: the repository the data goes to. legacy_repo: the one a state file that names
        none was about (written by app 2.2 or earlier, when the data shared the code's)."""
        self.gh_factory, self.bench, self.state_file = gh_factory, bench, Path(state_file)
        self.repo, self.legacy_repo = repo, legacy_repo or repo
        self._lock = threading.Lock()
        self.state = self._load()

    def _load(self) -> dict:
        s = {"dirty": {}, "uploaded": {}}
        try:
            got = json.loads(self.state_file.read_text(encoding="utf-8"))
            if isinstance(got, dict):
                s = got
                d = s.get("dirty") or {}
                s["dirty"] = {f: 0.0 for f in d} if isinstance(d, list) else dict(d)
                s.setdefault("uploaded", {})
        except (OSError, ValueError):
            pass
        # What has been uploaded is a record of one repository. Moved to another, it starts again
        # empty: each test then goes up whole the next time it's sent, not just its changed files,
        # and nothing is deleted there that was never there.
        if self.repo:
            if (s.get("repo") or self.legacy_repo) != self.repo:
                s["uploaded"] = {}
            s["repo"] = self.repo
        return s

    def _save(self) -> None:            # callers hold the lock
        try:
            tmp = self.state_file.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.state, indent=1), encoding="utf-8")
            os.replace(tmp, self.state_file)
        except OSError:
            pass                             # bookkeeping must never stop a test being recorded

    def mark_dirty(self, folder) -> None:
        f = str(Path(folder).resolve())
        with self._lock:
            self.state["dirty"][f] = time.time()
            self._save()

    def pending(self) -> list:
        with self._lock:
            queued = list(self.state["dirty"])
        return [f for f in queued if (Path(f) / "test.json").exists()]

    @staticmethod
    def _test_key(folder: Path) -> str:
        try:
            created = json.loads((folder / "test.json").read_text(encoding="utf-8")).get("created")
        except (OSError, ValueError):
            created = None
        return created or folder.name

    def sync(self) -> dict:
        """Publish every queued test in one commit. Failures leave them queued."""
        started = time.time()
        queued = self.pending()
        if not queued:
            with self._lock:
                for f in [f for f in self.state["dirty"] if not (Path(f) / "test.json").exists()]:
                    del self.state["dirty"][f]          # deleted since it was queued
                self._save()
            return {"tests": 0, "files": 0, "commit": None, "skipped": []}
        with self._lock:
            uploaded = json.loads(json.dumps(self.state["uploaded"]))
        files, skipped, plans = {}, [], []
        for f in queued:
            folder = Path(f)
            key = self._test_key(folder)
            remote = f"{DATA_DIR}/{self.bench}/{folder.name}"
            before = uploaded.get(key, {})
            old_remote, old_files = before.get("remote"), before.get("files", {})
            now = {}
            for p in sorted(folder.iterdir()):
                if p.is_file() and (p.name == "test.json" or p.suffix == ".csv"):
                    data = p.read_bytes()
                    if len(data) > UPLOAD_MAX_BYTES:
                        skipped.append(f"{folder.name}/{p.name} is over {UPLOAD_MAX_BYTES // 2**20} MB")
                        continue
                    now[p.name] = sha256(data)
                    if old_remote != remote or old_files.get(p.name) != now[p.name]:
                        files[f"{remote}/{p.name}"] = data
            if old_remote and old_remote != remote:            # the folder was renamed
                for name in old_files:
                    files[f"{old_remote}/{name}"] = None
            elif old_remote:
                for name in old_files:                         # a run deleted since
                    if name not in now:
                        files[f"{remote}/{name}"] = None
            plans.append((key, remote, now))
        sha = None
        if files:
            gh = self.gh_factory()
            n = len(queued)
            message = f"Data from {self.bench}: {n} test{'s' if n != 1 else ''}"
            try:
                sha = gh.commit(files, message)
            except HubError:
                # A file this bench meant to remove may already be gone on GitHub (tidied by
                # hand): that mustn't block the data itself.
                deletes = [p for p, v in files.items() if v is None]
                keep = {p: v for p, v in files.items() if v is not None}
                if not deletes:
                    raise
                sha = gh.commit(keep, message) if keep else None
                skipped.append(f"couldn't remove {len(deletes)} old file(s) on GitHub")
        with self._lock:
            for key, remote, now in plans:
                self.state["uploaded"][key] = {"remote": remote, "files": now}
            for f in queued:
                if self.state["dirty"].get(f, 0.0) <= started:   # not saved again since
                    self.state["dirty"].pop(f, None)
            self.state["last_sync"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._save()
        return {"tests": len(queued), "files": sum(1 for v in files.values() if v is not None),
                "commit": sha, "skipped": skipped}


# ================================================================ wiring it together
class Hub:
    """What the app and the command line use."""

    def __init__(self, cfg: dict, app_root: Path, data_root: Path, http: Http = urllib_http):
        self.conf = hub_config(cfg)
        self.app_root = Path(app_root)
        self.http = http
        self.bench = bench_id(self.conf)
        self.data = DataSync(self.data_github, self.bench, self.app_root / "hub_state.json",
                             repo=self.conf["data_repo"], legacy_repo=self.conf["repo"])
        self.data_root = Path(data_root).expanduser()

    @property
    def split(self) -> bool:
        """The data has its own repository (the usual: public code, private data)."""
        return self.conf["data_repo"] != self.conf["repo"]

    def github(self) -> GitHub:
        """The code's repository, for updates. With the data in its own repository the code is
        public, so this goes without the token: it can write the data, and never needs to leave
        the bench for anything else. With both in one repository, the token serves both."""
        return GitHub(self.conf["repo"], self.conf["branch"],
                      None if self.split else read_token(self.conf), self.http)

    def data_github(self) -> GitHub:
        """The data's repository, for uploads: always with the token."""
        return GitHub(self.conf["data_repo"], self.conf["data_branch"], read_token(self.conf), self.http)

    def updater(self) -> Updater:
        return Updater(self.github(), self.app_root)

    @property
    def has_token(self) -> bool:
        return read_token(self.conf) is not None

    def queue_all(self) -> int:
        n = 0
        for t in sorted(self.data_root.glob("*/test.json")):
            self.data.mark_dirty(t.parent)
            n += 1
        return n


# ================================================================ command line
def _default_paths(config: Path) -> tuple:
    import yaml
    cfg = yaml.safe_load(config.read_text(encoding="utf-8"))
    return cfg, config.parent, Path(cfg["recording"]["output_dir"]).expanduser()


def _find_board_port(port: Optional[str]) -> str:
    if port and port != "auto":
        return port
    from .link import find_port
    found = find_port()
    if not found:
        raise HubError("no ESP32 found on USB — check the cable is a data cable and the board is powered")
    return found[0]


def main(argv=None) -> int:
    default_config = Path(__file__).resolve().parent.parent / "config.yaml"
    ap = argparse.ArgumentParser(prog="flowbench.hub", description="GitHub data sharing and updates")
    ap.add_argument("--config", type=Path, default=default_config)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="what's configured and what's waiting to upload")
    sub.add_parser("check", help="is there a newer app or firmware?")
    up = sub.add_parser("update", help="install the newest app files (not the firmware)")
    up.add_argument("--yes", action="store_true", help="don't ask")
    fl = sub.add_parser("flash", help="download the newest firmware and flash the board")
    fl.add_argument("--port", help="serial port (default: find the board)")
    fl.add_argument("--factory", action="store_true",
                    help="write the full image at 0x0 (bootloader too): for a blank or damaged board")
    fl.add_argument("--file", type=Path, help="flash this image instead of downloading one")
    sy = sub.add_parser("sync", help="upload saved tests now")
    sy.add_argument("--all", action="store_true", help="queue every saved test first")
    args = ap.parse_args(argv)

    cfg, app_root, data_root = _default_paths(args.config)
    hub = Hub(cfg, app_root, data_root)
    try:
        if args.cmd == "status":
            c = hub.conf
            print(f"Code         github.com/{c['repo']} ({c['branch']}): updates")
            print(f"Data         github.com/{c['data_repo']} ({c['data_branch']}): uploads")
            print(f"Bench id     {hub.bench}   -> {DATA_DIR}/{hub.bench}/")
            print(f"Token        {'found' if hub.has_token else 'none (needed to upload; set ' + TOKEN_ENV + ' or ' + c['token_file'] + ')'}")
            print(f"App          {__version__}")
            print(f"Waiting      {len(hub.data.pending())} test(s); last sync {hub.data.state.get('last_sync', 'never')}")
        elif args.cmd == "check":
            r = hub.updater().check()
            print(f"App       {r['app_local']} here, {r['app_remote']} on GitHub{'  <- newer' if r['app_newer'] else ''}")
            print(f"Firmware  {r['fw_remote']} on GitHub (the board's version shows in the app, or: python3 -m flowbench.probe)")
        elif args.cmd == "update":
            up = hub.updater()
            r = up.check()
            if not r["app_newer"] and not args.yes:
                print(f"Already current ({r['app_local']}). Use --yes to reinstall anyway.")
                return 0
            if not args.yes and input(f"Install app {r['app_remote']} over {r['app_local']}? [y/N] ").lower() != "y":
                return 1
            res = up.install_app(r["manifest"], log=print)
            print(f"Done: {res['changed']} files changed. Restart the flow bench app.")
        elif args.cmd == "flash":
            port = _find_board_port(args.port)
            if args.file:
                image, offset, ver = args.file, ("0x0" if args.factory else "0x10000"), "local file"
            else:
                up = hub.updater()
                image, offset, ver = up.fetch_firmware(up.manifest(), factory=args.factory)
            print(f"Firmware {ver} -> {port}. Close the flow bench app first: it holds the port.")
            flash(port, Path(image), offset, log=print)
        elif args.cmd == "sync":
            if args.all:
                print(f"Queued {hub.queue_all()} test(s)")
            r = hub.data.sync()
            print(f"Synced {r['tests']} test(s), {r['files']} file(s) uploaded"
                  + (f", commit {r['commit'][:7]}" if r["commit"] else ""))
            for s in r["skipped"]:
                print(f"  skipped: {s}")
    except HubError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
