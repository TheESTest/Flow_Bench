"""The GitHub hub against an in-memory GitHub: updates, firmware checks and data uploads."""

import base64
import hashlib
import json
from pathlib import Path
from urllib.parse import unquote

import pytest

from flowbench import hub as H

REPO = "TheESTest/Flow_Bench"
DATA_REPO = "TheESTest/Flow_Bench_Data"
TOKEN = "test-token-not-a-secret-123"


class FakeGitHub:
    """Just enough of GitHub in memory: raw files, the contents API, refs, commits, trees, blobs."""

    def __init__(self, files=None, private=False, repo=REPO):
        self.repo = repo
        self.blobs, self.trees, self.commits = {}, {}, {}
        self.private = private
        self.fail_patches = 0          # simulate another bench pushing first
        self.on_blob = None
        self.head = self._commit(self._tree({p: self._blob(d) for p, d in (files or {}).items()}), [], "initial")

    def _blob(self, data: bytes) -> str:
        sha = hashlib.sha1(b"blob" + data).hexdigest()
        self.blobs[sha] = data
        return sha

    def _tree(self, mapping: dict) -> str:
        sha = hashlib.sha1(json.dumps(mapping, sort_keys=True).encode()).hexdigest()
        self.trees[sha] = dict(mapping)
        return sha

    def _commit(self, tree, parents, message) -> str:
        sha = hashlib.sha1(f"{tree}{parents}{message}{len(self.commits)}".encode()).hexdigest()
        self.commits[sha] = {"tree": tree, "parents": parents, "message": message}
        return sha

    def files(self, ref: str = "main") -> dict:
        commit = self.head if ref == "main" else ref
        if commit not in self.commits:
            return {}
        return {p: self.blobs[s] for p, s in self.trees[self.commits[commit]["tree"]].items()}

    def push(self, changes: dict, message: str = "a later push") -> str:
        """Someone commits straight to the branch."""
        tree = dict(self.trees[self.commits[self.head]["tree"]])
        tree.update({p: self._blob(d) for p, d in changes.items()})
        self.head = self._commit(self._tree(tree), [self.head], message)
        return self.head

    def messages(self) -> list:
        out, sha = [], self.head
        while sha:
            c = self.commits[sha]
            out.append(c["message"])
            sha = c["parents"][0] if c["parents"] else None
        return out

    def __call__(self, method, url, headers, body):
        auth = headers.get("Authorization")
        api = f"https://api.github.com/repos/{self.repo}/"
        raw_any = f"https://raw.githubusercontent.com/{self.repo}/"
        if url.startswith(raw_any):
            ref, _, path = url[len(raw_any):].partition("/")
            f = None if self.private else self.files(ref).get(unquote(path))
            return (200, f) if f is not None else (404, b"404: Not Found")
        assert url.startswith(api), url
        if auth:
            assert auth == f"Bearer {TOKEN}"
        rest = url[len(api):]
        if method == "GET" and rest.startswith("contents/"):
            if self.private and not auth:
                return 404, b'{"message": "Not Found"}'
            path, _, query = rest[len("contents/"):].partition("?ref=")
            f = self.files(query or "main").get(unquote(path))
            return (200, f) if f is not None else (404, b'{"message": "Not Found"}')
        if not auth:
            return 401, b'{"message": "Requires authentication"}'
        payload = json.loads(body) if body else {}
        if method == "GET" and rest == "git/ref/heads/main":
            return 200, json.dumps({"object": {"sha": self.head}}).encode()
        if method == "GET" and rest.startswith("git/commits/"):
            return 200, json.dumps({"tree": {"sha": self.commits[rest.split("/")[-1]]["tree"]}}).encode()
        if method == "POST" and rest == "git/blobs":
            if self.on_blob:
                self.on_blob()
            return 201, json.dumps({"sha": self._blob(base64.b64decode(payload["content"]))}).encode()
        if method == "POST" and rest == "git/trees":
            tree = dict(self.trees[payload["base_tree"]])
            for e in payload["tree"]:
                if e["sha"] is None:
                    if e["path"] not in tree:
                        return 422, b'{"message": "path not in tree"}'
                    del tree[e["path"]]
                else:
                    tree[e["path"]] = e["sha"]
            return 201, json.dumps({"sha": self._tree(tree)}).encode()
        if method == "POST" and rest == "git/commits":
            return 201, json.dumps({"sha": self._commit(payload["tree"], payload["parents"], payload["message"])}).encode()
        if method == "PATCH" and rest == "git/refs/heads/main":
            if self.fail_patches:
                self.fail_patches -= 1
                self.head = self._commit(self.commits[self.head]["tree"], [self.head], "someone else")
                return 422, b'{"message": "Update is not a fast forward"}'
            if self.commits[payload["sha"]]["parents"] != [self.head]:
                return 422, b'{"message": "Update is not a fast forward"}'
            self.head = payload["sha"]
            return 200, b"{}"
        return 404, b'{"message": "unknown"}'


def sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def esp_image(chip: int = H.ESP32S3_CHIP_ID, size: int = 256) -> bytes:
    img = bytearray(size)
    img[0] = 0xE9
    img[12:14] = chip.to_bytes(2, "little")
    return bytes(img)


def release(files: dict, app_version="2.1.0", fw_version="2.1.0", fw=None, factory=None):
    """Repository contents for a release: app files under pi/, firmware, and the manifest."""
    fw = fw if fw is not None else esp_image()
    factory = factory if factory is not None else esp_image(size=512)
    repo = {f"pi/{p}": d for p, d in files.items()}
    repo["firmware/release/flowbench-fw.bin"] = fw
    repo["firmware/release/flowbench-fw-factory.bin"] = factory
    manifest = {
        "schema": 1, "published": "2026-11-16T12:00:00Z",
        "app": {"version": app_version, "root": "pi",
                "files": [{"path": p, "sha256": sha(d), "size": len(d)} for p, d in files.items()]},
        "firmware": {"version": fw_version, "board": "FB-PCB-1", "chip": "esp32s3",
                     "app": {"path": "firmware/release/flowbench-fw.bin", "offset": "0x10000",
                             "sha256": sha(fw), "size": len(fw)},
                     "factory": {"path": "firmware/release/flowbench-fw-factory.bin", "offset": "0x0",
                                 "sha256": sha(factory), "size": len(factory)}},
    }
    repo[H.MANIFEST_PATH] = json.dumps(manifest).encode()
    return repo, manifest


@pytest.fixture
def app_root(tmp_path):
    root = tmp_path / "pi"
    (root / "flowbench").mkdir(parents=True)
    (root / "flowbench" / "app.py").write_text("VERSION = 'old'\n")
    (root / "config.yaml").write_text("bench: mine\n")
    return root


NEW_FILES = {"flowbench/app.py": b"VERSION = 'new'\n", "flowbench/extra.py": b"X = 1\n",
             "run_flowbench.sh": b"#!/bin/sh\necho hi\n", "config.yaml": b"bench: theirs\n"}


# ================================================================ updates
def test_versions_compare_numerically():
    assert H.is_newer("2.10.0", "2.9.9") and not H.is_newer("2.0.0", "2.0.0")
    assert H.is_newer("1.0.0", None) and not H.is_newer(None, "1.0.0")


def test_check_reports_what_is_newer(app_root):
    # Far ahead of whatever this app is, so a version bump here never makes it "not newer".
    repo, _ = release(NEW_FILES, app_version="99.0.0", fw_version="99.0.0")
    gh = H.GitHub(REPO, token=None, http=FakeGitHub(repo))
    r = H.Updater(gh, app_root).check(board_fw="2.0.0")
    assert r["app_remote"] == "99.0.0" and r["app_newer"]
    assert r["fw_remote"] == "99.0.0" and r["fw_newer"]


def test_install_replaces_the_app_keeps_config_and_backs_up(app_root):
    repo, manifest = release(NEW_FILES)
    up = H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root)
    res = up.install_app(manifest)
    assert (app_root / "flowbench" / "app.py").read_text() == "VERSION = 'new'\n"
    assert (app_root / "flowbench" / "extra.py").exists()
    assert (app_root / "config.yaml").read_text() == "bench: mine\n"          # never touched
    backup = Path(res["backup"])
    assert (backup / "flowbench" / "app.py").read_text() == "VERSION = 'old'\n"
    assert res["changed"] == 3
    assert not list(app_root.glob("flowbench-update-*"))                    # staging cleaned up


def test_a_later_push_without_a_release_cannot_break_an_install(app_root):
    """Files come from the release's own commit, not from whatever the branch holds now."""
    repo, manifest = release(NEW_FILES)
    fake = FakeGitHub(repo)
    manifest["commit"] = fake.head                                        # what publish_release records
    fake.push({H.MANIFEST_PATH: json.dumps(manifest).encode()}, "Release")
    fake.push({"pi/flowbench/app.py": b"VERSION = 'work in progress'\n"})    # pushed, not released
    H.Updater(H.GitHub(REPO, http=fake), app_root).install_app(manifest)
    assert (app_root / "flowbench" / "app.py").read_text() == "VERSION = 'new'\n"
    H.Updater(H.GitHub(REPO, token=TOKEN, http=fake), app_root).install_app(manifest)   # API path too
    assert (app_root / "flowbench" / "app.py").read_text() == "VERSION = 'new'\n"


def test_a_damaged_download_changes_nothing(app_root):
    repo, manifest = release(NEW_FILES)
    repo["pi/flowbench/extra.py"] = b"X = 2\n"                              # not what the manifest says
    up = H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root)
    with pytest.raises(H.HubError, match="intact"):
        up.install_app(manifest)
    assert (app_root / "flowbench" / "app.py").read_text() == "VERSION = 'old'\n"
    assert not (app_root / "flowbench" / "extra.py").exists()


def test_code_that_does_not_compile_is_refused(app_root):
    bad = dict(NEW_FILES, **{"flowbench/app.py": b"def broken(:\n"})
    repo, manifest = release(bad)
    up = H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root)
    with pytest.raises(H.HubError, match="compile"):
        up.install_app(manifest)
    assert (app_root / "flowbench" / "app.py").read_text() == "VERSION = 'old'\n"


def test_paths_outside_the_app_are_refused(app_root):
    repo, manifest = release({"../evil.py": b"x = 1\n"})
    up = H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root)
    with pytest.raises(H.HubError, match="outside"):
        up.install_app(manifest)


def test_a_private_repo_needs_the_token_to_update(app_root, monkeypatch):
    repo, manifest = release(NEW_FILES)
    fake = FakeGitHub(repo, private=True)
    with pytest.raises(H.HubError, match="token"):
        H.Updater(H.GitHub(REPO, http=fake), app_root).manifest()
    assert H.Updater(H.GitHub(REPO, token=TOKEN, http=fake), app_root).manifest()["app"]["version"] == "2.1.0"


def test_firmware_is_checked_before_flashing(app_root):
    repo, manifest = release(NEW_FILES)
    up = H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root)
    path, offset, ver = up.fetch_firmware(manifest)
    assert offset == "0x10000" and ver == "2.1.0" and path.read_bytes() == esp_image()
    path, offset, _ = up.fetch_firmware(manifest, factory=True)
    assert offset == "0x0" and path.name.endswith("-factory.bin")

    repo, manifest = release(NEW_FILES, fw=esp_image(chip=0))                # an ESP32 image, wrong chip
    with pytest.raises(H.HubError, match="different chip"):
        H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root).fetch_firmware(manifest)
    repo, manifest = release(NEW_FILES)
    repo["firmware/release/flowbench-fw.bin"] = b"\xe9" + bytes(255)        # truncated / altered
    with pytest.raises(H.HubError, match="intact"):
        H.Updater(H.GitHub(REPO, http=FakeGitHub(repo)), app_root).fetch_firmware(manifest)
    with pytest.raises(H.HubError, match="isn't an ESP32 image"):
        H.check_image(b"PK\x03\x04" + bytes(60))


# ================================================================ data
def make_test(root: Path, name: str, created: str, runs: dict) -> Path:
    folder = root / name
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "test.json").write_bytes(json.dumps({"created": created, "runs": []}).encode())
    for fn, text in runs.items():
        (folder / fn).write_bytes(text.encode())       # bytes: the same on Windows and the Pi
    return folder


@pytest.fixture
def bench(tmp_path, monkeypatch):
    monkeypatch.setenv(H.TOKEN_ENV, TOKEN)
    fake = FakeGitHub({"README.md": b"hi"}, private=True, repo=DATA_REPO)       # the data's repository
    data = tmp_path / "runs"
    hub = H.Hub({"hub": {"repo": REPO, "data_repo": DATA_REPO, "bench_id": "bench-a"}},
                tmp_path / "pi", data, http=fake)
    (tmp_path / "pi").mkdir()
    return hub, fake, data


def test_a_saved_test_uploads_in_one_commit(bench):
    hub, fake, data = bench
    t = make_test(data, "2026-11-16_1000 Acme - Head", "2026-11-16T10:00:00", {"run01 Stock.csv": "a,b\n1,2\n"})
    hub.data.mark_dirty(t)
    r = hub.data.sync()
    assert r["tests"] == 1 and r["files"] == 2 and r["commit"] == fake.head
    remote = "data/bench-a/2026-11-16_1000 Acme - Head"
    assert fake.files()[f"{remote}/run01 Stock.csv"] == b"a,b\n1,2\n"
    assert fake.messages()[0] == "Data from bench-a: 1 test"
    assert hub.data.pending() == []
    head = fake.head
    hub.data.mark_dirty(t)                       # saved again, nothing changed: no commit
    assert hub.data.sync()["commit"] is None and fake.head == head


def test_runs_deleted_and_folders_renamed_are_tidied(bench):
    hub, fake, data = bench
    t = make_test(data, "2026-11-16_1000 Untitled test", "2026-11-16T10:00:00",
                  {"run01 Stock.csv": "1\n", "run02 Port.csv": "2\n"})
    hub.data.mark_dirty(t)
    hub.data.sync()
    (t / "run02 Port.csv").unlink()
    (t / "run03 Final.csv").write_bytes(b"3\n")
    hub.data.mark_dirty(t)
    hub.data.sync()
    old = "data/bench-a/2026-11-16_1000 Untitled test"
    assert f"{old}/run02 Port.csv" not in fake.files() and f"{old}/run03 Final.csv" in fake.files()
    renamed = t.rename(data / "2026-11-16_1000 Acme - Head")    # the customer's name was added
    hub.data.mark_dirty(renamed)
    hub.data.sync()
    assert not any(p.startswith(old + "/") for p in fake.files())
    assert "data/bench-a/2026-11-16_1000 Acme - Head/run03 Final.csv" in fake.files()


def test_no_token_or_no_network_keeps_the_test_queued(bench, monkeypatch):
    hub, fake, data = bench
    t = make_test(data, "t1", "2026-11-16T10:00:00", {"run01 a.csv": "1\n"})
    hub.data.mark_dirty(t)
    monkeypatch.delenv(H.TOKEN_ENV)
    with pytest.raises(H.HubError, match="token"):
        hub.data.sync()
    assert hub.data.pending() == [str(t.resolve())]

    monkeypatch.setenv(H.TOKEN_ENV, TOKEN)

    def offline(*_a):
        raise OSError(f"Name or service not known (token {TOKEN})")
    hub.http = offline
    with pytest.raises(H.HubError) as e:
        hub.data.sync()
    assert TOKEN not in str(e.value) and "<token>" in str(e.value)          # never shown
    assert hub.data.pending() == [str(t.resolve())]


def test_another_bench_pushing_first_is_retried(bench, monkeypatch):
    hub, fake, data = bench
    monkeypatch.setattr(H.time, "sleep", lambda s: None)
    fake.fail_patches = 1
    t = make_test(data, "t1", "2026-11-16T10:00:00", {"run01 a.csv": "1\n"})
    hub.data.mark_dirty(t)
    hub.data.sync()
    assert fake.messages()[:2] == ["Data from bench-a: 1 test", "someone else"]
    assert "data/bench-a/t1/run01 a.csv" in fake.files()


def test_a_test_saved_during_its_upload_stays_queued(bench):
    hub, fake, data = bench
    t = make_test(data, "t1", "2026-11-16T10:00:00", {"run01 a.csv": "1\n"})
    hub.data.mark_dirty(t)
    fake.on_blob = lambda: (hub.data.mark_dirty(t), setattr(fake, "on_blob", None))
    hub.data.sync()
    assert hub.data.pending() == [str(t.resolve())]


def test_queue_survives_a_restart_and_queue_all_finds_old_tests(bench, tmp_path):
    hub, fake, data = bench
    a = make_test(data, "t1", "2026-11-16T10:00:00", {})
    make_test(data, "t2", "2026-11-16T11:00:00", {})
    hub.data.mark_dirty(a)
    again = H.Hub({"hub": {"repo": REPO, "bench_id": "bench-a"}}, tmp_path / "pi", data, http=fake)
    assert again.data.pending() == [str(a.resolve())]
    assert again.queue_all() == 2 and len(again.data.pending()) == 2


def test_bench_ids_are_safe_folder_names():
    assert H.bench_id({"bench_id": "Pro Xe / bench #2"}) == "Pro-Xe-bench-2"
    auto = H.bench_id({"bench_id": None})
    assert auto and "/" not in auto and H.bench_id({"bench_id": None}) == auto      # stable


# ================================================================ public code, private data
class TwoRepos:
    """The code's repository and the data's, each its own fake. Records which calls carried the token."""

    def __init__(self, *fakes):
        self.fakes = {f.repo: f for f in fakes}
        self.calls = []                                   # (repo, had the token)

    def __call__(self, method, url, headers, body):
        for repo, fake in self.fakes.items():
            if f"/{repo}/" in url:
                self.calls.append((repo, "Authorization" in headers))
                return fake(method, url, headers, body)
        raise AssertionError(f"a repository nobody set up: {url}")


def two_repos(code_files):
    code = FakeGitHub(code_files)                                          # public
    data = FakeGitHub({"README.md": b"data"}, private=True, repo=DATA_REPO)
    return code, data, TwoRepos(code, data)


def test_updates_come_from_the_public_code_without_the_token_and_tests_go_to_the_private_data(
        tmp_path, monkeypatch):
    monkeypatch.setenv(H.TOKEN_ENV, TOKEN)
    repo, _ = release(NEW_FILES)
    code, data, gh = two_repos(repo)
    root, runs = tmp_path / "pi", tmp_path / "runs"
    root.mkdir()
    hub = H.Hub({"hub": {"repo": REPO, "bench_id": "bench-a"}}, root, runs, http=gh)    # data_repo: the default
    assert hub.split and hub.conf["data_repo"] == DATA_REPO
    assert hub.updater().manifest()["app"]["version"] == "2.1.0"
    t = make_test(runs, "t1", "2026-12-08T10:00:00", {"run01 Stock.csv": "1\n"})
    hub.data.mark_dirty(t)
    hub.data.sync()
    assert "data/bench-a/t1/run01 Stock.csv" in data.files()
    assert not any(p.startswith("data/") for p in code.files())
    assert (REPO, True) not in gh.calls                   # the token never went to the code's repository
    assert (DATA_REPO, True) in gh.calls


def test_one_private_repository_for_both_uses_the_token_for_updates_too(tmp_path, monkeypatch):
    monkeypatch.setenv(H.TOKEN_ENV, TOKEN)
    repo, _ = release(NEW_FILES)
    fake = FakeGitHub(repo, private=True)
    hub = H.Hub({"hub": {"repo": REPO, "data_repo": REPO, "bench_id": "bench-a"}}, tmp_path, tmp_path / "runs",
                http=fake)
    assert not hub.split
    assert hub.updater().manifest()["app"]["version"] == "2.1.0"


def test_moving_to_the_data_repository_sends_each_test_whole(tmp_path, monkeypatch):
    """A bench that uploaded into the code's repository (app 2.2) starts the data repository's record
    afresh: a test saved again goes up whole there, not just the run that changed."""
    monkeypatch.setenv(H.TOKEN_ENV, TOKEN)
    code, data, gh = two_repos({"README.md": b"code"})
    root, runs = tmp_path / "pi", tmp_path / "runs"
    root.mkdir()
    t = make_test(runs, "t1", "2026-11-16T10:00:00", {"run01 Stock.csv": "1\n", "run02 Port.csv": "2\n"})
    old = H.Hub({"hub": {"repo": REPO, "data_repo": REPO, "bench_id": "bench-a"}}, root, runs, http=gh)
    old.data.mark_dirty(t)
    old.data.sync()
    assert "data/bench-a/t1/run02 Port.csv" in code.files()
    state = json.loads((root / "hub_state.json").read_text())
    del state["repo"]                                     # as app 2.2 wrote it: no repository named
    (root / "hub_state.json").write_text(json.dumps(state))

    (t / "run03 Final.csv").write_bytes(b"3\n")
    new = H.Hub({"hub": {"repo": REPO, "bench_id": "bench-a"}}, root, runs, http=gh)
    new.data.mark_dirty(t)
    new.data.sync()
    sent = {p.rsplit("/", 1)[-1] for p in data.files() if p.startswith("data/bench-a/t1/")}
    assert sent == {"test.json", "run01 Stock.csv", "run02 Port.csv", "run03 Final.csv"}
