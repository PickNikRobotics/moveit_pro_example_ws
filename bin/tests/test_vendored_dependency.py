"""Tests for the vendored dependency drift report."""

import importlib.util
import io
import json
import os
import re
import subprocess
import textwrap
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request

from pytest import CaptureFixture, MonkeyPatch, mark

MODULE_PATH = Path(__file__).resolve().parents[1] / "vendored_dependency.py"
MODULE_SPEC = importlib.util.spec_from_file_location("vendored_dependency", MODULE_PATH)
assert MODULE_SPEC is not None
assert MODULE_SPEC.loader is not None
tool = importlib.util.module_from_spec(MODULE_SPEC)
MODULE_SPEC.loader.exec_module(tool)

REPOSITORY = "https://github.com/example/repository.git"
COMMIT = "0123456789abcdef0123456789abcdef01234567"


class FakeResponse(io.BytesIO):
    def __enter__(self) -> "FakeResponse":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


def mock_compare(monkeypatch: MonkeyPatch, payload: object) -> list[Request]:
    """Replace urlopen with a canned compare response and record the requests."""
    requests: list[Request] = []

    def fake_urlopen(request: Request, **_: object) -> FakeResponse:
        requests.append(request)
        return FakeResponse(json.dumps(payload).encode())

    monkeypatch.setattr(tool, "urlopen", fake_urlopen)
    return requests


def test_fetch_drift_compares_pin_against_branch(monkeypatch: MonkeyPatch) -> None:
    """Ask GitHub for the commits on the branch that the pinned commit lacks."""
    monkeypatch.setenv("GITHUB_TOKEN", "token")
    requests = mock_compare(monkeypatch, {"ahead_by": 4, "behind_by": 0})
    assert tool.fetch_drift(REPOSITORY, COMMIT, "main") == (4, None)
    assert requests[0].full_url == (
        f"https://api.github.com/repos/example/repository/compare/{COMMIT}...main"
    )
    assert requests[0].get_header("Authorization") == "Bearer token"


def test_fetch_drift_encodes_branch_names(monkeypatch: MonkeyPatch) -> None:
    """A slash in a branch name must not read as a path separator."""
    requests = mock_compare(monkeypatch, {"ahead_by": 0, "behind_by": 0})
    assert tool.fetch_drift(REPOSITORY, COMMIT, "release/1.0") == (0, None)
    assert requests[0].full_url.endswith(f"/compare/{COMMIT}...release%2F1.0")


def test_fetch_drift_reports_pin_off_branch(monkeypatch: MonkeyPatch) -> None:
    """A pin with commits the branch lacks is not on that branch."""
    mock_compare(monkeypatch, {"ahead_by": 4, "behind_by": 2})
    behind, error = tool.fetch_drift(REPOSITORY, COMMIT, "main")
    assert behind is None
    assert error == f"pinned commit {COMMIT} is not on upstream branch main"


def test_fetch_drift_reports_http_failure(monkeypatch: MonkeyPatch) -> None:
    """Surface the HTTP status so a missing branch or bad token is recognizable."""

    def fail(request: Request, **_: object) -> FakeResponse:
        raise HTTPError(request.full_url, 404, "Not Found", {}, None)  # type: ignore[arg-type]

    monkeypatch.setattr(tool, "urlopen", fail)
    behind, error = tool.fetch_drift(REPOSITORY, COMMIT, "main")
    assert behind is None
    assert error is not None
    assert "main" in error
    assert "404" in error


def test_fetch_drift_rejects_oversized_response(monkeypatch: MonkeyPatch) -> None:
    """Stop reading past the response cap instead of parsing an unbounded body."""
    monkeypatch.setattr(tool, "COMPARE_MAX_RESPONSE_BYTES", 4)
    mock_compare(monkeypatch, {"ahead_by": 4, "behind_by": 0})
    assert tool.fetch_drift(REPOSITORY, COMMIT, "main") == (
        None,
        "upstream compare response exceeds the size limit",
    )


@mark.parametrize(
    "payload",
    [
        {"ahead_by": "many"},
        {"ahead_by": True, "behind_by": False},
        {"ahead_by": 4},
        ["not", "a", "dict"],
    ],
)
def test_fetch_drift_rejects_malformed_payload(
    monkeypatch: MonkeyPatch, payload: object
) -> None:
    mock_compare(monkeypatch, payload)
    assert tool.fetch_drift(REPOSITORY, COMMIT, "main") == (
        None,
        "upstream compare response is malformed",
    )


def mock_manifests(
    monkeypatch: MonkeyPatch, tmp_path: Path, drift: dict[str, int | str]
) -> None:
    """Create one manifest per source and answer drift lookups from a table."""
    manifests: list[Path] = []
    for source in drift:
        root = tmp_path / "src" / "external_dependencies" / source
        root.mkdir(parents=True)
        (root / "UPSTREAM.yaml").write_text(
            "upstream:\n"
            f"  repository: {REPOSITORY}\n"
            f"  commit: {COMMIT}\n"
            f"  branch: {source}-branch\n"
            "vendored_paths:\n  - description\n",
            encoding="utf-8",
        )
        manifests.append(root / "UPSTREAM.yaml")
    monkeypatch.setattr(tool.validator, "REPOSITORY_ROOT", tmp_path)
    monkeypatch.setattr(
        tool.validator, "discover_vendoring_manifests", lambda: (manifests, [])
    )
    monkeypatch.setattr(tool.validator, "validate_vendor_manifest", lambda _: [])

    def fake_fetch(*arguments: str) -> tuple[int | None, str | None]:
        result = drift[arguments[2].removesuffix("-branch")]
        return (result, None) if isinstance(result, int) else (None, result)

    monkeypatch.setattr(tool, "fetch_drift", fake_fetch)


def test_status_lists_most_drifted_first(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    mock_manifests(monkeypatch, tmp_path, {"alpha": 2, "beta": 89, "gamma": 0})
    assert tool.main(["status"]) == 0
    assert capsys.readouterr().out == (
        "Vendored source  Pinned commit  Upstream branch  Commits behind\n"
        "beta             012345678      beta-branch                  89\n"
        "alpha            012345678      alpha-branch                  2\n"
        "gamma            012345678      gamma-branch                  0\n"
    )


def test_status_markdown_is_a_step_summary(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    mock_manifests(monkeypatch, tmp_path, {"alpha": 2})
    assert tool.main(["status", "--markdown"]) == 0
    assert capsys.readouterr().out == (
        "## Vendored dependency drift\n\n"
        "| Vendored source | Pinned commit | Upstream branch | Commits behind |\n"
        "|---|---|---|---:|\n"
        "| alpha | 012345678 | alpha-branch | 2 |\n"
    )


def test_status_markdown_escapes_table_syntax(
    monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """A pipe or backslash in a cell must not add columns to the summary table."""
    monkeypatch.setattr(
        tool,
        "collect_drift",
        lambda: [tool.Drift("src/external_dependencies/a|b", COMMIT, "rel\\x|y", 2)],
    )
    assert tool.main(["status", "--markdown"]) == 0
    assert capsys.readouterr().out.splitlines()[-1] == (
        "| a\\|b | 012345678 | rel\\\\x\\|y | 2 |"
    )


def test_status_writes_github_output_when_requested(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """A workflow keys on these outputs rather than parsing the rendered table."""
    output = tmp_path / "github_output"
    monkeypatch.setenv("GITHUB_OUTPUT", str(output))
    mock_manifests(monkeypatch, tmp_path, {"alpha": 0, "beta": 3, "gamma": "boom"})
    assert tool.main(["status"]) == 1
    capsys.readouterr()
    assert output.read_text() == (
        "drifted=true\n"
        'drifted_sources=[{"name": "beta", "path": "src/external_dependencies/beta"}]\n'
        "resolved=2\nunresolved=1\n"
    )
    output.unlink()
    mock_manifests(monkeypatch, tmp_path / "second", {"alpha": 0})
    assert tool.main(["status"]) == 0
    assert output.read_text() == (
        "drifted=false\ndrifted_sources=[]\nresolved=1\nunresolved=0\n"
    )


def test_status_lists_untracked_sources_without_refreshing_them(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """A deliberate pin stays visible in the table but never reaches the refresh job."""
    output = tmp_path / "github_output"
    monkeypatch.setenv("GITHUB_OUTPUT", str(output))
    mock_manifests(monkeypatch, tmp_path, {"tracked": 2, "pinned": 8})
    pinned = tmp_path / "src" / "external_dependencies" / "pinned" / "UPSTREAM.yaml"
    pinned.write_text(pinned.read_text() + "drift_tracking: false\n")
    assert tool.main(["status"]) == 0
    assert capsys.readouterr().out == (
        "Vendored source  Pinned commit  Upstream branch   Commits behind\n"
        "tracked          012345678      tracked-branch                 2\n"
        "pinned           012345678      pinned-branch    8 (not tracked)\n"
    )
    assert output.read_text() == (
        "drifted=true\n"
        'drifted_sources=[{"name": "tracked", "path": "src/external_dependencies/tracked"}]\n'
        "resolved=2\nunresolved=0\n"
    )


def test_status_reports_discovery_and_manifest_errors(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """Broken manifests take the error column instead of hiding behind the table."""
    mock_manifests(monkeypatch, tmp_path, {"alpha": 1})
    manifest = tmp_path / "src" / "external_dependencies" / "alpha" / "UPSTREAM.yaml"
    scalar = tmp_path / "src" / "external_dependencies" / "scalar" / "UPSTREAM.yaml"
    scalar.parent.mkdir()
    scalar.write_text("vendored_paths:\n  - description\n")
    real_parse = tool.validator.parse_vendor_manifest
    monkeypatch.setattr(
        tool.validator,
        "parse_vendor_manifest",
        lambda path: {"upstream": "nope"} if path == scalar else real_parse(path),
    )
    discovery_error = (
        "vendored source has no UPSTREAM.yaml: src/external_dependencies/empty"
    )
    monkeypatch.setattr(
        tool.validator,
        "discover_vendoring_manifests",
        lambda: ([manifest, scalar], [discovery_error]),
    )
    monkeypatch.setattr(
        tool.validator,
        "validate_vendor_manifest",
        lambda path: ["bad manifest"] if path == manifest else [],
    )
    assert tool.main(["status"]) == 1
    captured = capsys.readouterr()
    assert captured.err == (
        f"ERROR: src/external_dependencies {discovery_error}\n"
        "ERROR: src/external_dependencies/alpha bad manifest\n"
        "ERROR: src/external_dependencies/scalar has invalid upstream metadata\n"
    )
    assert captured.out.count("?") == 3


def test_status_with_no_vendored_sources(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """An empty inventory still reports its verdict to a workflow."""
    output = tmp_path / "github_output"
    monkeypatch.setenv("GITHUB_OUTPUT", str(output))
    monkeypatch.setattr(
        tool.validator, "discover_vendoring_manifests", lambda: ([], [])
    )
    assert tool.main(["status"]) == 0
    assert capsys.readouterr().out == "No vendored dependencies found.\n"
    assert output.read_text() == (
        "drifted=false\ndrifted_sources=[]\nresolved=0\nunresolved=0\n"
    )


def test_status_fails_when_a_lookup_fails(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """A failed lookup still prints the table but exits non-zero, last in the table."""
    mock_manifests(monkeypatch, tmp_path, {"alpha": 2, "beta": "boom"})
    assert tool.main(["status"]) == 1
    captured = capsys.readouterr()
    assert captured.out.splitlines()[-1].startswith("beta")
    assert captured.out.splitlines()[-1].endswith("?")
    assert captured.err == "ERROR: src/external_dependencies/beta boom\n"


# --- update -----------------------------------------------------------------

GIT_IDENTITY = {
    "GIT_AUTHOR_NAME": "test",
    "GIT_AUTHOR_EMAIL": "test@example.com",
    "GIT_COMMITTER_NAME": "test",
    "GIT_COMMITTER_EMAIL": "test@example.com",
}


def git(repository: Path, *arguments: str) -> str:
    import os
    import subprocess

    return subprocess.run(
        ["git", "-c", "commit.gpgsign=false", "-C", str(repository), *arguments],
        check=True,
        capture_output=True,
        text=True,
        env={**os.environ, **GIT_IDENTITY},
    ).stdout.strip()


def make_upstream(
    tmp_path: Path, *, second_first_line: str = "a", drop_docs: bool = False
) -> tuple[Path, str, str]:
    """Build an upstream repo with two commits; return (path, old sha, new sha)."""
    upstream = tmp_path / "upstream"
    upstream.mkdir()
    git(upstream, "init", "--quiet", "--initial-branch=main")
    git(upstream, "config", "uploadpack.allowFilter", "true")
    (upstream / "description").mkdir()
    (upstream / "description" / "model.txt").write_text("a\nb\nc\n")
    (upstream / "description" / "extra.txt").write_text("extra\n")
    (upstream / "description" / "two words.txt").write_text("spaced\n")
    (upstream / "LICENSE").write_text("MIT\n")
    (upstream / "unrelated.txt").write_text("not vendored\n")
    (upstream / "docs").mkdir()
    (upstream / "docs" / "guide.txt").write_text("guide\n")
    git(upstream, "add", "--all")
    git(upstream, "commit", "--quiet", "--message", "first")
    old = git(upstream, "rev-parse", "HEAD")
    if drop_docs:
        git(upstream, "rm", "--quiet", "-r", "docs")
    (upstream / "description" / "model.txt").write_text(
        f"{second_first_line}\nb\nc\nd\n"
    )
    (upstream / "description" / "extra.txt").write_text("extra changed\n")
    (upstream / "description" / "two words.txt").write_text("spaced changed\n")
    git(upstream, "add", "--all")
    git(upstream, "commit", "--quiet", "--message", "second")
    new = git(upstream, "rev-parse", "HEAD")
    return upstream, old, new


def make_workspace(
    tmp_path: Path,
    monkeypatch: MonkeyPatch,
    upstream: Path,
    old: str,
    *,
    pristine: bool = False,
    vendor_docs: bool = False,
    commit_suffix: str = "",
) -> Path:
    """Vendor the first upstream commit, by default with one edit and one prune."""
    root = tmp_path / "ws" / "src" / "external_dependencies" / "source"
    (root / "description").mkdir(parents=True)
    (root / "LICENSE").write_text("MIT\n")
    if pristine:
        (root / "description" / "model.txt").write_text("a\nb\nc\n")
        (root / "description" / "extra.txt").write_text("extra\n")
        (root / "description" / "two words.txt").write_text("spaced\n")
        modified = ""
    else:
        (root / "description" / "model.txt").write_text("A\nb\nc\n")
        modified = "modified_paths:\n  - description/model.txt\n"
    vendored = "vendored_paths:\n  - LICENSE\n  - description\n"
    if vendor_docs:
        (root / "docs").mkdir()
        (root / "docs" / "guide.txt").write_text("guide\n")
        vendored += "  - docs\n"
    manifest = root / "UPSTREAM.yaml"
    manifest.write_text(
        "upstream:\n"
        f"  repository: {upstream}\n"
        f"  commit: {old}{commit_suffix}\n"
        "  branch: main\n" + vendored + modified,
        encoding="utf-8",
    )
    workspace = tmp_path / "ws"
    git(workspace, "init", "--quiet", "--initial-branch=main")
    (workspace / ".gitignore").write_text("*.log\n")
    git(workspace, "add", "--all")
    git(workspace, "commit", "--quiet", "--message", "vendor")
    monkeypatch.setattr(tool.validator, "REPOSITORY_ROOT", workspace)
    monkeypatch.setattr(
        tool.validator, "discover_vendoring_manifests", lambda: ([manifest], [])
    )
    monkeypatch.setattr(tool.validator, "validate_vendor_manifest", lambda _: [])
    return root


def test_update_reapplies_local_edits_and_bumps_pin(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, new = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "source"]) == 0
    assert (root / "description" / "model.txt").read_text() == "A\nb\nc\nd\n"
    assert not (root / "description" / "extra.txt").exists()
    # Pruned upstream-modified file with a space in its name: the modify/delete
    # resolution must see the whole path, not two fragments.
    assert not (root / "description" / "two words.txt").exists()
    assert not (root / "unrelated.txt").exists()
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()
    out = capsys.readouterr().out
    assert (
        f"Refreshed src/external_dependencies/source from {old[:9]} to {new[:9]} on main."
        in out
    )
    assert "Re-applied local modifications to 3 files." in out
    assert "ledger and policy checks pass" in out


def test_update_to_explicit_commit_and_noop_when_current(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, new = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "source", "--to", old]) == 0
    assert (
        capsys.readouterr().out
        == f"src/external_dependencies/source already pins {old} on main.\n"
    )
    assert (root / "description" / "model.txt").read_text() == "A\nb\nc\n"
    assert tool.main(["update", "source", "--to", new]) == 0
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()


def test_update_leaves_conflict_markers_and_needs_resolution(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, new = make_upstream(tmp_path, second_first_line="z")
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "source"]) == 2
    model = (root / "description" / "model.txt").read_text()
    assert "<<<<<<<" in model
    assert "A\n" in model
    assert "z\n" in model
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()
    out = capsys.readouterr().out
    assert "Conflicts while re-applying local modifications:" in out
    assert "  src/external_dependencies/source/description/model.txt" in out
    assert (
        "to discard: git restore --source=HEAD --staged --worktree -- "
        "src/external_dependencies/source && git clean -fd -- "
        "src/external_dependencies/source" in out
    )


def test_update_reports_stale_ledger(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """Upstream adopting a local edit makes modified_paths overstate the changes."""
    upstream, old, new = make_upstream(tmp_path, second_first_line="A")
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "source"]) == 2
    out = capsys.readouterr().out
    assert "UPSTREAM.yaml needs updating" in out
    assert "lists an unchanged upstream path as modified: description/model.txt" in out
    assert "discard with: git restore" in out


def test_update_reports_manifest_policy_errors(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """A clean merge can still leave the manifest violating policy, e.g. a license change."""
    upstream, old, new = make_upstream(tmp_path)
    (upstream / "LICENSE").write_text("Apache License\n")
    git(upstream, "commit", "--quiet", "--all", "--message", "relicense")
    new = git(upstream, "rev-parse", "HEAD")
    root = make_workspace(tmp_path, monkeypatch, upstream, old)

    def policy(manifest_path: Path) -> list[str]:
        if "Apache License" in (manifest_path.parent / "LICENSE").read_text():
            return ["UPSTREAM.yaml retains Apache material but lists no apache_paths"]
        return []

    monkeypatch.setattr(tool.validator, "validate_vendor_manifest", policy)
    assert tool.main(["update", "source"]) == 2
    out = capsys.readouterr().out
    assert "UPSTREAM.yaml needs updating" in out
    assert "lists no apache_paths" in out
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()


@mark.parametrize(
    "dirty",
    ["unstaged", "staged", "untracked", "ignored"],
)
def test_update_refuses_a_dirty_dependency(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str], dirty: str
) -> None:
    """The documented discard command cannot restore work that was never committed."""
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    if dirty == "ignored":
        (root / "description" / "scratch.log").write_text("ignored\n")
    elif dirty == "untracked":
        (root / "description" / "scratch.txt").write_text("untracked\n")
    else:
        (root / "description" / "model.txt").write_text("edited\n")
        if dirty == "staged":
            git(tmp_path / "ws", "add", "--all")
    assert tool.main(["update", "source"]) == 1
    err = capsys.readouterr().err
    assert "src/external_dependencies/source has uncommitted" in err
    assert "src/external_dependencies/source/description/" in err
    assert "git clean -fd -- src/external_dependencies/source` would destroy" in err
    # Nothing was fetched or rewritten.
    assert f"  commit: {old}\n" in (root / "UPSTREAM.yaml").read_text()


def test_update_rechecks_the_dependency_after_fetching(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """An edit made while the fetch ran must not be overwritten by the copy-back."""
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    fetch_upstream = tool.fetch_upstream

    def fetch_then_edit(checkout: Path, source: tool.Source) -> str:
        ref = fetch_upstream(checkout, source)
        (root / "description" / "model.txt").write_text("edited during fetch\n")
        return ref

    monkeypatch.setattr(tool, "fetch_upstream", fetch_then_edit)
    assert tool.main(["update", "source"]) == 1
    assert "has uncommitted" in capsys.readouterr().err
    assert (root / "description" / "model.txt").read_text() == "edited during fetch\n"
    assert f"  commit: {old}\n" in (root / "UPSTREAM.yaml").read_text()


def test_update_ignores_caller_git_location_variables(
    tmp_path: Path, monkeypatch: MonkeyPatch
) -> None:
    """GIT_DIR and friends from a hook or wrapper must not redirect the temporary checkout."""
    upstream, old, new = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    workspace = tmp_path / "ws"
    head_before = git(workspace, "rev-parse", "HEAD")
    monkeypatch.setenv("GIT_DIR", str(workspace / ".git"))
    monkeypatch.setenv("GIT_WORK_TREE", str(workspace))
    monkeypatch.setenv("GIT_INDEX_FILE", str(workspace / ".git" / "index"))
    assert tool.main(["update", "source"]) == 0
    assert (root / "UPSTREAM.yaml").exists()
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()
    monkeypatch.delenv("GIT_DIR")
    monkeypatch.delenv("GIT_WORK_TREE")
    monkeypatch.delenv("GIT_INDEX_FILE")
    assert git(workspace, "rev-parse", "HEAD") == head_before
    assert git(workspace, "remote") == ""
    assert "unrelated.txt" not in git(workspace, "status", "--porcelain")


def test_update_unknown_source_lists_known_ones(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "nope"]) == 1
    assert (
        capsys.readouterr().err
        == "ERROR: no vendored source named nope; known sources: source\n"
    )


def test_update_refuses_lfs_pointers(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    (root / "description" / "mesh.stl").write_bytes(
        b"version https://git-lfs.github.com/spec/v1\noid sha256:"
        + b"0" * 64
        + b"\nsize 12\n"
    )
    assert tool.main(["update", "source"]) == 1
    assert "git lfs pull" in capsys.readouterr().err


def test_update_pristine_copy_just_moves_the_pin(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, new = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old, pristine=True)
    assert tool.main(["update", "source"]) == 0
    assert (root / "description" / "model.txt").read_text() == "a\nb\nc\nd\n"
    assert (root / "description" / "extra.txt").read_text() == "extra changed\n"
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()
    out = capsys.readouterr().out
    assert "Re-applied" not in out
    assert "ledger and policy checks pass" in out


def test_update_warns_when_upstream_dropped_a_vendored_path(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, new = make_upstream(tmp_path, drop_docs=True)
    root = make_workspace(tmp_path, monkeypatch, upstream, old, vendor_docs=True)
    assert tool.main(["update", "source"]) == 2
    out = capsys.readouterr().out
    assert (
        f"WARNING: upstream {new[:9]} no longer has docs; remove it from vendored_paths or restore it."
        in out
    )
    assert (root / "docs" / "guide.txt").exists()
    assert "omits a modified upstream path: docs/guide.txt" in out


def test_update_rejects_unresolvable_target(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "source", "--to", "deadbeef"]) == 1
    assert (
        capsys.readouterr().err
        == "ERROR: could not resolve deadbeef on upstream branch main\n"
    )
    assert f"  commit: {old}\n" in (root / "UPSTREAM.yaml").read_text()


def test_update_requires_an_exact_commit_line(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """A commit line the parser tolerates but the rewrite cannot match must fail up front."""
    upstream, old, _ = make_upstream(tmp_path)
    make_workspace(tmp_path, monkeypatch, upstream, old, commit_suffix=" ")
    assert tool.main(["update", "source"]) == 1
    assert "must contain exactly one" in capsys.readouterr().err


def test_update_reports_git_failures_and_timeouts(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    import subprocess

    upstream, old, _ = make_upstream(tmp_path)
    make_workspace(tmp_path, monkeypatch, upstream, old)
    command = [
        "git",
        "-c",
        "commit.gpgsign=false",
        "-C",
        "/tmp/x",
        "sparse-checkout",
        "set",
        "--",
        "/a",
    ]

    def fail(*_: object) -> int:
        raise subprocess.CalledProcessError(
            128, command, stderr="warning: x\nfatal: boom\n"
        )

    monkeypatch.setattr(tool, "refresh", fail)
    assert tool.main(["update", "source"]) == 1
    assert (
        capsys.readouterr().err
        == "ERROR: git sparse-checkout set failed: fatal: boom\n"
    )

    def hang(*_: object) -> int:
        raise subprocess.TimeoutExpired(command, 300)

    monkeypatch.setattr(tool, "refresh", hang)
    assert tool.main(["update", "source"]) == 1
    assert (
        capsys.readouterr().err
        == "ERROR: git sparse-checkout set timed out after 300 seconds\n"
    )


def test_update_rejects_option_like_target(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    make_workspace(tmp_path, monkeypatch, upstream, old)
    assert tool.main(["update", "source", "--to=--foo"]) == 1
    assert (
        capsys.readouterr().err
        == "ERROR: could not resolve --foo on upstream branch main\n"
    )


def test_update_refuses_to_leave_lfs_pointers_behind(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    """An unsmudged checkout must not pass as a refresh; the validator cannot tell."""
    upstream, old, new = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    calls: list[int] = []

    def pointers_after_copy(_: Path) -> list[Path]:
        calls.append(1)
        return [] if len(calls) == 1 else [Path("description/mesh.stl")]

    monkeypatch.setattr(tool, "lfs_pointers", pointers_after_copy)
    assert tool.main(["update", "source"]) == 1
    err = capsys.readouterr().err
    assert "unsmudged Git LFS pointers (description/mesh.stl)" in err
    assert "git restore --source=HEAD" in err
    assert f"  commit: {new}\n" in (root / "UPSTREAM.yaml").read_text()


def test_update_reports_copy_failures_with_recovery(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    replace_tree = tool.replace_tree

    def fail_on_description(source: Path, destination: Path) -> None:
        if destination == root / "description":
            (destination / "model.txt").write_text("partial copy\n")
            raise OSError("No space left on device")
        replace_tree(source, destination)

    monkeypatch.setattr(tool, "replace_tree", fail_on_description)
    assert tool.main(["update", "source"]) == 1
    assert (root / "description" / "model.txt").read_text() == "partial copy\n"
    assert capsys.readouterr().err == (
        "ERROR: No space left on device. src/external_dependencies/source may be "
        "partially rewritten; to discard: git restore --source=HEAD --staged "
        "--worktree -- src/external_dependencies/source && git clean -fd -- "
        "src/external_dependencies/source\n"
    )


def test_update_reports_fetch_failure(
    tmp_path: Path, monkeypatch: MonkeyPatch, capsys: CaptureFixture[str]
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    manifest = root / "UPSTREAM.yaml"
    manifest.write_text(
        manifest.read_text().replace(str(upstream), str(tmp_path / "gone"))
    )
    git(tmp_path / "ws", "commit", "--quiet", "--all", "--message", "repoint")
    assert tool.main(["update", "source"]) == 1
    err = capsys.readouterr().err
    assert err.startswith(
        f"ERROR: could not fetch upstream branch main from {tmp_path / 'gone'}: "
    )
    assert (root / "description" / "model.txt").read_text() == "A\nb\nc\n"


def test_resolve_manifest_accepts_paths(
    tmp_path: Path, monkeypatch: MonkeyPatch
) -> None:
    upstream, old, _ = make_upstream(tmp_path)
    root = make_workspace(tmp_path, monkeypatch, upstream, old)
    manifest = root / "UPSTREAM.yaml"
    assert tool.resolve_manifest("source") == manifest
    assert tool.resolve_manifest("src/external_dependencies/source") == manifest
    assert tool.resolve_manifest(str(root)) == manifest
    assert tool.resolve_manifest(str(manifest)) == manifest


@mark.parametrize(
    "status,changed",
    [(1, True), (128, True), (1, False), (0, False), (2, False), (0, True), (2, True)],
)
def test_refresh_workflow_only_prepares_pr_for_completed_updates(
    tmp_path: Path, monkeypatch: MonkeyPatch, status: int, changed: bool
) -> None:
    """Reject operational failures even after a rewrite; retain clean and repairable updates."""
    workflow = (MODULE_PATH.parents[1] / ".github" / "workflows" / "ci.yaml").read_text(
        encoding="utf-8"
    )
    step = workflow.split("      - name: Re-vendor at the upstream branch head\n", 1)[1]
    script = textwrap.dedent(
        step.split("        run: |\n", 1)[1].split("\n      # PRs opened", 1)[0]
    )
    workspace = tmp_path / "ws"
    root = workspace / "src" / "external_dependencies" / "source"
    root.mkdir(parents=True)
    (root / "UPSTREAM.yaml").write_text("upstream:\n  commit: old\n")
    git(workspace, "init", "--quiet", "--initial-branch=main")
    git(workspace, "add", "--all")
    git(workspace, "commit", "--quiet", "--message", "vendor")
    (workspace / "bin").mkdir()
    (workspace / "bin" / "vendored_dependency.py").write_text(
        "from pathlib import Path\n"
        "import sys\n"
        + (
            "Path('src/external_dependencies/source/UPSTREAM.yaml').write_text('upstream:\\n  commit: new\\n')\n"
            if changed
            else ""
        )
        + f"print('refresh diagnostic')\nsys.exit({status})\n"
    )
    runner_temp = tmp_path / "runner"
    runner_temp.mkdir()
    output = tmp_path / "output"
    output.touch()
    for key, value in {
        "SOURCE": "source",
        "SOURCE_PATH": "src/external_dependencies/source",
        "RUNNER_TEMP": str(runner_temp),
        "GITHUB_OUTPUT": str(output),
        "GITHUB_SERVER_URL": "https://github.com",
        "GITHUB_REPOSITORY": "PickNikRobotics/moveit_pro_example_ws",
        "GITHUB_RUN_ID": "123",
    }.items():
        monkeypatch.setenv(key, value)
    result = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", script],
        cwd=workspace,
        capture_output=True,
        text=True,
        check=False,
    )
    assert "refresh diagnostic" in result.stdout
    body = runner_temp / "pr-body.md"
    if status in (0, 2) and changed:
        assert result.returncode == 0, result.stdout + result.stderr
        assert f"clean={'true' if status == 0 else 'false'}\n" in output.read_text()
        assert "new=new\n" in output.read_text()
        assert "refresh diagnostic" in body.read_text()
    else:
        assert result.returncode == 1, result.stdout + result.stderr
        assert "::error::" in result.stdout
        assert output.read_text() == ""
        assert not body.exists()


WORKFLOWS = MODULE_PATH.parents[1] / ".github" / "workflows"
DRAFT_REFRESH = (
    "github.event_name == 'pull_request' && github.event.pull_request.draft"
    " && startsWith(github.head_ref, 'vendored-refresh/')"
)


def workflow_jobs(name: str) -> dict[str, str]:
    """Split a workflow file into its top-level job blocks, keyed by job id."""
    text = (WORKFLOWS / name).read_text(encoding="utf-8")
    parts = re.split(r"^  ([\w-]+):\n", text.split("\njobs:\n", 1)[1], flags=re.M)
    return dict(zip(parts[1::2], parts[2::2]))


def job_if(block: str) -> str:
    match = re.search(r"^    if: (.*?)^    \w", block, re.M | re.S)
    assert match is not None
    return match.group(1)


def test_secret_bearing_jobs_wait_for_review_of_refresh_drafts() -> None:
    """Unread upstream code on a refresh draft must not reach CI secrets."""
    jobs = workflow_jobs("ci.yaml")
    secret_jobs = {
        name
        for name, block in jobs.items()
        if any(
            marker in block
            for marker in (
                "STUDIO_CI_LICENSE_KEY",
                "LFS_CACHE_ROLE_ARN",
                "id-token: write",
            )
        )
    }
    assert secret_jobs == {"integration-test", "integration-test-weekly"}
    assert f"!({DRAFT_REFRESH})" in job_if(jobs["integration-test"])
    assert "pull_request" not in job_if(jobs["integration-test-weekly"])
    build_status = jobs["build-status"]
    assert f"AWAITING_REVIEW: ${{{{ {DRAFT_REFRESH} }}}}" in build_status
    assert "process.env.AWAITING_REVIEW === 'true'" in build_status


def test_review_workflow_never_runs_pr_code() -> None:
    """The review workflow holds App secrets, so it must only touch refs."""
    workflow = (WORKFLOWS / "vendored-refresh-ready.yaml").read_text(encoding="utf-8")
    # GitHub blocks pull_request_target on public repositories by default.
    assert "  pull_request:\n    types: [ready_for_review]\n" in workflow
    assert "pull_request_target:" not in workflow
    assert "permissions: {}\n" in workflow
    assert "actions/checkout" not in workflow
    guard = job_if(
        workflow_jobs("vendored-refresh-ready.yaml")["run-integration-tests"]
    )
    assert (
        "startsWith(github.event.pull_request.head.ref, 'vendored-refresh/')" in guard
    )
    assert "github.event.pull_request.head.repo.full_name == github.repository" in guard
    assert "-F force=false" in workflow
    assert '[[ "$HEAD_REF" =~ ^vendored-refresh/[A-Za-z0-9_-]+$ ]]' in workflow
    for field in ("author", "committer"):
        assert f'-f "{field}[name]=vendored_dependency.py"' in workflow
        assert f'-f "{field}[email]=noreply@picknik.ai"' in workflow


@mark.parametrize(
    "ready,edit,undone",
    [
        (True, "modify", True),
        (True, "add", True),
        (True, "delete", True),
        (True, "none", False),
        (False, "modify", False),
    ],
)
def test_refresh_returns_ready_pr_to_draft_only_for_new_upstream_code(
    tmp_path: Path, monkeypatch: MonkeyPatch, ready: bool, edit: str, undone: bool
) -> None:
    """The draft flag must change before the push, and only for unread code."""
    refresh = workflow_jobs("ci.yaml")["vendored-refresh"]
    step_marker = (
        "      - name: Return a ready refresh PR to draft before new upstream code\n"
    )
    assert refresh.index(step_marker) < refresh.index("peter-evans/create-pull-request")
    assert "          draft: true\n" in refresh
    script = textwrap.dedent(
        refresh.split(step_marker, 1)[1]
        .split("        run: |\n", 1)[1]
        .split("\n      #", 1)[0]
    )
    origin = tmp_path / "origin"
    path = "src/external_dependencies/source"
    (origin / path).mkdir(parents=True)
    (origin / path / "UPSTREAM.yaml").write_text("upstream:\n  commit: old\n")
    git(origin, "init", "--quiet", "--initial-branch=main")
    git(origin, "add", "--all")
    git(origin, "commit", "--quiet", "--message", "vendor")
    git(origin, "branch", "vendored-refresh/source")
    workspace = tmp_path / "ws"
    subprocess.run(
        ["git", "clone", "--quiet", "--no-local", str(origin), str(workspace)],
        check=True,
    )
    if edit == "modify":
        (workspace / path / "UPSTREAM.yaml").write_text("upstream:\n  commit: new\n")
    elif edit == "add":
        (workspace / path / "new.cpp").write_text("int main() {}\n")
    elif edit == "delete":
        (workspace / path / "UPSTREAM.yaml").unlink()
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    calls = tmp_path / "gh-calls"
    (bin_dir / "gh").write_text(
        "#!/bin/sh\n"
        f'echo "$*" >> {calls}\n'
        f'if [ "$1 $2" = "pr list" ]; then {"echo 7" if ready else "true"}; fi\n'
    )
    (bin_dir / "gh").chmod(0o755)
    runner_temp = tmp_path / "runner"
    runner_temp.mkdir()
    for key, value in {
        "PATH": f"{bin_dir}:{os.environ['PATH']}",
        "SOURCE": "source",
        "SOURCE_PATH": path,
        "RUNNER_TEMP": str(runner_temp),
        "GITHUB_REPOSITORY": "PickNikRobotics/moveit_pro_example_ws",
        "GITHUB_REPOSITORY_OWNER": "PickNikRobotics",
        "GITHUB_REF_NAME": "main",
        "NEW_COMMIT": "abc123",
    }.items():
        monkeypatch.setenv(key, value)
    result = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", script],
        cwd=workspace,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    log = calls.read_text()
    assert ("pr ready --undo 7" in log) == undone
    assert ("pr comment 7" in log and "abc123" in log) == undone
    assert git(workspace, "diff", "--cached", "--name-only") == ""
