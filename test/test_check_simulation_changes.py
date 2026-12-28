"""
test_check_simulation_changes.py

Test the check which compares what the simulations draw before and after a change

Author: Shisato Yano
"""

import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import zlib

import pytest

root_dir = Path(__file__).absolute().parent.parent
sys.path.append(str(root_dir))
import check_simulation_changes as check

CLOSED_FIGURE = """
import matplotlib.pyplot as plt

def main():
    figure = plt.figure()
    plt.plot([0, 1], [0, {end}])
    plt.close(figure)
"""

# An animation which is made only when show_plot is True, as in the path planners
ANIMATION = """
import matplotlib.animation as anm
import matplotlib.pyplot as plt

show_plot = True

def main():
    if show_plot:
        figure = plt.figure()
        line = plt.plot([0, 1], [0, 0])[0]
        anime = anm.FuncAnimation(figure, lambda i: line.set_ydata([0, {heights}[i]]), frames=3)
        plt.show()
"""


def png_bytes() -> bytes:
    """Smallest complete PNG: a 1 x 1 gray image"""
    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    header = struct.pack(">IIBBBBB", 1, 1, 8, 0, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
            + chunk(b"IDAT", zlib.compress(b"\x00\x00")) + chunk(b"IEND", b""))


def make_tree(root: Path, source: str) -> Path:
    """A checkout with one simulation and the real visualizer"""
    components = root / "src" / "components"
    for folder in ("visualization", "common"):
        shutil.copytree(root_dir / "src" / "components" / folder, components / folder,
                        ignore=shutil.ignore_patterns("__pycache__"))
    (root / "src" / "simulations").mkdir()
    (root / "src" / "simulations" / "line_plot.py").write_text(source, encoding="utf-8")
    return root


def run_compare(tmp_path: Path, base: Path, head: Path, body: str) -> int:
    """Exit code of the check for a pull request with the description body"""
    event = tmp_path / "event.json"
    event.write_text(json.dumps({"pull_request": {"body": body}}), encoding="utf-8")

    result = subprocess.run(
        [sys.executable, str(root_dir / "check_simulation_changes.py"), "compare",
         "--base", str(base), "--head", str(head), "--event", str(event),
         "--out", str(tmp_path / "out"), "--jobs", "2"],
        capture_output=True, text=True)

    print(result.stdout + result.stderr)
    return result.returncode


@pytest.mark.parametrize("head_source, body, exit_code", [
    pytest.param(CLOSED_FIGURE.format(end=1), "", 0, id="same"),
    pytest.param(CLOSED_FIGURE.format(end=2), "", 1, id="changed_and_not_named"),
    pytest.param(CLOSED_FIGURE.format(end=2), "`line_plot` is steeper", 0, id="changed_and_named"),
    pytest.param("def main():\n    pass\n", "line_plot", 1, id="draws_nothing"),
    pytest.param("def main():\n    raise ValueError()\n", "line_plot", 1, id="fails"),
])
def test_compare_two_trees(tmp_path: Path, head_source: str, body: str, exit_code: int) -> None:
    base = make_tree(tmp_path / "base", CLOSED_FIGURE.format(end=1))
    # a comment makes the trees differ, so that the simulations are run
    head = make_tree(tmp_path / "head", "# head\n" + head_source)

    assert run_compare(tmp_path, base, head, body) == exit_code


@pytest.mark.parametrize("head_heights, exit_code", [
    pytest.param("[1, 2, 3]", 0, id="same"),
    pytest.param("[1, 5, 3]", 1, id="middle_frame_changed"),
    pytest.param("[1, 2]", 1, id="frame_raises"),
])
def test_frames_of_animations_are_compared(tmp_path: Path, head_heights: str, exit_code: int) -> None:
    base = make_tree(tmp_path / "base", ANIMATION.format(heights="[1, 2, 3]"))
    head = make_tree(tmp_path / "head", "# head\n" + ANIMATION.format(heights=head_heights))

    assert run_compare(tmp_path, base, head, "") == exit_code


def make_source_tree(root: Path, files: dict[str, str]) -> Path:
    """A checkout with two simulations: one loads part.py through middle.py, one loads nothing"""
    sources = {"src/simulations/uses_part.py": "from middle import value\n",
               "src/simulations/alone.py": "import sys\n",
               "src/components/a/middle.py": "from part import value\n",
               "src/components/b/part.py": "value = 1\n",
               "requirements.txt": "numpy\n", **files}
    for relative, source in sources.items():
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        if source is not None:
            path.write_text(source, encoding="utf-8")
    return root


@pytest.mark.parametrize("base_files, head_files, selected", [
    pytest.param({}, {"README.md": "not watched"}, [], id="no_difference"),
    pytest.param({}, {"src/components/b/part.py": "value = 2\n"}, ["uses_part"], id="imported_part"),
    pytest.param({}, {"src/components/b/unused.py": ""}, [], id="unused_file"),
    pytest.param({}, {"src/components/b/part.py": None}, ["uses_part"], id="removed_part"),
    pytest.param({}, {"src/simulations/alone.py": None, "src/simulations/renamed.py": "import sys\n"},
                 ["alone", "renamed"], id="renamed_simulation"),
    pytest.param({}, {"requirements.txt": "scipy\n"}, ["alone", "uses_part"], id="requirements"),
    pytest.param({}, {"src/components/b/data.json": "{}"}, ["alone", "uses_part"], id="not_python"),
    pytest.param({}, {"src/simulations/alone.gif": "demo"}, [], id="gif_only"),
    pytest.param({}, {"src/simulations/alone.gif": "demo", "src/components/b/part.py": "value = 2\n"},
                 ["uses_part"], id="gif_and_part"),
    pytest.param({}, {"check_simulation_changes.py": ""}, ["alone", "uses_part"], id="check_itself"),
    pytest.param({}, {"src/components/b/other.py": "import importlib\n"},
                 ["alone", "uses_part"], id="dynamic_import"),
    pytest.param({}, {"src/components/b/middle.py": ""}, ["alone", "uses_part"], id="same_module_name"),
])
def test_select_simulations(tmp_path: Path, base_files: dict, head_files: dict, selected: list[str]) -> None:
    base = make_source_tree(tmp_path / "base", base_files)
    head = make_source_tree(tmp_path / "head", head_files)

    assert check.select_simulations(base, head)[0] == selected


@pytest.mark.parametrize("bodies, exit_code", [
    pytest.param(["", "`line_plot` is steeper"], 0, id="named_by_one"),
    pytest.param(["<!-- not closed", "line_plot"], 0, id="comment_of_another_body"),
    pytest.param(["line_plot_2"], 1, id="not_named"),
    pytest.param([], 1, id="no_pull_request"),
])
def test_weekly_comparison_takes_every_description(tmp_path: Path, bodies: list[str], exit_code: int) -> None:
    base = make_tree(tmp_path / "base", CLOSED_FIGURE.format(end=1))
    head = make_tree(tmp_path / "head", CLOSED_FIGURE.format(end=2))

    assert check.compare(base, head, tmp_path / "out", tmp_path / "work", bodies, True,
                         sys.executable, sys.executable, 2) == exit_code


def test_descriptions_of_merged_pull_requests(monkeypatch: pytest.MonkeyPatch) -> None:
    pull_requests = {"first": [{"number": 1, "merged_at": "2026-01-01", "body": "one"}],
                     "second": [{"number": 1, "merged_at": "2026-01-01", "body": "one"},
                                {"number": 2, "merged_at": None, "body": "open"}],
                     "third": []}
    monkeypatch.setattr(check, "git", lambda *args: "first\nsecond\nthird")
    monkeypatch.setattr(check, "gh_api_list", lambda endpoint: pull_requests[endpoint.split("/")[-2]])

    assert check.merged_descriptions(root_dir, "base", "owner/name") == ["one"]


def test_colors_of_a_colormap_are_compared() -> None:
    from matplotlib.colors import ListedColormap
    from matplotlib.figure import Figure

    def describe(second_color: str) -> bytes:
        figure = Figure()
        figure.add_subplot().imshow([[0, 1]], cmap=ListedColormap(["white", second_color]))
        return check.describe_figure(figure)

    assert describe("red") == describe("red")
    assert describe("red") != describe("blue")


@pytest.mark.parametrize("pull_request_sha, comments", [
    pytest.param("checked", 1, id="head_of_the_run"),
    pytest.param("pushed_later", 0, id="another_head"),
])
def test_comment_only_on_the_head_which_was_checked(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, pull_request_sha: str, comments: int) -> None:
    artifact = tmp_path / "artifact"
    artifact.mkdir()
    (artifact / check.DONE_MARKER).write_text("compared\n", encoding="utf-8")
    (artifact / "line_plot.after.png").write_bytes(png_bytes())
    repository = make_tree(tmp_path / "repository", "")
    posted = []

    def fake_gh_api(*args: str) -> object:
        if "POST" in args:
            posted.append(args)
            return {}
        if args[0].startswith("repos/owner/name/pulls?"):
            return [[{"number": 7, "head": {"sha": pull_request_sha, "repo": {"full_name": "fork/name"}}}]]
        return [[]]

    monkeypatch.setattr(check, "gh_api", fake_gh_api)
    monkeypatch.setattr(check, "publish_images", lambda *args: "commit")
    for name, value in (("REPO", "owner/name"), ("HEAD_SHA", "checked"),
                        ("HEAD_REPO", "fork/name"), ("HEAD_BRANCH", "branch")):
        monkeypatch.setenv(name, value)

    check.comment(artifact, repository)

    assert len(posted) == comments


@pytest.mark.parametrize("description, missing", [
    pytest.param("kalman_filter_1d_pos changed", [], id="named"),
    pytest.param("kalman_filter_1d_pos.py", [], id="file_name"),
    pytest.param("kalman_filter_1d_pos_spd changed", ["kalman_filter_1d_pos"], id="longer_name"),
    pytest.param("<!-- kalman_filter_1d_pos -->", ["kalman_filter_1d_pos"], id="html_comment"),
    pytest.param("<!-- kalman_filter_1d_pos", ["kalman_filter_1d_pos"], id="unclosed_comment"),
])
def test_names_missing_from(description: str, missing: list[str]) -> None:
    assert check.names_missing_from(description, ["kalman_filter_1d_pos"]) == missing


def test_only_images_of_known_simulations_are_used(tmp_path: Path) -> None:
    artifact = tmp_path / "artifact"
    (artifact / "nested").mkdir(parents=True)
    (artifact / "nested" / "line_plot.before.png").write_bytes(png_bytes())
    (artifact / "line_plot.after.png").write_bytes(png_bytes())
    (artifact / "unknown.after.png").write_bytes(png_bytes())
    (artifact / "line_plot.other.png").write_bytes(png_bytes())
    (artifact / "script.before.png").write_bytes(b"<script>alert(1)</script>")
    (artifact / "trailing.before.png").write_bytes(png_bytes() + b"<script>")

    images = check.collect_images(artifact, {"line_plot", "script", "trailing"})

    assert images == {"line_plot": {"after": artifact / "line_plot.after.png"}}
    body = check.comment_body(images, "https://example.invalid/dir")
    assert '| `line_plot` | no image | <img src="https://example.invalid/dir/line_plot.after.png"' in body


def test_links_and_too_large_images_are_not_used(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    artifact = tmp_path / "artifact"
    artifact.mkdir()
    (tmp_path / "outside.png").write_bytes(png_bytes())
    (artifact / "link.after.png").symlink_to(tmp_path / "outside.png")
    end_chunk = png_bytes()[-12:]
    (artifact / "large.after.png").write_bytes(
        png_bytes()[:-12] + bytes(check.MAX_IMAGE_BYTES) + end_chunk)
    # before the total is lowered, which alone would also reject the large image
    assert check.collect_images(artifact, {"link", "large"}) == {}

    for name in ("first", "second", "third"):
        (artifact / f"{name}.after.png").write_bytes(png_bytes())
    monkeypatch.setattr(check, "MAX_TOTAL_BYTES", 2 * len(png_bytes()))

    images = check.collect_images(artifact, {"link", "large", "first", "second", "third"})

    assert list(images) == ["first", "second"]
