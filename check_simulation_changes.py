"""
check_simulation_changes.py

Runs simulations of two checkouts as a normal run does (show_plot is True), and compares
every frame of their animations and their figures. No window is opened and no GIF is saved,
so what is drawn only with --save-gif is not compared.

On a pull request, only the simulations which load a changed file are run, and the check
fails when one of them changed and the description doesn't name it. Once a week, all
simulations of main are compared with the ones of 15 days before, and every changed one
has to be named by a pull request merged in between, so what the selection of a pull
request misses is found up to a week later, or two weeks when one weekly run is missed.
In both cases, the check also fails when a simulation which was run fails or draws nothing.
Used by .github/workflows/Simulation_Check.yml and Simulation_Check_Comment.yml.

Author: Shisato Yano
"""

import argparse
import ast
from concurrent.futures import ThreadPoolExecutor
import hashlib
import importlib
import io
import json
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.parse

# What can change the result of the check
WATCHED_PATHS = ["src", "requirements.txt", "check_simulation_changes.py",
                 ".github/workflows/Simulation_Check.yml",
                 ".github/workflows/Simulation_Check_Comment.yml"]
# Written into the artifact when the comparison has finished, also when it was skipped
DONE_MARKER = "compared.txt"
IMAGE_BRANCH = "simulation-check-images"
COMMENT_MARKER = "<!-- simulation-check -->"
TIMEOUT_SEC = 1800
MAX_IMAGE_BYTES = 200 * 1024
MAX_TOTAL_BYTES = 10 * 1024 * 1024
IMAGE_NAME = re.compile(r"([A-Za-z0-9_]{1,100})\.(before|after)\.png")


def simulation_scripts(tree: Path) -> dict[str, Path]:
    """
    Returns the simulation scripts of a tree, keyed by script name

    tree: Root directory of a checkout of this repository
    """
    scripts = {}
    for path in sorted((tree / "src" / "simulations").rglob("*.py")):
        if path.stem in scripts:
            raise ValueError(f"Two simulations are named {path.stem}: {scripts[path.stem]} and {path}")
        scripts[path.stem] = path
    return scripts


def watched_files(tree: Path) -> dict[str, bytes]:
    """
    Returns the contents of the files under WATCHED_PATHS, keyed by relative path

    tree: Root directory of a checkout of this repository
    """
    files = {}
    for watched in WATCHED_PATHS:
        root = tree / watched
        for path in ([root] if root.is_file() else root.rglob("*")):
            if path.is_file() and "__pycache__" not in path.parts:
                files[path.relative_to(tree).as_posix()] = path.read_bytes()
    return files


def loaded_files(tree: Path) -> dict[str, set[str]] | None:
    """
    Returns the files under src which each simulation can load, itself included, as
    simulation name -> relative paths. The imports are followed by module name, since the
    scripts find their modules with sys.path.append. Returns None when they can't be
    followed: two modules of the same name, a file which can't be parsed or a dynamic import

    tree: Root directory of a checkout of this repository
    """
    paths = sorted((tree / "src").rglob("*.py"))
    modules = {}
    for path in paths:
        name = path.parent.name if path.name == "__init__.py" else path.stem
        if name in modules:
            return None
        modules[name] = path

    imports = {}
    for path in paths:
        try:
            nodes = list(ast.walk(ast.parse(path.read_bytes())))
        except (SyntaxError, ValueError):
            return None
        names = []
        for node in nodes:
            if isinstance(node, ast.Import):
                names += [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                # "from a import b" can load the module a.b
                names += [node.module or ""] + [alias.name for alias in node.names]
            elif isinstance(node, ast.Name) and node.id in ("__import__", "eval", "exec"):
                return None
        parts = {part for name in names for part in name.split(".")}
        if parts & {"importlib", "runpy", "pkgutil"}:
            return None
        imports[path] = [modules[part] for part in parts if part in modules]

    loaded = {}
    for name, script in simulation_scripts(tree).items():
        seen, todo = set(), [script]
        while todo:
            path = todo.pop()
            if path not in seen:
                seen.add(path)
                todo += imports[path]
        loaded[name] = {path.relative_to(tree).as_posix() for path in seen}
    return loaded


def select_simulations(base: Path, head: Path) -> tuple[list[str], str]:
    """
    Returns the names of the simulations which can behave differently in the two trees,
    and the reason for this selection. All of them are selected when in doubt

    base, head: Root directories of the two checkouts
    """
    every_name = sorted(set(simulation_scripts(base)) | set(simulation_scripts(head)))
    base_files, head_files = watched_files(base), watched_files(head)
    changed = {path for path in set(base_files) | set(head_files)
               if base_files.get(path) != head_files.get(path)}
    if not changed:
        return [], "there is no difference in src, requirements.txt or the check itself"

    # what isn't a module under src can affect any simulation, except the demo GIFs,
    # which the simulations only write
    others = sorted(path for path in changed
                    if not (path.startswith("src/") and path.endswith((".py", ".gif"))))
    if others:
        return every_name, "all of them are run because of " + ", ".join(others[:3])

    base_loaded, head_loaded = loaded_files(base), loaded_files(head)
    if base_loaded is None or head_loaded is None:
        return every_name, "all of them are run because the imports can't be followed"

    selected = [name for name in every_name
                if changed & (base_loaded.get(name, set()) | head_loaded.get(name, set()))]
    if not selected:
        return selected, "none of them loads a changed file"
    return selected, "only the ones which load a changed file are run"


def arrow_directions(artist: object) -> list:
    """
    Returns the arrow vectors of quiver(), which its paths don't have. Empty for other artists

    artist: Matplotlib collection
    """
    return [getattr(artist, name) for name in ("U", "V") if hasattr(artist, name)]


def describe_artist(artist: object) -> bytes:
    """
    Returns what an artist shows (kind, coordinates, colors and texts) as bytes

    artist: Matplotlib artist. Coordinates are rounded to 6 decimals
    """
    from matplotlib.collections import Collection
    from matplotlib.colors import to_rgba_array
    from matplotlib.image import AxesImage
    from matplotlib.legend import Legend
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    from matplotlib.text import Text
    import numpy as np

    def numbers(values: object) -> bytes:
        array = np.ma.filled(np.ma.asarray(values, dtype=float), np.nan)
        return str(array.shape).encode() + (np.round(array, 6) + 0.0).tobytes()

    def colors(values: object) -> bytes:
        return numbers(to_rgba_array(values))

    # a name doesn't tell the colors: every ListedColormap made from a list has the same one
    def colormap(cmap: object) -> bytes:
        return colors(cmap(np.arange(cmap.N))) + colors([cmap.get_under(), cmap.get_over(), cmap.get_bad()])

    parts = [type(artist).__name__.encode(), str(artist.get_visible()).encode(),
             str(artist.get_alpha()).encode()]
    if isinstance(artist, Line2D):
        parts += [numbers(artist.get_xydata()), colors(artist.get_color()),
                  colors(artist.get_markerfacecolor()), colors(artist.get_markeredgecolor()),
                  f"{artist.get_linestyle()} {artist.get_linewidth()} "
                  f"{artist.get_marker()} {artist.get_markersize()}".encode()]
    elif isinstance(artist, Patch):
        vertices = artist.get_patch_transform().transform(artist.get_path().vertices)
        parts += [numbers(vertices), colors(artist.get_facecolor()), colors(artist.get_edgecolor()),
                  f"{artist.get_linestyle()} {artist.get_linewidth()}".encode()]
    elif isinstance(artist, Collection):
        parts += [numbers(artist.get_offsets()), colors(artist.get_facecolor()),
                  colors(artist.get_edgecolor()), numbers(artist.get_linewidth())]
        parts += [numbers(path.vertices) for path in artist.get_paths()]
        if artist.get_array() is not None:
            parts += [numbers(artist.get_array()), numbers(artist.get_clim()),
                      colormap(artist.get_cmap())]
        parts += [numbers(values) for values in arrow_directions(artist)]
    elif isinstance(artist, AxesImage):
        parts += [numbers(artist.get_array()), numbers(artist.get_extent()),
                  numbers(artist.get_clim()), colormap(artist.get_cmap())]
    elif isinstance(artist, Text):
        parts += [artist.get_text().encode(), numbers(artist.get_position()), colors(artist.get_color())]
    elif isinstance(artist, Legend):
        parts += [text.get_text().encode() for text in artist.get_texts()]
    return b"|".join(parts)


def describe_figure(figure: object) -> bytes:
    """
    Returns what all axes of a figure show as bytes

    figure: Matplotlib figure
    """
    from matplotlib.axes import Axes
    from matplotlib.axis import Axis
    from matplotlib.spines import Spine

    parts = []
    for child in figure.get_children():
        if not isinstance(child, Axes):
            parts.append(describe_artist(child))
            continue
        parts.append(f"{child.get_xlim()} {child.get_ylim()} "
                     f"{child.get_xlabel()} {child.get_ylabel()}".encode())
        parts += [describe_artist(artist) for artist in child.get_children()
                  if not isinstance(artist, (Axis, Spine))]
    return b"\n".join(parts)


class Recorder:
    """
    Records every frame of the animations and every figure with data,
    also the figures a simulation clears or closes before it returns
    """

    def __init__(self) -> None:
        self.frames = 0
        self.digest = hashlib.sha256()
        self.images = []
        self.animations = []

    def add_frame(self, figure: object) -> None:
        """
        figure: Figure of the animation, after a frame was drawn on it
        """
        self.frames += 1
        self.digest.update(describe_figure(figure))

    def add_figure(self, figure: object) -> None:
        """
        figure: Figure to keep, both as described artists and as an image. Ignored without data
        """
        from PIL import Image

        if not any(axes.has_data() for axes in figure.axes):
            return
        self.digest.update(describe_figure(figure))
        buffer = io.BytesIO()
        figure.savefig(buffer, format="png", dpi=50)
        self.images.append(Image.open(buffer).convert("RGB"))

    def save_image(self, path: Path) -> str | None:
        """
        Writes all kept figures, one below the other, as one PNG file

        path: PNG file to write
        Returns the hash of the pixels, or None when there is no figure
        """
        from PIL import Image

        if not self.images:
            return None
        width_px = max(image.width for image in self.images)
        sheet = Image.new("RGB", (width_px, sum(image.height for image in self.images)), "white")
        top_px = 0
        for image in self.images:
            sheet.paste(image, (0, top_px))
            top_px += image.height
        sheet.save(path)
        return hashlib.sha256(f"{sheet.size}".encode() + sheet.tobytes()).hexdigest()

    def install(self) -> None:
        """
        Replaces FuncAnimation and show() of matplotlib, and hooks clear() and close(),
        so that drawing is recorded without a window
        """
        from matplotlib import animation
        from matplotlib.figure import Figure
        import matplotlib.pyplot as plt

        recorder = self
        original_clear = Figure.clear
        original_close = plt.close

        class RecordedAnimation:
            """
            Stands in for FuncAnimation. show() draws all its frames at once
            """

            def __init__(self, figure, func, frames, init_func=None, fargs=(), **_) -> None:
                self.figure, self.func, self.init_func, self.fargs = figure, func, init_func, fargs
                self.frames = frames if hasattr(frames, "__iter__") else range(frames)
                recorder.animations.append(self)

            def draw_frames(self) -> None:
                if self.init_func:
                    self.init_func()
                for frame in self.frames:
                    self.func(frame, *self.fargs)
                    recorder.add_frame(self.figure)

        def recorded_clear(figure, *args, **kwargs):
            # Figure() itself calls clear() before the figure has a list of axes
            if getattr(figure, "_axstack", None) is not None:
                recorder.add_figure(figure)
            original_clear(figure, *args, **kwargs)

        def open_figures() -> list:
            return [plt.figure(number) for number in plt.get_fignums()]

        def recorded_close(*args, **kwargs):
            before = open_figures()
            original_close(*args, **kwargs)
            after = open_figures()
            for figure in before:
                if figure not in after:
                    recorder.add_figure(figure)

        def recorded_show(*args, **kwargs):
            animations, recorder.animations = recorder.animations, []
            for shown in animations:
                if shown.figure in open_figures():
                    shown.draw_frames()
            # the figures are gone after their windows are closed
            recorded_close("all")

        animation.FuncAnimation = RecordedAnimation
        Figure.clear = recorded_clear
        plt.close = recorded_close
        plt.show = recorded_show


def run_one(script: Path, out: Path) -> None:
    """
    Runs main() of one simulation in this process and writes what it drew to out

    script: Simulation script in the checkout
    out: Directory for <script name>.json and <script name>.png
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    recorder = Recorder()
    recorder.install()
    np.random.seed(42)
    random.seed(42)
    sys.path.insert(0, str(script.parent))
    sys.argv = [str(script)]
    started_sec = time.time()
    error = None
    try:
        module = importlib.import_module(script.stem)
        module.show_plot = True
        module.main()
        for number in plt.get_fignums():
            recorder.add_figure(plt.figure(number))
    except (Exception, SystemExit) as exception:
        error = f"{type(exception).__name__}: {exception}"

    result = {"error": error,
              "frames": recorder.frames,
              "figures": len(recorder.images),
              "digest": recorder.digest.hexdigest(),
              "image": recorder.save_image(out / f"{script.stem}.png"),
              "seconds": round(time.time() - started_sec, 1)}
    (out / f"{script.stem}.json").write_text(json.dumps(result), encoding="utf-8")


def run_tree(tree: Path, names: list[str], python: str, out: Path, pool: ThreadPoolExecutor) -> dict:
    """
    Starts the named simulations of a tree, each in its own process

    tree: Root directory of the checkout
    names: Simulation names. The ones which the tree doesn't have are left out
    python: Python interpreter which has the requirements of the tree
    out: Directory for the results
    pool: Pool which limits how many processes run at once
    Returns the pending results, keyed by simulation name
    """
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, MPLBACKEND="Agg", PYTHONHASHSEED="0", PYTHONDONTWRITEBYTECODE="1",
               OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")

    def run(name: str, script: Path) -> dict:
        command = [python, str(Path(__file__).resolve()), "run-one",
                   "--script", str(script), "--out", str(out)]
        log = out / f"{name}.log"
        try:
            with open(log, "wb") as output:
                subprocess.run(command, cwd=tree, env=env, stdout=output, stderr=output,
                               timeout=TIMEOUT_SEC)
        except subprocess.TimeoutExpired:
            return {"error": f"Timed out after {TIMEOUT_SEC} seconds"}
        result = out / f"{name}.json"
        if result.is_file():
            return json.loads(result.read_text(encoding="utf-8"))
        return {"error": "The process ended without a result: "
                         + log.read_text(encoding="utf-8", errors="replace")[-2000:]}

    return {name: pool.submit(run, name, script)
            for name, script in simulation_scripts(tree).items() if name in names}


def classify(base: dict | None, head: dict | None) -> str:
    """
    Returns what happened to one simulation:
    "failed", "nothing to compare", "removed", "new", "base failed", "changed" or "same"

    base, head: Results of run_one, None when the tree doesn't have the simulation
    """
    if head is None:
        return "removed"
    if head["error"]:
        return "failed"
    if not head["frames"] and not head["figures"]:
        return "nothing to compare"
    if base is None:
        return "new"
    if base["error"]:
        return "base failed"
    if (base["digest"], base["image"]) != (head["digest"], head["image"]):
        return "changed"
    return "same"


def names_missing_from(description: str, names: list[str]) -> list[str]:
    """
    Returns the names which are not written as whole words in a PR description

    description: Body of the pull request. HTML comments don't count
    names: Simulation names
    """
    visible = re.sub(r"<!--.*?(-->|\Z)", " ", description, flags=re.S)
    return [name for name in names
            if not re.search(rf"(?<![A-Za-z0-9_]){re.escape(name)}(?![A-Za-z0-9_])", visible)]


def compare(base: Path, head: Path, out: Path, work: Path, descriptions: list[str],
            weekly: bool, base_python: str, head_python: str, jobs: int) -> int:
    """
    Runs and compares simulations. Returns the exit code of the check

    base, head: Root directories of the two checkouts
    out: Directory for the before and after images, which becomes the artifact
    work: Directory for results and logs
    descriptions: Bodies of the pull requests which made the difference
    weekly: Runs all simulations, not only the ones which load a changed file
    base_python, head_python: Interpreters with the requirements of each tree
    jobs: Number of simulations which run at the same time
    """
    out.mkdir(parents=True, exist_ok=True)
    every_name = set(simulation_scripts(base)) | set(simulation_scripts(head))
    if weekly:
        names, reason = sorted(every_name), "the weekly comparison runs all of them"
    else:
        names, reason = select_simulations(base, head)
    if every_name and not names:
        (out / DONE_MARKER).write_text("skipped\n", encoding="utf-8")
        report([f"No simulation was run: {reason}."])
        return 0

    started_sec = time.time()
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        base_runs = run_tree(base, names, base_python, work / "base", pool)
        head_runs = run_tree(head, names, head_python, work / "head", pool)
    base_results = {name: run.result() for name, run in base_runs.items()}
    head_results = {name: run.result() for name, run in head_runs.items()}

    statuses = {name: classify(base_results.get(name), head_results.get(name))
                for name in sorted(set(base_results) | set(head_results))}
    for name, status in statuses.items():
        if status == "same":
            continue
        for tree, side in (("base", "before"), ("head", "after")):
            image = work / tree / f"{name}.png"
            if image.is_file():
                shutil.copyfile(image, out / f"{name}.{side}.png")
    (out / DONE_MARKER).write_text("compared\n", encoding="utf-8")

    def named(status: str) -> list[str]:
        return [name for name in statuses if statuses[name] == status]

    lines = [f"Compared {len(statuses)} of {len(every_name)} simulations in "
             f"{time.time() - started_sec:.0f} seconds: {reason}.",
             "", "| Simulation | Result | Frames | Figures | Seconds |", "|---|---|---|---|---|"]
    for name, status in statuses.items():
        result = head_results.get(name) or base_results[name]
        lines.append(f"| {name} | {status} | {result.get('frames', '-')} | "
                     f"{result.get('figures', '-')} | {result.get('seconds', '-')} |")

    errors = []
    for name in named("failed"):
        errors.append(f"{name} failed: {head_results[name]['error']}")
    for name in named("nothing to compare"):
        errors.append(f"{name} draws no frame and no figure, so it can't be compared.")
    missing = [name for name in named("changed")
               if all(names_missing_from(description, [name]) for description in descriptions)]
    if missing:
        remedy = ("None of the pull requests merged in between names them. If that is intended, "
                  "write their names in the description of the one which changed them and run "
                  "this check again" if weekly else
                  "If that is intended, write their names in the description of the pull request "
                  "(editing it runs this check again)")
        errors.append(f"These simulations behave differently from the base. {remedy}: "
                      + ", ".join(missing))
    if not statuses:
        errors.append("No simulation was found.")
    report(lines + [""] + [f"ERROR: {error}" for error in errors] + ([] if errors else ["Passed."]))
    return 1 if errors else 0


def report(lines: list[str]) -> None:
    """
    Prints the lines and, on GitHub Actions, writes them to the summary of the job

    lines: Lines of Markdown
    """
    text = "\n".join(lines)
    print(text)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a", encoding="utf-8") as file:
            file.write(text + "\n")


def is_png(data: bytes) -> bool:
    """
    Returns True if data starts with the PNG signature and ends with the IEND chunk

    data: Content of the file
    """
    return (data.startswith(b"\x89PNG\r\n\x1a\n")
            and data.endswith(b"\x00\x00\x00\x00IEND\xaeB`\x82"))


def collect_images(artifact: Path, known_names: set[str]) -> dict[str, dict[str, Path]]:
    """
    Returns the usable images of the artifact, as name -> "before"/"after" -> file.
    The artifact comes from a run of the pull request's code, possibly of a fork, so it is
    not trusted: only small PNG files named after a known simulation are used

    artifact: Directory the artifact was extracted into. Subdirectories and links are ignored
    known_names: Simulation names which are allowed
    """
    images = {}
    total_bytes = 0
    for path in sorted(artifact.iterdir()):
        match = IMAGE_NAME.fullmatch(path.name)
        if not match or match.group(1) not in known_names or path.is_symlink() or not path.is_file():
            continue
        size_bytes = path.stat().st_size
        if size_bytes > MAX_IMAGE_BYTES or total_bytes + size_bytes > MAX_TOTAL_BYTES:
            continue
        if not is_png(path.read_bytes()):
            continue
        total_bytes += size_bytes
        images.setdefault(match.group(1), {})[match.group(2)] = path
    return images


def comment_body(images: dict[str, dict[str, Path]], base_url: str) -> str:
    """
    Returns the Markdown of the PR comment

    images: Result of collect_images
    base_url: URL of the directory the images were published in
    """
    if not images:
        return (f"{COMMENT_MARKER}\nThe simulation check of the latest run has no before/after "
                "images. See the log of the check for its result.\n")

    def cell(name: str, side: str) -> str:
        if side not in images[name]:
            return "no image"
        return f'<img src="{base_url}/{images[name][side].name}" width="300">'

    rows = "".join(f"| `{name}` | {cell(name, 'before')} | {cell(name, 'after')} |\n"
                   for name in sorted(images))
    return (f"{COMMENT_MARKER}\n**These simulations draw something different from the base, "
            "exist on one side only, or couldn't be run on one of the two.** Images show the last "
            "state of each figure, so a change in the middle of an animation may not be visible "
            "in them.\n\n"
            "| Simulation | Before | After |\n|---|---|---|\n" + rows)


def git(repository: Path, *args: str, env: dict[str, str] | None = None) -> str:
    """
    Runs a git command in a repository and returns its output

    repository: Directory of the clone
    args: Arguments of git
    env: Environment variables, the current ones when None
    """
    return subprocess.run(["git", "-C", str(repository), *args], env=env, check=True,
                          capture_output=True, text=True).stdout.strip()


def publish_images(repository: Path, images: dict[str, dict[str, Path]], directory: str) -> str:
    """
    Commits the images to the orphan branch IMAGE_BRANCH and pushes it to origin,
    without touching the working tree. Returns the SHA of the commit which has the images

    repository: Clone which can push to origin
    images: Result of collect_images
    directory: Directory of the images in the branch
    """
    ref = f"refs/heads/{IMAGE_BRANCH}"
    for attempt in range(5):
        with tempfile.TemporaryDirectory() as temporary:
            env = dict(os.environ, GIT_INDEX_FILE=temporary + "/index",
                       GIT_AUTHOR_NAME="github-actions[bot]",
                       GIT_AUTHOR_EMAIL="41898282+github-actions[bot]@users.noreply.github.com",
                       GIT_COMMITTER_NAME="github-actions[bot]",
                       GIT_COMMITTER_EMAIL="41898282+github-actions[bot]@users.noreply.github.com")
            parent = []
            if git(repository, "ls-remote", "origin", ref):
                git(repository, "fetch", "--depth=1", "origin", ref)
                parent = ["-p", git(repository, "rev-parse", "FETCH_HEAD")]
                git(repository, "read-tree", parent[1], env=env)
            for sides in images.values():
                for path in sides.values():
                    blob = git(repository, "hash-object", "-w", str(path.resolve()))
                    git(repository, "update-index", "--add", "--cacheinfo",
                        f"100644,{blob},{directory}/{path.name}", env=env)
            tree = git(repository, "write-tree", env=env)
            if parent and tree == git(repository, "rev-parse", parent[1] + "^{tree}"):
                return parent[1]
            commit = git(repository, "commit-tree", tree, *parent,
                         "-m", f"Images of {directory}", env=env)
        try:
            git(repository, "push", "origin", f"{commit}:{ref}")
            return commit
        except subprocess.CalledProcessError as error:
            # another run may have pushed in between
            print(error.stderr, file=sys.stderr)
            time.sleep(5 * (attempt + 1))
    raise RuntimeError(f"Could not push the images to {IMAGE_BRANCH}")


def gh_api(*args: str) -> object:
    """
    Calls the GitHub API with gh and returns the parsed response

    args: Arguments of "gh api"
    """
    result = subprocess.run(["gh", "api", *args], check=True, capture_output=True, text=True)
    return json.loads(result.stdout)


def gh_api_list(endpoint: str) -> list:
    """
    Returns the items of all pages of a list

    endpoint: API endpoint
    """
    return [item for page in gh_api(endpoint, "--paginate", "--slurp") for item in page]


def merged_descriptions(repository: Path, base_sha: str, repo: str) -> list[str]:
    """
    Returns the bodies of the pull requests merged after a commit

    repository: Clone with the whole history
    base_sha: Commit after which the first-parent history of HEAD is looked at
    repo: "owner/name" on GitHub
    """
    bodies = {}
    for commit in git(repository, "rev-list", "--first-parent", f"{base_sha}..HEAD").split():
        for pull_request in gh_api_list(f"repos/{repo}/commits/{commit}/pulls"):
            if pull_request["merged_at"]:
                bodies[pull_request["number"]] = pull_request["body"] or ""
    return list(bodies.values())


def comment(artifact: Path, repository: Path) -> None:
    """
    Publishes the images of a finished check and writes or updates one comment on its PR.
    The pull request is found from the run which GitHub reports, never from the artifact

    artifact: Directory the artifact was extracted into
    repository: Clone of the default branch which can push to origin

    Environment variables: GH_TOKEN, REPO, HEAD_SHA, HEAD_REPO, HEAD_BRANCH
    """
    repo, head_sha = os.environ["REPO"], os.environ["HEAD_SHA"]
    head_repo, head_branch = os.environ["HEAD_REPO"], os.environ["HEAD_BRANCH"]
    if not (artifact / DONE_MARKER).is_file():
        print("The check didn't finish its comparison, so there is nothing to report.")
        return

    head = urllib.parse.quote(f"{head_repo.split('/')[0]}:{head_branch}", safe="")
    pull_requests = [
        pull_request for pull_request in gh_api_list(f"repos/{repo}/pulls?state=open&head={head}")
        if pull_request["head"]["sha"] == head_sha
        and (pull_request["head"]["repo"] or {}).get("full_name") == head_repo
    ]
    if len(pull_requests) != 1:
        print(f"{len(pull_requests)} open pull requests have {head_sha} as their head, so no comment.")
        return
    number = int(pull_requests[0]["number"])

    known_names = set(simulation_scripts(repository))
    for file in gh_api_list(f"repos/{repo}/pulls/{number}/files"):
        for path in (file["filename"], file.get("previous_filename", "")):
            match = re.fullmatch(r"src/simulations/(?:[^/]+/)*([A-Za-z0-9_]{1,100})\.py", path)
            if match:
                known_names.add(match.group(1))

    images = collect_images(artifact, known_names)
    base_url = ""
    if images:
        commit = publish_images(repository, images, f"pr-{number}/{head_sha}")
        base_url = f"https://raw.githubusercontent.com/{repo}/{commit}/pr-{number}/{head_sha}"

    existing = [item for item in gh_api_list(f"repos/{repo}/issues/{number}/comments")
                if item["user"]["login"] == "github-actions[bot]"
                and COMMENT_MARKER in (item["body"] or "")]
    if not existing and not images:
        print("No image and no earlier comment, so no comment.")
        return
    with tempfile.TemporaryDirectory() as temporary:
        body = Path(temporary) / "body.md"
        body.write_text(comment_body(images, base_url), encoding="utf-8")
        endpoint = (["-X", "PATCH", f"repos/{repo}/issues/comments/{existing[0]['id']}"] if existing
                    else ["-X", "POST", f"repos/{repo}/issues/{number}/comments"])
        gh_api(*endpoint, "-F", f"body=@{body}")
    print(f"Commented on pull request {number} with images of {len(images)} simulations.")


def main(argv: list[str] | None = None) -> int:
    """
    Main process function

    argv: Command line arguments, sys.argv[1:] when None
    """
    parser = argparse.ArgumentParser(description="Compare the simulations of two checkouts")
    commands = parser.add_subparsers(dest="command", required=True)

    needs = commands.add_parser("needs-run", help="print whether any simulation has to run")
    run = commands.add_parser("compare", help="run and compare the simulations")
    one = commands.add_parser("run-one", help="run one simulation (used by compare)")
    post = commands.add_parser("comment", help="comment the images on the pull request")
    for command in (needs, run):
        command.add_argument("--base", type=Path, required=True, help="checkout of the base")
        command.add_argument("--head", type=Path, required=True, help="checkout of the pull request")
    run.add_argument("--out", type=Path, required=True, help="directory for the artifact")
    source = run.add_mutually_exclusive_group(required=True)
    source.add_argument("--event", type=Path,
                        help="JSON file of the pull_request event, for the description. "
                             "Only the simulations which load a changed file are run")
    source.add_argument("--merged-since", metavar="SHA",
                        help="commit of --base: run all simulations, and take the descriptions "
                             "of the pull requests merged into --head since then "
                             "(needs gh and GITHUB_REPOSITORY)")
    run.add_argument("--base-python", default=sys.executable)
    run.add_argument("--head-python", default=sys.executable)
    run.add_argument("--jobs", type=int, default=os.cpu_count())
    for name in ("--script", "--out"):
        one.add_argument(name, type=Path, required=True)
    post.add_argument("--artifact", type=Path, required=True)
    post.add_argument("--repository", type=Path, default=Path("."))

    args = parser.parse_args(argv)
    if args.command == "needs-run":
        print("true" if select_simulations(args.base, args.head)[0] else "false")
    elif args.command == "run-one":
        run_one(args.script.resolve(), args.out.resolve())
    elif args.command == "comment":
        comment(args.artifact, args.repository)
    else:
        if args.merged_since:
            descriptions = merged_descriptions(args.head, args.merged_since,
                                               os.environ["GITHUB_REPOSITORY"])
        else:
            event = json.loads(args.event.read_text(encoding="utf-8"))
            descriptions = [event["pull_request"]["body"] or ""]
        with tempfile.TemporaryDirectory() as work:
            return compare(args.base.resolve(), args.head.resolve(), args.out, Path(work),
                           descriptions, bool(args.merged_since),
                           args.base_python, args.head_python, args.jobs)
    return 0


if __name__ == "__main__":
    sys.exit(main())
