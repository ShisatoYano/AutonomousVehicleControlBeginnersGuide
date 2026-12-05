# Review Checklist

Points to check in a PR to this repository. Add new points here as they come up in reviews.

## Conventions

- Python only, using only libraries listed in `requirements.txt`
- Modules are loaded with `sys.path.append(...)` like existing files, not as packages
- Simulation scripts have the docstring template in `generate_example_gallery.py` (file name, `Title:`, `Description:`, `Author:`, nothing else). Other files have the `file name / Author` docstring
- Class and constructor docstrings state the meaning and unit of each argument, and variable names include units (`_m`, `_rad`, `_mps`)
- New functions and methods have type hints for their arguments and return values, in the simple forms of `HOWTOCONTRIBUTE.md`. Don't ask for them in PRs opened before this rule was added (#175), or for unrelated existing code
- Simulation scripts have a `show_plot` flag and keep the logic in `main()`
- A new simulation has `test/test_<simulation_name>.py`, and new components have unit tests for their logic
- A new simulation is linked from the right chapter page (`doc/<chapter>/index.md`), checked by `test/test_book_chapters.py`
- `pyrightconfig.json` and `.devcontainer/devcontainer.json` are regenerated when new module directories are added
- Comments, docstrings, messages and docs are in English

## Learning material

- The algorithm is implemented as simply as possible and is easy to follow, not optimized for practical use
- Pure logic (calculation) is separated from drawing so it can be read and tested on its own
- Formulas match the referenced paper, and any simplification (e.g. a fixed parameter) is stated in the docstring
- The visualization doesn't mislead readers (e.g. normalization that differs from what the logic uses)

## Integration

- Existing components (vehicle, sensors, mapper/controller slots) are reused instead of being copied or changed
- Coordinate frames and origins are consistent with the components the data comes from (vehicle origin vs sensor position, vehicle vs global frame)

## Performance

- The simulation runtime is close to similar existing simulations. Watch for per-element matplotlib calls in `draw()` (e.g. `add_patch` per patch) that should be batched into a collection

## Demo and gallery

- A demo GIF is added under the simulation directory, shows the algorithm working, and is not much larger than existing ones (a few MB)
- The `Title` reads well as a gallery heading and is consistent in style with existing titles

## Evidence and book

- The description says how the change was checked, and any new or changed code under `src/` has images: the demo GIF of new code, or the last frames of simulations that use the changed code before and after (bug fixes, improvements and refactoring alike). The `PR_Evidence` check enforces their presence; the review checks that they show what the PR claims
- A PR that does one part of an issue labeled `multiple PRs` says "Part of #N", not "Closes #N" (the `PR_Evidence` check fails otherwise). When it is the last part, the maintainer closes the issue by hand after merging
- A change to code that a book page describes (text, equations, figures, `literalinclude` names) updates that page in the same PR (#131). Find the pages with `grep -rn <class or function name> doc/`

## Security

- No network access (`requests`, `urllib`, `socket`), `subprocess`, `eval`/`exec`, `pickle` or `np.load(allow_pickle=True)`, unless the algorithm needs it and the PR explains why
- No obfuscated code, long encoded strings (base64, hex) or downloaded binaries
- New dependencies in `requirements.txt` are well-known packages with the exact name (watch for look-alike names)
- Changes to `.github/`, `Dockerfile`, `*.sh`, `*.bat` and `generate_*.py` get extra care: `generate_example_gallery.py` runs with write access after merge
- Added files are what their extension says (a GIF is a GIF, a JSON file is data)

## Sorting the findings

- Sort each finding as `Before merge` (must be fixed before the PR is merged) or `Minor` (can go to a small issue after the merge)
- A mistake in an equation, in the behavior of the algorithm, in a test or in an explanation as learning material is always `Before merge`
- Examples of `Minor`: naming, the wording of a comment or docstring, cleanup that the main change doesn't depend on
- When in doubt, choose `Before merge`
- When only `Minor` findings are left, the PR can be approved and merged, and the rest goes to an issue labeled `good first issue`
