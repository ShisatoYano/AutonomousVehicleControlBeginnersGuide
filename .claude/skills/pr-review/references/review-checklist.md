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

- The description says how the change was checked, and any new or changed code under `src/` has images: the demo GIF of new code, or the last frames of simulations that use the changed code before and after (bug fixes, improvements and refactoring alike). The `PR_Evidence` check enforces their presence; the review checks that they show what the PR claims. A change that shouldn't change the simulations still needs the frames, to show that they look the same; the `no images needed` label is only for code that no simulation runs
- A PR that does one part of an issue labeled `multiple PRs` says "Part of #N", not "Closes #N" (the `PR_Evidence` check fails otherwise). When it is the last part, the maintainer closes the issue by hand after merging
- A change to code that a book page describes (text, equations, figures, `literalinclude` names) updates that page in the same PR (#131). Find the pages with `grep -rn <class or function name> doc/`

## Security

- No network access (`requests`, `urllib`, `socket`), `subprocess`, `eval`/`exec`, `pickle` or `np.load(allow_pickle=True)`, unless the algorithm needs it and the PR explains why
- No obfuscated code, long encoded strings (base64, hex) or downloaded binaries
- New dependencies in `requirements.txt` are well-known packages with the exact name (watch for look-alike names)
- Changes to `.github/`, `Dockerfile`, `*.sh`, `*.bat` and `generate_*.py` get extra care: `generate_example_gallery.py` runs with write access after merge
- Added files are what their extension says (a GIF is a GIF, a JSON file is data)

## Sorting the findings

- Sort each finding as `Before merge` (must be fixed before the PR is merged) or `Minor` (doesn't block the merge)
- A mistake in an equation, in the behavior of the algorithm, in a test or in an explanation as learning material is always `Before merge`
- Examples of `Minor`: naming, the wording of a comment or docstring, cleanup that the main change doesn't depend on
- When a shown finding could be either, choose `Before merge`
- When only `Minor` findings are left, the PR can be approved and merged. Make each one that is a mistake a learner would notice (for example, a misleading name or a typo a learner would trip over) a small issue, and only mention the others in the review
- A `Before merge` finding needs more than a pointed-out line: either a traced path (from the input or state through the code to the wrong result) or a run that shows it. A finding with only a line becomes a question to the author, since a contributor would otherwise have to disprove a guess
- These are not `Before merge`, because they make the contributor chase problems the PR does not have:
  - A problem that only appears after some future change
  - An input that the type, a check or every caller already stops before it reaches the code
  - A problem the PR did not bring and does not make worse. Mention it as a separate issue instead
  - A failure that needs several unlikely conditions at once

## Refuting a finding

Before drafting, a subagent (`model: sonnet`) tries to refute each `Before merge` finding that no run has shown, since a wrong request costs a new contributor a round trip.

- Give it the PR number, the reviewed head, the path to the `git archive` export, and each finding's file:line and text as written. Don't pass the rest of the review, so it doesn't start from the same conclusion
- Ask it to show the failure cannot happen: read the code around it (callers, types, checks, the connected components), and run a minimal reproduction in the export when it can
- It returns one line per finding: "refuted" with the reason and its file:line or run, or "stands" with what it tried. No new findings
- Drop refuted findings from the draft and list them with the reason in the Japanese summary, so the maintainer can see what was removed
