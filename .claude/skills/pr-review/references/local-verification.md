# Local verification

Run against the reviewed head, in the `git archive` export described in the Prerequisites of `SKILL.md`.

1. Fetch the head (`git fetch origin pull/<number>/head`) and export the reviewed head with `git archive`
2. Run the tests added or changed by the PR with `pytest --durations=0`
3. Compare the new simulation's runtime with the closest existing one (same scenario or category). If it is clearly slower, profile it with `cProfile` to find the cause, and try the fix in the temporary copy so the finding can include measured numbers
4. Copy the current `generate_example_gallery.py` from main into the export and run `generate()`, because old PR branches may not have the latest docstring validation
5. Extract a frame from each demo GIF (Pillow `Image.seek`) and look at it to check that it shows the algorithm working
6. Check conflicts with main with `git merge-tree --write-tree origin/main <sha>`, and whether CI has run or still needs the maintainer's approval (fork PRs show `action_required`). For a failed job, compare `gh run view <run-id> --log-failed` and the PR's changed files with the latest runs of the same workflow on main (`gh run list --branch main --workflow <name> --limit 3`), and report it as caused by the PR, failing on main too, or unclear (a flake or a cancelled runner). A cancelled job is not a test failure
7. For a type C PR (`review-scope.md`), find the simulations that use the changed components, run each on `main` and on the PR with `show_plot = False`, save the last frame (`plt.gcf().savefig(...)`), and show the pairs side by side, since the smoke tests don't catch a change in behavior
