---
name: area-review
description: Use when checking one area of this repository as a whole (its code, simulations and book chapter together), as the regular review every two weeks or when asked to "check the path tracking area". Reviewing a pull request is `pr-review`.
---

# Area Review

Checks one area's code, simulations and book chapter together for defects, mistakes and gaps, and returns only findings that survived a refutation. It changes nothing and files nothing: the maintainer chooses what becomes an issue.

## Prerequisites

- If no area was named, ask the maintainer which one to check
- Run `git fetch origin`, export `origin/main` with `git archive <sha> | tar -x -C <temp dir>`, and run everything there. Run the simulations with `show_plot = False` and `MPLBACKEND=Agg`: with `MPLBACKEND=Agg` alone, `main()` finishes without advancing the simulation
- The reviewer and the refuter are two different subagents (both `model: opus`). The refuter gets the findings, not the reviewer's reasoning or scripts, so it doesn't start from the same conclusion

## Areas

One area per review, in this order. An area is the folders under `src/`, their tests, and the book chapter (`doc/<folder>/`) whose "Sections" list has the simulations. A component belongs to the same area as the chapter of the simulation that uses it. Read the chapters before and after it for the connections.

1. Path tracking: `control/` except `aeb/`, `course/`, `doc/path_tracking/`, `doc/optimal_control/`
2. Path planning on a grid: Dijkstra, A*, bidirectional A*, Hybrid A*, D*, `doc/path_planning/`
3. Path planning by sampling, optimization and learning: the other planners of `plan/`, `control/aeb/`, `mapping/polar_histogram/`, `doc/path_planning/`, `doc/obstacle_avoidance/`
4. Localization: `localization/`, `doc/localization/`
5. Mapping: `mapping/` except `polar_histogram/`, `doc/mapping/`
6. Perception, sensors and prediction: `detection/`, `search/`, `sensors/`, `prediction/`, `doc/perception/`, `doc/sensors/`, `doc/object_tracking/`
7. Vehicle and simulator: `vehicle/`, `state/`, `obstacle/`, `visualization/`, `array/`, `common/`, `doc/vehicle_model/`, `doc/simulator/`
8. The whole: README, `doc/index.md`, the order of the chapters and their entry pages, `doc/getting_started/`, `doc/NOTATION.md`, `doc/WRITING_GUIDE.md`, `doc/ARCHITECTURE.md`, the notebooks and the roadmap

## Review

1. Give a subagent the export and the area, and have it read `CLAUDE.md`, `doc/WRITING_GUIDE.md` and `doc/NOTATION.md` first, then check with `references/viewpoints.md`
2. It runs the simulations and changes the conditions (initial offset, speed, end of the course, seed), and follows every experiment the book suggests
3. It returns at most 15 findings, worst first, each with file:line and a run or a traced path. If there are more, it also returns how many and a one-line summary of each, so none is dropped silently

## Refutation

1. Give a second subagent only the findings (file:line and text) and a new export of the same commit, not the one the reviewer used, since running a simulation overwrites the tracked `map.json` and `path.json`. It tries to show that each one is wrong, and reproduces the behavior with its own script
2. Before calling an equation wrong, it compares the code with the paper the book cites
3. Drop refuted findings, and reword the ones that hold only in part

## Sorting

1. Search the open and closed issues, and drop duplicates
2. Sort the rest: a defect a reader meets by following the book first, then mistakes in the text, then improvements. A finding that needs a design decision is not a `good first issue`
3. Draft at most five `good first issue` issues per review

## Returns

- The findings that hold, the ones that hold in part, and the refuted ones with the reason
- The issue drafts, and the findings that duplicate an issue
- The time used, the findings over the limit (not refuted), and what was not checked
