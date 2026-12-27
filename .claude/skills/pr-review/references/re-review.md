# Re-review

Steps for a PR that was reviewed before: after the contributor pushes fixes, and right before the maintainer approves or merges it.

## Choosing what to read

1. Find the commit the last review read: the `commit_id` of the maintainer's latest review (`gh api repos/<owner>/<repo>/pulls/<number>/reviews --jq '.[] | select(.user.login == "ShisatoYano") | [.state, .commit_id] | @tsv'`, last line), or the reviewed head in your own last report if that is newer. Take the current head from `gh pr view <number> --json headRefOid` and use it as the reviewed head from here on
2. Pick the diff to read from the two commits:
   - Same commit: the code has not changed, so only read the author's replies
   - `gh api repos/<owner>/<repo>/compare/<reviewed>...<head> --jq .status` is `ahead`: read only that compare diff (`-H 'Accept: application/vnd.github.diff'`)
   - Anything else (rebase, force-push, merging main into the branch): the compare diff mixes in changes from main, so read the whole `gh pr diff`
3. Read the author's replies to each earlier finding before the code

## Checking the fixes

1. Check that each earlier finding is addressed, fixed or reasonably declined (a documented trade-off counts if its reasoning is correct; verify it). List an earlier `Before merge` finding again if it is not addressed, even though findings are usually not repeated
2. Sort what is left as `Before merge` or `Minor` with "Sorting the findings" in `review-checklist.md`, and refute new `Before merge` findings as in "Refuting a finding" there
3. Rerun the local verification for the changed parts and report numbers against the previous ones
4. Conclude whether the PR can be merged, and draft a short follow-up comment
5. Write a routine follow-up (a reminder, closing the PR, thanks after the merge and the like) from the matching template in `reply-templates.md`

## Before the maintainer approves or merges

1. Check that the head is still the reviewed head. If it moved, go back to "Choosing what to read" first, since an approval would cover code nobody read
2. If the maintainer already approved, compare the approval's `commit_id` (step 1 of "Choosing what to read") with the head. GitHub keeps the approval after new pushes here. If they differ, compare the PR's changes at both commits (`git fetch origin <sha>`, then `git diff $(git merge-base origin/main <sha>) <sha> | git patch-id --stable` for each). The same patch-id means only a rebase happened and the approval still holds. Otherwise re-review the new commits and ask the maintainer to approve again
3. If the PR still has no type label, add it now that its `PR description has evidence` check has passed (step 4 of "Understanding the PR" in `SKILL.md`)
4. After the maintainer merges, check that `Update_Examples_Gallery` ran and that the bot's commit added the entry as expected, and tell the user in 2-3 lines what changed in the project (behavior, affected simulations and book chapters)
