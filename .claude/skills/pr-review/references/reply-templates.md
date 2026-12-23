# Reply templates

Templates for the maintainer's replies on pull requests and issues. Fill in the parts in `<...>`, and always add one sentence about this person's own work, so the reply doesn't read as a form letter. Each reply is posted only after the maintainer approves it.

## T1. Reminder after 14 days (PR waiting for the author)

Hi @<author>, just checking in on this PR. The last review asked for <one-line summary of what is left>. Are you still working on it?

If you're busy, no problem: reply here and it stays open. If there's no update in another 14 days, I'll close it for now; you can reopen it whenever you're ready, and the review stays here.

## T2. Closing after 28 days (PR waiting for the author)

Hi @<author>, I'm closing this PR for now, since there's been no update for 28 days. Thank you for <one-line thanks for what the PR did well>.

Nothing is lost: your branch and this review stay. When you're ready, push the fixes and ask here to reopen it, or open a new PR that links to this one. I've also unassigned you from #<issue>, so someone else can pick it up in the meantime; comment `/claim` there again if you come back first.

## T3. Unassigning after 14 days (issue with no PR or comment)

Hi @<assignee>, I've unassigned you from this issue, since it's been 14 days with no PR or comment (see [How to contribute](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/blob/main/HOWTOCONTRIBUTE.md)). No problem at all: comment `/claim` again if you'd still like to work on it and it's free.

## T4. Thanks after a first merged PR, with a next issue

Thank you @<author>, merged! <One sentence on what this PR improves for learners or the code.>

If you'd like another one, #<next issue> <why it fits this person: same file, same kind of change, or their field>. Comment `/claim` there if you want it.

If the project has been useful to you, a star on the repository helps other learners find it.

## T5. A third open PR from the same person

Thank you for this PR, @<author>! You now have <n> open PRs (#<a>, #<b>). To keep reviews moving, each person can have up to two open PRs at a time, so I'll review this one after one of the others is merged or closed. Nothing to do in the meantime.

## T6. Many PRs waiting for review

Thank you for this PR, @<author>! Many PRs are waiting for review right now, so my first review may take a few days. It's on the list, and nothing is needed from you in the meantime.

## T7. Closing an old PR that has been superseded or left behind

Hi @<author>, thank you for <one-line thanks>. I'm closing this PR because <reason: the issue was resolved by #<n>, or the code it builds on changed>. <What happens next: the issue stays open for a new PR, or nothing more is needed.> Your branch stays, so it can be linked or reopened later.
