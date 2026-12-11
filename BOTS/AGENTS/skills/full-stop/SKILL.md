---
name: full-stop
description: Use when the user explicitly requests the full-stop workflow or asks for end-to-end implementation, verification and review with the result left for their final approval. Ordinary sentence-ending emphasis such as full stop does not select this workflow.
---

# Full stop

Carry the authorized task through implementation, proportionate verification and a reviewable handoff. Finish routine work autonomously; leave merging and release to the user. This workflow also supports simulation, RTL and engineering-document tasks that do not need a PR.

## Establish the finish line

Read project instructions, Git status, and the project's context index when present. Identify the intended outcome, task-owned files, acceptance evidence and existing permissions. Resolve routine implementation choices yourself. Preserve unrelated changes and raw data. A missing plan is a reason to recover context from current source and records, not automatically to stop.

For repository work, use the task's existing branch/worktree or prepare a task branch before committing; do not commit onto the default branch. For a GitHub PR task, an explicit full-stop request permits committing task-owned changes, pushing the task branch and opening or updating its PR. Do not merge, enable auto-merge, enter a merge queue, push to the default branch, or bypass protections. If its PR has auto-merge or a queue entry, disable/remove that before editing, confirm it stays off after pushes, and report the change. If that cannot be prevented, report the blocker before proceeding with actions that could cause a merge. Force-push only this task's branch with lease after an authorized rebase; never rewrite unrelated branches.

## Complete and verify

1. Implement the smallest complete change. Address ordinary bugs, conflicts and integration issues within scope; do not pause simply because a check failed or a reviewer requested changes.
2. Obtain evidence appropriate to the result: reproduce a software failure and its fix; run relevant tests/builds; compare numerical results with the agreed reference and tolerances; check RTL simulation or implementation reports as applicable. For documentation, check claims, links and consistency. State missing checks and pre-existing failures. Do not launch costly runs beyond the agreed budget or treat simulation as a hardware measurement.
3. For substantive implementation or numerical changes, use the installed `sol-loop` skill for one independent reviewer with its bounded rounds and model policy. A user-requested council is still the existing council, not a substitute automatically invoked by this routine. For minor reversible documentation edits, a direct consistency check is proportionate. If required independent review is unavailable, continue preparation and identify the review gap in the handoff; do not claim readiness.
4. Fix substantive findings and verify the final changes. For a PR, write a short problem-first description with the observed proof, then link any PR you create or push to using the host's linking tool immediately. Handle CI failures and review findings on the latest head. In T3, use `watch_pull_request` and follow its wake instructions while waiting; do not poll or run a second watcher. Required human approval can remain as a clearly named blocker. A bot's approval never overrides an unresolved human request for changes.
5. Before handoff, confirm the reviewed diff still matches the final work. For a PR, verify current head/base, checks, review state, conflicts and mergeability, and that it remains open and unmerged with automatic merging off. Report the actual state if someone else merged it. Unwatch any PR when handing back or asking the user a blocking question.

## Preserve the useful context

Update the existing task record or current project status with the verified delta and next action, following project ownership rules. Keep detailed evidence at its original path; link it rather than reproducing logs or the conversation across Markdown files. If records are ignored or unavailable in another worktree/machine, carry the selected brief and verify its referenced files there. Never invent missing state or assume a recorded job is still running.

Return: result and changed paths; evidence actually observed and its limits; reviewer outcome and unresolved findings; current PR state if applicable; next concrete action. Use `ready for approval`, `waiting for required approval`, or `blocked` only when supported by those checks. A blocked external step does not prevent completing independent authorized work.

This workflow does not authorize purchases, production changes, fabrication release, energisation, flashing hardware, destructive cleanup or changes outside the task. Existing explicit authorizations continue to apply. Ask only when a missing decision or permission genuinely prevents progress.
