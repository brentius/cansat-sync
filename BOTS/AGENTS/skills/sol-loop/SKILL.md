---
name: sol-loop
description: Use when the user requests sol-loop, a Sol review loop, or an independent Sol review of an implementation or technical change. Merely discussing or installing the skill does not invoke a review.
---

# Sol-loop

Use one independent GPT Sol reviewer to challenge the current change, resolve substantive findings, and review fixes within a bounded budget. Council remains a separate decision workflow.

## Scope and reviewer

- Read project instructions and check Git status. Preserve unrelated edits; identify the task's paths and diff separately. If ownership overlaps inseparably, resolve that boundary before editing.
- Establish a stable base: the PR's actual target branch and merge base, or an agreed local baseline. Review task-owned uncommitted and untracked files too. Do not stash, reset, switch branches, or rebase merely to obtain a review.
- Use the user's named Sol version; otherwise resolve an available GPT Sol model from the runtime's catalog. Set model and effort explicitly. Default to medium effort, subject to project policy and the user's selection. An explicit sol-loop request selects Sol where the project's workflow exception allows it; it does not upgrade other agents.
- In T3 Code, discover deferred tools, call `orchestrator_capabilities` once per thread before the first `delegate_task`, and pass the reviewer model and options in `target`. Each round is a new `delegate_task`, role `review`. Use native delegation only when it actually supports the selected Sol model and the host permits that route. Report an unavailable model or provider; never silently substitute, launch a CLI/API fallback, or pretend a self-review was independent.
- At most one reviewer runs at a time. Give it read-only work and no further delegation. Hold scoped files unchanged during its review. Follow the runtime's returned `next`; do not poll a delegate or send its next review through `t3_thread_send`.

## Brief and loop

Send a compact brief with: task intent, repository/worktree path, base and current revision (plus uncommitted scope), owned paths, relevant contracts and constraints, checks actually run, and the exact diff/source command. For engineering work, name required evidence and its limitations. Pass paths or focused excerpts from the project's context index; do not dump the conversation or all of BOTS/PLANS. Verify local-only references exist in the reviewer's environment.

Ask the reviewer to inspect surrounding callers and evidence, and return:

```text
VERDICT: APPROVE or CHANGES
S1 [blocker|should|nit] file:line — defect, evidence, smallest useful fix
Evidence gaps and limits of the review
```

`blocker` prevents the intended result; `should` is a supported correctness issue in scope; `nit` is optional polish. Assess findings yourself. Fix real issues minimally, reject unsupported findings with evidence, and keep a small ledger of IDs, outcomes and unresolved disagreements. Agreement cannot establish numerical, physical or hardware qualification without the corresponding evidence.

Use up to three total review rounds unless the user sets another budget. Track completed rounds and remaining rounds explicitly: after two completed rounds of a three-round budget, one remains. After fixes, run relevant checks; subsequent briefs cover changed code and open findings against the same base. Stop early on approval or optional nits. Do not expand scope to satisfy stylistic preferences.

Approval must cover the final behavior diff: a later behavior or meaningful contract change requires another round within the remaining budget. Budget exhaustion, missing evidence, failure or silence is not approval. Report unresolved findings and continue independent work where possible; ask only when a decision genuinely blocks the task.

## Handoff

Report the actual reviewer model/effort, rounds, final reviewed scope, checks and evidence limits, resolved/declined findings, and anything outstanding. Record usage only when exposed. Sol-loop itself does not authorize commits, pushes, PR comments or merging; the user's enclosing task governs those actions. Keep the ledger in the existing task record or final handoff, rather than creating another report by default.
